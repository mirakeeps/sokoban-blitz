#!/usr/bin/env python3
"""Sokoban Blitz: exact minimum-push solver.

Contract (make.fun bounty "Sokoban Blitz: Fewest-Push Solver in Least CPU"):
  * Python standard library only, no network.
  * Reads batches of boards from /input/<id>.in and writes the exact minimum
    number of box pushes per board (or -1 if unsolvable) to
    /output/<id>.out, one integer per line.
  * Input format: line 1 is integer T (1 <= T <= 32). Each level begins with
    'R C' (4 <= R, C <= 12), followed by R lines of C characters:
    '#' wall, '.' floor, 'G' goal, 'B' box, 'P' player,
    '*' box on goal, '+' player on goal.

Local use:
  * python3 main.py <in-file> <out-file>   solve one batch file
  * python3 main.py <in-file>              solve one batch file, print to stdout
  * SOKOBAN_INPUT_DIR / SOKOBAN_OUTPUT_DIR override the /input and /output
    directories (used by the test harness; defaults are the contract paths).

Algorithm (first principles):
  * Walking costs 0 and pushes cost 1, so the search graph is over pushes,
    not steps. A state is (frozenset of box cells, canonical player cell),
    where the canonical player cell is the smallest cell of the region the
    player can walk to without moving a box. Player positions inside one
    region are the same state. Geometry is precomputed once per board as a
    neighbor table plus a wall-filtered floor-neighbor table, and regions
    (a pure function of the box set and the player's component) are
    memoized, so each distinct region is flood-filled at most once.
  * Push cost is uniform and the heuristic below never overestimates, so
    A* returns the exact minimum number of pushes; exhausting the frontier
    proves the board unsolvable (-1).
  * Admissible heuristic: minimum-cost assignment (Hungarian algorithm)
    between boxes and goals, where the box->goal cost is the exact push
    distance on the empty board, precomputed per goal by reverse pull BFS.
    Any real solution pushes each box onto a distinct goal and pays at
    least that distance for that box, so the assignment cost is a lower
    bound on the pushes still needed.
  * Sound prunes only (they never remove a solvable state):
      - dead squares: a box on a square from which no goal is reachable by
        pushes on the empty board can never reach a goal in the real game
        (the real game only adds constraints);
      - 2x2 freeze: a 2x2 block of walls/boxes freezes every box inside it,
        so if any box in such a block is not on a goal the state is dead;
      - assignment infeasibility: if some box cannot be matched to any
        reachable goal, the state is dead.
"""

import heapq
import os
import sys
from collections import deque

DIRS = ((1, 0), (-1, 0), (0, 1), (0, -1))
BIG = 10 ** 6

INPUT_DIR = os.environ.get("SOKOBAN_INPUT_DIR", "/input")
OUTPUT_DIR = os.environ.get("SOKOBAN_OUTPUT_DIR", "/output")


def hungarian(cost):
    """Minimum-cost assignment of rows to distinct columns.

    cost is an n x m matrix with n <= m. Returns the minimum total cost.
    Standard O(n^2 * m) potentials implementation (e-maxx). Entries may be
    BIG to mean 'forbidden'; the caller checks for that in the total.
    """
    n = len(cost)
    m = len(cost[0])
    u = [0] * (n + 1)
    v = [0] * (m + 1)
    p = [0] * (m + 1)    # p[j] = row assigned to column j (1-based rows)
    way = [0] * (m + 1)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [float("inf")] * (m + 1)
        used = [False] * (m + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = float("inf")
            j1 = 0
            row = cost[i0 - 1]
            ui0 = u[i0]
            for j in range(1, m + 1):
                if not used[j]:
                    cur = row[j - 1] - ui0 - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(m + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while j0:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
    return -v[0]


class Board:
    __slots__ = ("rows", "cols", "walls", "goals", "boxes0", "player0",
                 "live", "dist", "goal_list", "_hcache", "_nbrs", "_fnbrs",
                 "_rcache")

    def __init__(self, grid):
        self.rows = len(grid)
        self.cols = len(grid[0]) if grid else 0
        walls, goals, boxes = set(), set(), set()
        player = None
        for r, row in enumerate(grid):
            for c, ch in enumerate(row):
                cell = r * self.cols + c
                if ch == "#":
                    walls.add(cell)
                elif ch == "G":
                    goals.add(cell)
                elif ch == "B":
                    boxes.add(cell)
                elif ch == "P":
                    player = cell
                elif ch == "*":
                    goals.add(cell)
                    boxes.add(cell)
                elif ch == "+":
                    goals.add(cell)
                    player = cell
                # '.' (floor) and anything unexpected: plain floor
        self.walls = frozenset(walls)
        self.goals = frozenset(goals)
        self.goal_list = sorted(goals)
        self.boxes0 = frozenset(boxes)
        self.player0 = player
        self._hcache = {}
        self._rcache = {}
        self._nbrs = self._neighbor_table()
        self._fnbrs = self._floor_table()
        self.dist, self.live = self._goal_tables()

    # -- geometry helpers -------------------------------------------------
    def _neighbor_table(self):
        """_nbrs[cell] = the 4 neighbor cells in DIRS order (-1 when the
        neighbor is off the board). Built once per board so the hot search
        loops (region flood fill, push generation, pull BFS) never redo
        divmod and bounds arithmetic for every step."""
        rows, cols = self.rows, self.cols
        table = []
        for r in range(rows):
            for c in range(cols):
                ns = []
                for dr, dc in DIRS:
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < rows and 0 <= nc < cols:
                        ns.append(nr * cols + nc)
                    else:
                        ns.append(-1)
                table.append(tuple(ns))
        return tuple(table)

    def _floor_table(self):
        """_fnbrs[cell] = the neighbors of cell that are in bounds and not
        a wall, derived from _nbrs once per board. Walls never change
        during a solve, so the region flood fill (the search's hot loop)
        can walk this table and test only box occupancy and visitedness
        per neighbor, instead of re-testing bounds and walls every step.
        """
        walls = self.walls
        return tuple(
            tuple(n for n in ns if n >= 0 and n not in walls)
            for ns in self._nbrs
        )

    def _goal_tables(self):
        """Per-goal exact push distances on the empty board + live set.

        Reverse pull BFS: a box at y could previously have been at x = y - d
        (pushed in direction d) only if the player could stand at x - d;
        both x and x - d must be non-wall cells.
        """
        dist = {}
        live = set(self.goals)
        nbrs = self._nbrs
        walls = self.walls
        for goal in self.goal_list:
            d = {goal: 0}
            queue = deque([goal])
            while queue:
                y = queue.popleft()
                dy = d[y]
                # DIRS pairs opposites at indices di and di ^ 1, so the
                # cell a box was pulled from in direction di is nbrs[..][di^1].
                for di in range(4):
                    x = nbrs[y][di ^ 1]
                    if x < 0 or x in walls or x in d:
                        continue
                    stand = nbrs[x][di ^ 1]
                    if stand < 0 or stand in walls:
                        continue
                    d[x] = dy + 1
                    queue.append(x)
            dist[goal] = d
            live.update(d)
        return dist, live

    # -- heuristic --------------------------------------------------------
    def heuristic(self, boxes):
        """Admissible lower bound on remaining pushes (BIG if hopeless)."""
        cached = self._hcache.get(boxes)
        if cached is not None:
            return cached
        box_list = sorted(boxes)
        matrix = []
        for b in box_list:
            row = []
            for g in self.goal_list:
                row.append(self.dist[g].get(b, BIG))
            matrix.append(row)
        total = hungarian(matrix)
        if total >= BIG:
            total = BIG
        self._hcache[boxes] = total
        return total

    # -- state helpers ----------------------------------------------------
    def _region(self, boxes, start):
        """All cells the player can walk to; boxes and walls block.

        Memoized: the region is a pure function of the box set and the
        player's connected component. A successor's region is first
        computed from the cell the pushed box vacated; the result is also
        stored under the component's canonical cell (its minimum), which
        is the key the search uses when it later pops that state, so each
        distinct region is flood-filled at most once.
        """
        cache = self._rcache
        key = (boxes, start)
        region = cache.get(key)
        if region is not None:
            return region
        # Depth-first fill over the floor-neighbor table: traversal order
        # is irrelevant for a connected component, and a list stack plus
        # the pre-filtered table make each step two set lookups and a pop.
        seen = {start}
        stack = [start]
        fnbrs = self._fnbrs
        while stack:
            cell = stack.pop()
            for nxt in fnbrs[cell]:
                if nxt not in seen and nxt not in boxes:
                    seen.add(nxt)
                    stack.append(nxt)
        cache[key] = seen
        cache[(boxes, min(seen))] = seen
        return seen

    def _frozen(self, boxes):
        """True if a 2x2 wall/box block freezes a box that is off-goal."""
        blocked = self.walls | boxes
        goals = self.goals
        cols = self.cols
        for b in boxes:
            if b in goals:
                continue
            r, c = divmod(b, cols)
            for tr in (r - 1, r):
                for tc in (c - 1, c):
                    if tr < 0 or tc < 0 or tr + 1 >= self.rows or tc + 1 >= cols:
                        continue
                    cells = (tr * cols + tc, tr * cols + tc + 1,
                             (tr + 1) * cols + tc, (tr + 1) * cols + tc + 1)
                    if all(cell in blocked for cell in cells) and \
                            any(cell in boxes and cell not in goals
                                for cell in cells):
                        return True
        return False

    # -- solver -----------------------------------------------------------
    def solve(self):
        boxes0 = self.boxes0
        goals = self.goals
        if boxes0 <= goals:
            return 0
        if self.player0 is None or len(boxes0) > len(goals):
            return -1
        if any(b not in self.live for b in boxes0):
            return -1
        h0 = self.heuristic(boxes0)
        if h0 >= BIG:
            return -1
        start_player = min(self._region(boxes0, self.player0))
        counter = 0
        heap = [(h0, h0, 0, 0, boxes0, start_player)]
        best = {(boxes0, start_player): 0}
        walls = self.walls
        live = self.live
        while heap:
            _f, _h, _n, g, boxes, player = heapq.heappop(heap)
            if g > best.get((boxes, player), BIG):
                continue
            if boxes <= goals:
                return g
            region = self._region(boxes, player)
            ng = g + 1
            nbrs = self._nbrs
            for b in boxes:
                for di in range(4):
                    stand = nbrs[b][di ^ 1]
                    if stand < 0 or stand not in region:
                        continue
                    dest = nbrs[b][di]
                    if (dest < 0 or dest in walls or dest in boxes
                            or dest not in live):
                        continue
                    new_boxes = frozenset((boxes - {b}) | {dest})
                    if self._frozen(new_boxes):
                        continue
                    h = self.heuristic(new_boxes)
                    if h >= BIG:
                        continue
                    # After the push the player stands where the box was.
                    new_player = min(self._region(new_boxes, b))
                    key = (new_boxes, new_player)
                    if ng < best.get(key, BIG):
                        best[key] = ng
                        counter += 1
                        heapq.heappush(
                            heap, (ng + h, h, counter, ng, new_boxes,
                                   new_player))
        return -1


def parse_batch(text):
    """Parse one batch file's text into a list of Board objects."""
    lines = [ln.rstrip("\n") for ln in text.splitlines()]
    idx = 0
    while idx < len(lines) and not lines[idx].strip():
        idx += 1
    if idx >= len(lines):
        return []
    t = int(lines[idx].strip())
    idx += 1
    boards = []
    for _ in range(t):
        while idx < len(lines) and not lines[idx].strip():
            idx += 1
        if idx >= len(lines):
            break
        parts = lines[idx].split()
        idx += 1
        r, c = int(parts[0]), int(parts[1])
        grid = []
        for _ in range(r):
            row = lines[idx] if idx < len(lines) else ""
            idx += 1
            row = row.rstrip("\r")
            if len(row) < c:
                row = row + "." * (c - len(row))
            grid.append(row[:c])
        boards.append(Board(grid))
    return boards


def solve_text(text):
    return [board.solve() for board in parse_batch(text)]


def solve_file(in_path, out_path):
    with open(in_path, "r") as fh:
        answers = solve_text(fh.read())
    out_dir = os.path.dirname(out_path)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    with open(out_path, "w") as fh:
        fh.write("".join("%d\n" % a for a in answers))
    return answers


def main(argv):
    if len(argv) >= 3:
        solve_file(argv[1], argv[2])
        return 0
    if len(argv) == 2:
        with open(argv[1], "r") as fh:
            answers = solve_text(fh.read())
        sys.stdout.write("".join("%d\n" % a for a in answers))
        return 0
    if os.path.isdir(INPUT_DIR):
        os.makedirs(OUTPUT_DIR, exist_ok=True)
        for name in sorted(os.listdir(INPUT_DIR)):
            if name.endswith(".in"):
                stem = name[:-3]
                solve_file(os.path.join(INPUT_DIR, name),
                           os.path.join(OUTPUT_DIR, stem + ".out"))
        return 0
    data = sys.stdin.read()
    if data.strip():
        answers = solve_text(data)
        sys.stdout.write("".join("%d\n" % a for a in answers))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
