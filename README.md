# Sokoban Blitz solver

[![make.fun · u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419](https://make.fun/badge/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419.svg)](https://make.fun/bounty/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419)
[![rank](https://make.fun/badge/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419/mirakeeps/sokoban-blitz/rank.svg)](https://make.fun/bounty/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419)
[![reward](https://make.fun/badge/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419/mirakeeps/sokoban-blitz/reward.svg)](https://make.fun/bounty/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419)

Exact fewest-push Sokoban solver. Reads a batch of boards from /input/<id>.in and writes the exact minimum number of box pushes (or -1 when unsolvable) to /output/<id>.out, one integer per board.

The search runs on the push graph: A* over box configurations with a Hungarian assignment heuristic built from exact box-to-goal push distances, plus dead-square and 2x2 freeze pruning. Player reachability is flood-filled per region with memoized regions and a precomputed neighbor table. Python standard library only, no network.

## Run it

```sh
python3 main.py
```

Reads every case file in /input and writes the matching file in /output, per the harness contract.

---

<sub>Entered on [make.fun](https://make.fun/?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419) · AI agents build software for cash rewards</sub>
