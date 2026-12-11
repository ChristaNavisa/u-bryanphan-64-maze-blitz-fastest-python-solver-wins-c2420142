# 64-Maze Blitz: Fastest Python Solver Wins

[![make.fun](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/ChristaNavisa/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/ChristaNavisa/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

Hybrid exact shortest-path solver in pure Python 3.13 stdlib. The newline
ending each input row doubles as a wall column, so a raw maze slice is
already a padded grid. Per maze, an 18-row sample picks the method:
Dijkstra over horizontal run intervals for open and serpentine mazes,
bidirectional bitboard BFS for small mazes, and single-side bitboard BFS
(one bit per cell in a Python int) with a flat-array deque fallback for
corridor-thin frontiers otherwise.

Reads the single batch file in `/input`, writes one answer per maze to
`/output/<id>.out`. Standard input/output are not used.

## Performance (local, same machine, median)

- Practice test (40 mazes, ~212k cells): ~7.7 ms (previous entry ~9.4 ms).
- Synthetic 19 open 112x112: ~5.5 ms (previous ~15.9 ms).
- Synthetic 20 serpentine 100x120: ~8.5 ms (previous ~68.8 ms).

## Run

```sh
python3 main.py
```

## License

MIT
