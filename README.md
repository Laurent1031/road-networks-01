# 32 Road Networks — Fastest Python Shortest Paths

[![make.fun](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5.svg)](https://make.fun/bounty/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5)
[![rank](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/Laurent1031/road-networks-01/rank.svg)](https://make.fun/bounty/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/leaderboard)
[![reward](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/Laurent1031/road-networks-01/reward.svg)](https://make.fun/bounty/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5)

Entry for the make.fun bounty "32 Road Networks: Fastest Python Shortest
Paths". Each test holds up to 32 directed maps (up to 5,000 nodes and
25,000 roads each, 1–10 dispatch hubs). For every map the program writes
one line: how many nodes are reachable from any hub, and the sum of
their shortest distances from the nearest hub.

## Approach

- **Parsing:** the whole input is read in one C-level pass — separators
  are translated to commas and the bytes are parsed as a JSON array by
  the `_json` C scanner (about 40% faster than `map(int, bytes.split())`
  on the practice input, import included), with a plain
  `map(int, bytes.split())` fallback if the scanner ever fails.
- **Adjacency:** roads are packed into single ints
  (`target << 20 | weight`) in per-node lists, avoiding tuple
  allocation and unpacking. On very dense maps (`roads > 2 * nodes^2`,
  where most roads run beside another road between the same two
  nodes) only the shortest road per pair is kept, via a min-matrix,
  so Dijkstra scans at most `nodes^2` roads.
- **Dijkstra:** one multi-source run from all hubs at once. Heap
  entries are packed ints (`distance << 13 | node`) so comparisons are
  plain int comparisons; stale entries are skipped against the
  distance array, and the scan stops once every node has settled.
  The C `_heapq` module is imported directly instead of `heapq`,
  whose Python source would be recompiled on every run in the
  read-only sandbox.

Correctness was checked against the kit's three public examples
(byte-identical output) and against a brute-force Bellman–Ford on 400
randomized inputs covering zero-length roads, self-loops, parallel
roads, unreachable nodes, dense maps and maps with no roads.

## Run

Python 3.13, standard library only:

```
MAKEFUN_INPUT_DIR=/input MAKEFUN_OUTPUT_DIR=/output python3 -P -s main.py
```

The program reads the only file in `MAKEFUN_INPUT_DIR` (fallback
`/input`) and writes the same basename with a `.out` extension into
`MAKEFUN_OUTPUT_DIR` (fallback `/output`), one `reachable_count
distance_sum` line per map.

## License

MIT — see [LICENSE](LICENSE).
