# Cube Solver Ceheng

[![make.fun bounty](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=cube-solver-ceheng)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/zp1206849221-sketch/cube-solver-ceheng/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=cube-solver-ceheng)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/zp1206849221-sketch/cube-solver-ceheng/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=cube-solver-ceheng)

An original Kociemba two-phase Rubik's Cube solver in a single TypeScript file (`main.ts`, Node 22, built-ins only, no network). It answers all 10 instances of a set in one run, well inside the 60-second wall budget.

## How it works

- **Cubie model** (`cp/co/ep/eo`) with the six face-turn tables, verified against the kit's cube model in throwaway tests.
- **Coordinates**: phase 1 — corner twist (0..2186), edge flip (0..2047), slice combination (0..494); phase 2 — corner permutation (0..40319), UD-edge permutation (0..40319), slice permutation (0..23).
- **No shipped tables**: every move table and every pruning table (slice×twist, slice×flip, slice×corner-perm, slice×edge-perm) is built at startup by BFS from the goal into typed arrays.
- **Search**: phase-1 DFS in increasing phase-1 depth, phase-2 IDA* at every G1 node, with the standard move restrictions (no face twice running, opposite faces in one order only). It keeps searching for shorter solutions until the per-view node budget is spent, and stops early at 15 moves (full points for par 15–16).
- **Six views**: the identity, the inverse cube, and the two whole-cube axis rotations (about the F axis and about the R axis, solved as conjugates and mapped back), each alone and combined with the inverse — the shortest solution across views wins.
- **Determinism**: every search limit is a fixed node budget; the program never reads the wall clock, so two runs on the same set write byte-identical outputs.

## Results on the practice set

| | score | avg length | time |
|---|---|---|---|
| House baseline (two-phase 1.0.0, first solution) | 564,967 | 21.8 | 2.2 s |
| This solver | **715,552** | **18.5** | ~7 s |

All 10 practice cubes solved; on 24 extra scrambles drawn with the kit generator's rule (16–18 moves, no cancelling neighbours) it solved 24/24 at avg 18.5 moves, and two consecutive runs were byte-identical.

## Run it

```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

It reads `MAKEFUN_INPUT_DIR/<id>/cube.txt` (54-letter facelet strings) and writes `MAKEFUN_OUTPUT_DIR/<id>/solution.txt` (whitespace-separated move tokens, half-turn metric) for each instance.
