# Rubik's Cube Solver

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/dickiyudi/makefun-rubiks-cube-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/dickiyudi/makefun-rubiks-cube-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)

A fast 3x3x3 Rubik's Cube solver for [make.fun's "Build the best Rubik's Cube solver" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129). One program answers a whole set of 10 scrambled cubes in a single run, writing a short move string for each.

## How it works

Herbert Kociemba's two-phase algorithm, implemented from scratch in a single
file (`main.ts`, Node 22, no dependencies):

- The cube is held in cubie form (corner/edge permutation + orientation).
- **Phase 1** drives the cube into the subgroup H (all cubies oriented, the
  four UD-slice edges in the slice) with any of the 18 face turns.
- **Phase 2** finishes it with the ten turns that stay in H (U/D quarters and
  R/L/F/B half turns).
- Both phases are depth-first searches guided by pruning tables built at run
  time by breadth-first search: (slice, twist) and (slice, flip) joint
  distances for phase 1; (corner perm, slice perm) and (edge perm, slice perm)
  joint distances for phase 2. Phase 2 also tries the most promising moves
  first, ordered by the heuristic.
- The search enumerates many phase-1 prefixes per depth, ranks them by the
  phase-2 lower bound, and tries to complete them to shorter and shorter
  totals (22, 21, 20, ...). Every budget is a node count, never the wall
  clock, so two runs write identical bytes.

## Results

On the practice set (10 cubes, 16–18 move scrambles) it scores **625,807**
against the house two-phase 1.0.0 baseline's **564,967**, with solutions of
16–22 moves (average 20.4, baseline 21.8). The whole set solves in about
2 seconds on top of ~1 second of table building, far inside the 60-second
wall budget. Entries close 2 December 2026, 19:00 WIB; the scored set is drawn
after the deadline, so these practice numbers are a guide, not a guarantee —
but the margin (about +61,000 points) and the never-unsolved fallback make
beating the baseline on the scored set likely.

## Run it locally

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

`main.ts` reads `/input/<id>/cube.txt` (or `MAKEFUN_INPUT_DIR`) and writes
`/output/<id>/solution.txt` (or `MAKEFUN_OUTPUT_DIR`) for every instance,
creating each output directory itself. Moves are space-separated in the
half-turn metric (`U`, `U2`, `U'` each count one move).

## License

MIT — see [LICENSE](LICENSE).
