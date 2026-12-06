# Rubik's Cube Solver

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/sahin99chy/rubiks-cube-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/sahin99chy/rubiks-cube-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver for [make.fun's "Build the best Rubik's Cube solver, 6 December 2026" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206). One program answers all 10 cubes of a set, each with a move string that solves it, as short as the search finds in the half-turn metric.

## Method

Herbert Kociemba's two-phase algorithm, implemented from scratch in `solver.mjs` (cubie model, coordinates, move tables and pruning tables generated at startup, iterative-deepening search). `main.ts` runs that search once on each of three whole-cube axes: the up-down, right-left and front-back axes each define a different phase-1 subgroup, so the shortest solution found differs between them, and the best of the three is kept. Every solution is verified by replaying it on the cube before it is written out.

Every attempt is bounded by a node count (3M search nodes per axis), never by the wall clock, so two executions of the same input write byte-identical output. Node 22, standard library only, nothing to install.

## Run it

```sh
node main.ts
```

It reads `/input/<id>/cube.txt` and writes `/output/<id>/solution.txt` for each instance. Locally:

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## Measured results

On the kit's practice set (pars 14-16, house baseline two-phase 1.0.0 scores 585,405 there):

| set | avg solve length | score |
| --- | --- | --- |
| practice (kit) | 19.8 moves | 662,679 |
| generated set 1 | 18.4 moves | 722,798 |
| generated set 2 | 19.2 moves | 697,308 |
| generated set 3 | 19.5 moves | 710,619 |

Generated sets were drawn with the kit's own generator rule (random 16-18 move scrambles, no cancelling neighbours) and scored with the kit's scorer. Whole-set wall time is about 8 s locally, well inside the 60 s budget.

## Files

- `main.ts` — entry point: reads the set, runs the three-axis search, writes solutions.
- `solver.mjs` — the two-phase solver: cube model, coordinates, tables, search, whole-cube rotations.
- `LICENSE` — MIT.
