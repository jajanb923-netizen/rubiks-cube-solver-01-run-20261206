# rubiks-cube-solver-01-run-20261206

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/jajanb923-netizen/rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/jajanb923-netizen/rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

Entry for the make.fun bounty [rubiks-cube-solver-01-run-20261206](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206):
solve 10 scrambled 3x3x3 cubes as short as possible in the half-turn metric, one 60-second wall for the set.

## Approach

Kociemba's two-phase algorithm (derived from the kit's house baseline two-phase 1.0.0, MIT — see `NOTICE`),
strengthened three ways:

- a joint flip+twist phase-1 pruning table on top of the baseline's pairwise tables, so the phase-1
  distance bound is tighter and the search tree smaller;
- child pre-pruning in phase 1 (children whose distance bound exceeds the depth left never consume the
  node budget) and a leaner search that replays the phase-1 path at a leaf instead of carrying phase-2
  coordinates down every node;
- all 12 views of each cube are searched — the 6 choices of phase-2 axis, each on the cube and on its
  inverse — with the incumbent solution length passed along as the bound to beat.

Work is budgeted by expanding-node count, never by the clock, so two executions produce byte-identical
output. Every candidate solution is replayed on the original cube before it can win.

## Layout

- `main.ts` — entrypoint: reads `/input/<id>/cube.txt`, writes `/output/<id>/solution.txt`
- `solver.mjs` — coordinates, move/pruning tables and the two-phase search
- `cube.mjs` — cubie model and facelet conversion (from the kit baseline, MIT)

Run locally against the kit's practice set:

    mkdir -p out && MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
