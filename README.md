# Rubik's Cube solver — rubiks-cube-solver-01-run-20261206

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/mokoooo/makefun-rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/mokoooo/makefun-rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

Original Kociemba two-phase solver, written from scratch in-session.
Node 22, stdlib only, nothing installed. Practice score 705,768
vs the house baseline's 585,405 (moves avg 19.0 vs 21.7).

- `main.ts` — I/O only: reads `/input/<id>/cube.txt`, writes
  `/output/<id>/solution.txt`.
- `solver.mjs` — the solver: cubie model with all six face turns derived
  at startup from 3D geometry; coordinates twist / flip / UD-slice
  (phase 1) and corner perm / UD-edge perm / slice perm (phase 2);
  pruning tables generated at startup by BFS (slice+twist, slice+flip,
  slice+corner, slice+edge); search is an exact-depth phase-1 loop with
  phase 2 tried only at goal states at exactly that depth, visited on
  all three cube axes in both directions (six roots) with one shared
  decreasing total-length bound. Budgeted by node count only
  (30,000,000 nodes per cube, shared across roots) — no clock, no
  randomness, so two runs are byte-identical.

## License

MIT (see LICENSE).
