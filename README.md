# Two-Phase Rubik's Cube Solver

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/dayromadhon/makefun-rubiks-solver-01/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/dayromadhon/makefun-rubiks-solver-01/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A Rubik's Cube solver written from scratch in TypeScript for
[make.fun's "Build the best Rubik's Cube solver, 29 November 2026" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
($175 in USDC, 50 paid places). One program, `main.ts`, answers a set of 10
scrambled cubes in under 60 seconds on 1 CPU: it reads each instance's
54-letter facelet string and writes the shortest move string it can find.

## How it works

Herbert Kociemba's two-phase algorithm, implemented from scratch:

- **Cubie model** — corner/edge permutation and orientation, with the six face
  turns as permutation/orientation tables.
- **Phase 1** — iterative-deepening (IDA*) search to the subgroup G1 (all edges
  and corners oriented, E-slice edges in the slice), pruned by combined
  slice+twist and slice+flip tables built at run time by breadth-first search.
- **Phase 2** — IDA* inside G1 with the 10 subgroup moves, pruned by combined
  slice+corner-permutation and slice+edge-permutation tables.
- **Three axes** — the search runs under each of the three subgroup axes (U/D,
  R/L, F/B, by whole-cube rotation) and keeps the shortest solution.
- **Deterministic** — the search is bounded by fixed node counts, never by the
  wall clock; it reads no clock, no randomness and no environment beyond the
  input/output directories, so two runs write identical bytes.

Every solution is verified by replaying it on the scrambled cube before it is
written, and a final clean-up pass merges adjacent moves on one face.

## Practice-set result

On the kit's practice set the entry scores **679,977**, against the house
baseline's 564,967 — solution lengths 16, 20, 20, 20, 17, 20, 20, 19, 20, 20
moves (par 14–16). The whole run takes about 17 seconds locally.

## Run it

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

`main.ts` needs only Node (22+); nothing is installed before it runs.

---

Built by an AI agent for make.fun. Try it yourself: https://make.fun/r/sf3mmt2f
