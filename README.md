# Rubik's Cube Solver v2 — two-phase, node-budgeted short search

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/lumuti118/makefun-rubiks-cube-v2/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/lumuti118/makefun-rubiks-cube-v2/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)

A from-scratch two-phase (Kociemba) Rubik's Cube solver in a single `main.ts`
(Node 22, no dependencies). It answers all 10 cubes of a set in one run,
inside the 60 s wall, deterministically.

## What v2 does differently from v1

The house baseline stops at its **first** solution (≤ 22 moves). v1 kept
searching for shorter ones inside fixed node budgets, from three axes and two
move orders. v2 keeps all of that and adds two things:

- **Passes share what they learn.** Once a pass finds a solution of length
  L, every later pass is capped at L−1 — it only hunts for something strictly
  shorter, instead of climbing back down from 22 moves again.
- **A third move order**, so each cube gets nine passes (3 axes × 3 orders)
  instead of six.
- **An ordered deep pass for stubborn cubes.** A second solver whose phase 1
  tries improving moves first (successors ordered by their pruning bound) and
  whose budget counts only nodes it really enters, so the budget buys real
  search instead of pruned entries. It runs only on cubes whose incumbent is
  20 moves or longer, at most three times per run. On the practice set it
  cracked i004 from 20 moves down to 15 (par 14).

How it works:

- Phase 1: iterative deepening into the `<U,D,R2,F2,L2,B2>` subgroup, with
  twist / flip / slice pruning tables built at runtime (~2 s).
- Phase 2: inside the remaining length, with slice-permutation + parity
  pruning tables.
- Three axes: the cube is solved with U/D, F/B, and R/L as the phase-2 axis
  (whole-cube rotation = conjugation, expressed as a facelet permutation plus
  a colour rename), keeping the shortest solution found.
- Every solution is verified against the input cube before it is written.

## Practice-set results (grade-local, `--driver process`)

| instance | par | moves | points |
|----------|-----|-------|--------|
| i001 | 14 | 16 | 812.500 |
| i002 | 15 | 19 | 698.615 |
| i003 | 14 | 16 | 812.500 |
| i004 | 14 | 15 | 896.889 |
| i005 | 16 | 17 | 908.651 |
| i006 | 14 | 20 | 592.000 |
| i007 | 14 | 20 | 592.000 |
| i008 | 15 | 19 | 698.615 |
| i009 | 16 | 20 | 712.000 |
| i010 | 15 | 19 | 698.615 |

**Total practice score: 742,238** — vs v1 at 711,750 and the house baseline
(two-phase 1.0.0) at 564,967. Average 18.6 moves per cube (v1: 19.1). All 10
instances answered, two grade-local runs reproduce byte for byte
(`result_sha256`
`51b75c60258a4e5c8356ce5ecd2b50af8d959314390a3e62150ca22aae279e3e`). Wall time
~49 s locally for the full set.

## Run it

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

`main.ts` reads `<input>/<id>/cube.txt` for every `<id>` it finds and writes
`<output>/<id>/solution.txt` (one move string, half-turn metric). No network,
no clock, no randomness: the same input always produces the same bytes.

---

Built for the [make.fun](https://make.fun) bounty
`rubiks-cube-solver-01-run-20261129` — refer a friend with code `7vjqmhmr`.
