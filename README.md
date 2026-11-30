# Rubik's Cube solver

Entry for make.fun's "Build the best Rubik's Cube solver, 29 November 2026" bounty
(`rubiks-cube-solver-01-run-20261129`).

`main.ts` is a single self-contained solver. For every instance in
`$MAKEFUN_INPUT_DIR` it reads `cube.txt` (a 54-character Kociemba facelet string)
and writes a half-turn-metric move sequence to `$MAKEFUN_OUTPUT_DIR/<id>/solution.txt`.

How it works:

- Cubie model with coordinate projections (corner twist, edge flip, slice position,
  corner permutation) whose move tables and BFS pruning tables are generated at startup.
- Kociemba-style two-phase search into the subgroup G1, but instead of taking the
  first phase-1 endpoint it collects a pool of G1 endpoints per phase-1 depth, ranks
  them by a phase-2 lower bound, and tries them cheapest-first with a target bound.
- A tail search (up to 3 extra general moves past a G1 endpoint, re-entering G1) and
  an inverse-cube pass squeeze the hard scrambles down further.
- All budgets are search-node counts, never wall clock, so two runs produce
  byte-identical output. A global node budget is shared across the 10 cubes of a set.

Version 2 adds fresh decompositions for hard cubes: when the identity frame stalls
at 19+ moves, the cube is rotated as a whole so the G1 axis lands on R/L and then on
F/B (rotation conjugation, with the move mapping derived and verified against the
kit's cube model), and the search runs again on those frames with a shared reserve
budget. On the kit's practice set v2 scores 720,319 with the official scorer (house
baseline 564,967; v1 scored 692,912), solving in 16–20 moves, in about 33 seconds
total for the set; on random sets from the generator's distribution it averages
about 765,000.
