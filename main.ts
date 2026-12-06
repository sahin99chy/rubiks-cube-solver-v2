// Rubik's Cube solver entry (rubiks-cube-solver-01-run-20261206).
//
// Reads /input/<id>/cube.txt (10 instances), writes
// /output/<id>/solution.txt for each: a move string that solves the cube,
// as short as the search finds in the half-turn metric.
//
// Method: Kociemba two-phase search (solver.mjs, implemented from scratch
// here), run once on each of three whole-cube axes: the up-down, right-left
// and front-back axes each define a different phase-1 subgroup, so the
// shortest solution found differs between them. Each axis is also run on
// the inverse cube: the two-phase decomposition is not symmetric under
// inversion, so the inverse search explores a genuinely different tree and
// often finds a shorter solution, which is inverted back. The shortest
// solution over all six attempts is kept. Every attempt is bounded by a
// node count, never by the wall clock, so two executions of the same input
// write byte-identical output.
//
// Cost control: the tables cost ~4 s to build once, and the six attempts
// are 1M search nodes each (6M per cube, 60M a set), so the set finishes in
// ~14 s on the machine this was tuned on, well inside the 60 s wall even on
// a several-times-slower grader. A fallback with a much larger budget runs
// only if no attempt found a solution at all (never seen in testing).

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import {
  Cubie, moveName, initTables, solve, rotateFacelets, unrotateMoves, ROTATIONS,
  invertCubie, invertMoves,
} from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

// Attempts per cube, in order: the unrotated cube, then the two other axes,
// then the same three on the inverse cube. Each is a full search (first
// solution, then strictly shorter ones while its node budget lasts); the
// shortest solution over all attempts wins.
const ATTEMPTS = [
  { axis: null, inverse: false, budget: 1000000 },
  { axis: 0, inverse: false, budget: 1000000 },
  { axis: 1, inverse: false, budget: 1000000 },
  { axis: null, inverse: true, budget: 1000000 },
  { axis: 0, inverse: true, budget: 1000000 },
  { axis: 1, inverse: true, budget: 1000000 },
];

function solveCube(facelets) {
  const base = Cubie.fromFacelets(facelets);
  if (base === null) throw new Error('cube.txt names no cube');
  const invBase = invertCubie(base);
  const invFacelets = invBase.toFacelets();
  let best = null;
  let bestLen = 23;
  for (const att of ATTEMPTS) {
    const target = att.inverse ? invBase : base;
    const targetFacelets = att.inverse ? invFacelets : facelets;
    let cube = target;
    let rotated = null;
    if (att.axis !== null) {
      rotated = ROTATIONS[att.axis];
      cube = Cubie.fromFacelets(rotateFacelets(targetFacelets, rotated));
    }
    const { moves } = solve(cube, { maxLength: 22, nodeBudget: att.budget });
    if (!moves) continue;
    let back = rotated ? unrotateMoves(moves, rotated) : moves;
    if (att.inverse) back = invertMoves(back);
    // Defence in depth: never trust a solution without replaying it.
    if (!Cubie.fromFacelets(facelets).apply(back).isSolved()) continue;
    if (back.length < bestLen) { best = back; bestLen = back.length; }
  }
  if (best === null) {
    // Never seen in testing (every cube answers within 1M nodes on some
    // attempt), but an unanswered instance would rank below every passing
    // entry, so spend a large budget rather than leave it blank.
    for (const att of ATTEMPTS) {
      const target = att.inverse ? invBase : base;
      const targetFacelets = att.inverse ? invFacelets : facelets;
      let cube = target;
      let rotated = null;
      if (att.axis !== null) {
        rotated = ROTATIONS[att.axis];
        cube = Cubie.fromFacelets(rotateFacelets(targetFacelets, rotated));
      }
      const { moves } = solve(cube, { maxLength: 24, nodeBudget: 20000000 });
      if (!moves) continue;
      let back = rotated ? unrotateMoves(moves, rotated) : moves;
      if (att.inverse) back = invertMoves(back);
      if (!Cubie.fromFacelets(facelets).apply(back).isSolved()) continue;
      if (back.length < bestLen) { best = back; bestLen = back.length; }
      break;
    }
  }
  return best ?? [];
}

initTables();
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const moves = solveCube(facelets);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
