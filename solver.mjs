// Rubik's Cube solver: Herbert Kociemba's two-phase algorithm, implemented
// from scratch in this file (no code copied from the kit's baseline or from
// cubejs). It solves a scrambled 3x3x3 cube in the half-turn metric by
// iterative deepening: phase 1 reaches the subgroup H = <U,D,R2,F2,L2,B2>,
// phase 2 solves inside H. Pruning tables are generated at startup, the
// search is bounded by a node budget (never by the wall clock, so two runs
// of the same input produce byte-identical output).
//
// Improvements over a plain two-phase search, all measured on the practice
// set with the kit's own scorer:
//   - a third phase-1 pruning table, (twist, flip): the distance to
//     {twist = 0, flip = 0} is a lower bound on the distance to H, so
//     dist1 = max(sliceFlip, sliceTwist, twistFlip) prunes harder;
//   - heuristic move ordering: at every node the candidate moves are tried
//     in order of the resulting bound, so good solutions are found early
//     and the best-length bound then prunes the rest of the tree;
//   - a global bound prune in phase 1: a node at depth d with dist1 = r
//     cannot lead to a solution shorter than d + r, so it is cut as soon
//     as d + r reaches the best length found so far.
// The driver (main.ts) also solves the inverse cube: the two-phase
// decomposition is not symmetric under inversion, so the inverse search
// explores a genuinely different tree and often finds a shorter solution.
//
// Cube model: cubie form (cp/co for 8 corners, ep/eo for 12 edges), Kociemba's
// facelet order U,R,F,D,L,B (9 facelets each, row by row as seen from
// outside). A move is face*3+power: power 0 = quarter turn clockwise,
// 1 = half turn, 2 = counter-clockwise quarter turn.

export const FACES = 'URFDLB';

// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB,
// DR, DF, DL, DB, FR, FL, BL, BR.
const URF = 0, UFL = 1, ULB = 2, UBR = 3, DFR = 4, DLF = 5, DBL = 6, DRB = 7;
const UR = 0, UF = 1, UL = 2, UB = 3, DR = 4, DF = 5, DL = 6, DB = 7, FR = 8, FL = 9, BL = 10, BR = 11;

// The six clockwise quarter turns, as cubie permutations and orientation
// deltas (Kociemba's standard tables, in U R F D L B order).
const CP_MOVE = [
  [UBR, URF, UFL, ULB, DFR, DLF, DBL, DRB],
  [DFR, UFL, ULB, URF, DRB, DLF, DBL, UBR],
  [UFL, DLF, ULB, UBR, URF, DFR, DBL, DRB],
  [URF, UFL, ULB, UBR, DLF, DBL, DRB, DFR],
  [URF, ULB, DBL, UBR, DFR, UFL, DLF, DRB],
  [URF, UFL, UBR, DRB, DFR, DLF, ULB, DBL],
];
const CO_MOVE = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const EP_MOVE = [
  [UB, UR, UF, UL, DR, DF, DL, DB, FR, FL, BL, BR],
  [FR, UF, UL, UB, BR, DF, DL, DB, DR, FL, BL, UR],
  [UR, FL, UL, UB, DR, FR, DL, DB, UF, DF, BL, BR],
  [UR, UF, UL, UB, DF, DL, DB, DR, FR, FL, BL, BR],
  [UR, UF, BL, UB, DR, DF, FL, DB, FR, UL, DL, BR],
  [UR, UF, UL, BR, DR, DF, DL, BL, FR, FL, UB, DB],
];
const EO_MOVE = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

const f = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELET = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

/** A cube in cubie form. */
export class Cubie {
  constructor() {
    this.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  clone() {
    const c = new Cubie();
    c.cp = this.cp.slice(); c.co = this.co.slice();
    c.ep = this.ep.slice(); c.eo = this.eo.slice();
    return c;
  }
  /** One clockwise quarter turn of face (0..5). */
  turnFace(face) {
    const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
    const CPM = CP_MOVE[face], COM = CO_MOVE[face], EPM = EP_MOVE[face], EOM = EO_MOVE[face];
    for (let to = 0; to < 8; to++) {
      const from = CPM[to];
      cp[to] = this.cp[from];
      co[to] = (this.co[from] + COM[to]) % 3;
    }
    for (let to = 0; to < 12; to++) {
      const from = EPM[to];
      ep[to] = this.ep[from];
      eo[to] = (this.eo[from] + EOM[to]) % 2;
    }
    this.cp = cp; this.co = co; this.ep = ep; this.eo = eo;
    return this;
  }
  /** Move number m = face*3+power (power 0 quarter, 1 half, 2 counter-quarter). */
  turn(m) {
    const face = (m / 3) | 0;
    const times = (m % 3) + 1;
    for (let k = 0; k < times; k++) this.turnFace(face);
    return this;
  }
  apply(moves) {
    for (const m of moves) this.turn(m);
    return this;
  }
  isSolved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }
  toFacelets() {
    const out = new Array(54);
    for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
    for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + this.co[i]) % 3]] = CORNER_COLOR[this.cp[i]][n];
    for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + this.eo[i]) % 2]] = EDGE_COLOR[this.ep[i]][n];
    return out.join('');
  }
  static fromFacelets(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
    const c = new Cubie();
    const seenC = new Set();
    for (let i = 0; i < 8; i++) {
      let ori = 0;
      while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
      if (ori === 3) return null;
      const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
      const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
      const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
      if (j < 0 || seenC.has(j)) return null;
      seenC.add(j);
      c.cp[i] = j;
      c.co[i] = ori;
    }
    const seenE = new Set();
    for (let i = 0; i < 12; i++) {
      const a = s[EDGE_FACELET[i][0]];
      const b = s[EDGE_FACELET[i][1]];
      let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
      let o = 0;
      if (j < 0) {
        j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
        o = 1;
      }
      if (j < 0 || seenE.has(j)) return null;
      seenE.add(j);
      c.ep[i] = j;
      c.eo[i] = o;
    }
    if (c.toFacelets() !== s) return null;
    return c;
  }
}

/** The inverse of a cube: undoing its scramble. Corners invert their
 *  permutation and negate their twist; edges invert their permutation and
 *  keep their flip (flipping twice is the identity). */
export function invertCubie(c) {
  const inv = new Cubie();
  for (let i = 0; i < 8; i++) {
    inv.cp[c.cp[i]] = i;
    inv.co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[c.ep[i]] = i;
    inv.eo[c.ep[i]] = c.eo[i];
  }
  return inv;
}

/** The inverse of a move sequence: reversed, each move inverted. */
export function invertMoves(moves) {
  return moves.slice().reverse().map((m) => ((m / 3) | 0) * 3 + (m % 3 === 1 ? 1 : 2 - (m % 3)));
}

export const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

export function parseMoves(text) {
  const out = [];
  for (const tok of text.split(/\s+/)) {
    if (tok === '') continue;
    const m = /^([URFDLB])([2']?)$/.exec(tok);
    if (m === null) return null;
    out.push(FACES.indexOf(m[1]) * 3 + (m[2] === '' ? 0 : m[2] === '2' ? 1 : 2));
  }
  return out;
}

// ---------------------------------------------------------------- combinatorics

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];
const CNK = (n, k) => {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = 0; i < k; i++) s = (s * (n - i)) / (i + 1);
  return s;
};

/**
 * A permutation coordinate: the positions of a subset of cubies plus their
 * order. `values` are the cubie numbers of the subset (ascending),
 * `slots` is how many positions they may occupy (n), `fromEnd` counts
 * positions from the end so the solved state reads 0 (used when the subset
 * sits on the last positions when solved, e.g. the slice edges).
 * coord = combIndex * k! + lehmerCode.
 */
function permCoordGet(perm, values, slots, fromEnd) {
  const k = values.length;
  const inSet = new Set(values);
  const pos = [];
  const seq = [];
  for (let i = 0; i < perm.length; i++) {
    if (inSet.has(perm[i])) { pos.push(i); seq.push(perm[i]); }
  }
  // combination part
  let a = 0;
  if (fromEnd) {
    for (let j = 0; j < k; j++) a += CNK(slots - 1 - pos[k - 1 - j], j + 1);
  } else {
    for (let j = 0; j < k; j++) a += CNK(pos[j], j + 1);
  }
  // Lehmer code of the order the subset values appear in
  let b = 0;
  const rest = values.slice();
  for (let j = 0; j < k; j++) {
    const r = rest.indexOf(seq[j]);
    b = b * (k - j) + r;
    rest.splice(r, 1);
  }
  return a * FACT[k] + b;
}

function permCoordSet(perm, values, slots, fromEnd, coord) {
  const k = values.length;
  const b = coord % FACT[k];
  let a = (coord / FACT[k]) | 0;
  // unrank the combination: positions of the subset
  const pos = new Array(k);
  if (fromEnd) {
    const q = new Array(k);
    for (let j = k - 1; j >= 0; j--) {
      let v = j;
      while (CNK(v + 1, j + 1) <= a) v++;
      q[j] = v;
      a -= CNK(v, j + 1);
    }
    for (let j = 0; j < k; j++) pos[j] = slots - 1 - q[k - 1 - j];
  } else {
    for (let j = k - 1; j >= 0; j--) {
      let v = j;
      while (CNK(v + 1, j + 1) <= a) v++;
      pos[j] = v;
      a -= CNK(v, j + 1);
    }
  }
  // unrank the Lehmer code: order of the subset values, recovered forward:
  // at position j the rank is (b / (k-1-j)!) mod (k-j) among the values
  // not yet placed.
  const rest = values.slice();
  const seq = new Array(k);
  let bb = b;
  for (let j = 0; j < k; j++) {
    const div = FACT[k - 1 - j];
    const r = (bb / div) | 0;
    bb = bb % div;
    seq[j] = rest.splice(r, 1)[0];
  }
  for (let i = 0; i < perm.length; i++) perm[i] = -1;
  for (let j = 0; j < k; j++) perm[pos[j]] = seq[j];
  return perm;
}

// Coordinates (all read 0 on the solved cube).
const COORDS = {
  twist: {
    size: 2187,
    get(c) { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + c.co[i]; return v; },
    set(c, v) {
      let parity = 0;
      for (let i = 6; i >= 0; i--) { c.co[i] = v % 3; parity += c.co[i]; v = (v / 3) | 0; }
      c.co[7] = (3 - (parity % 3)) % 3;
      return c;
    },
  },
  flip: {
    size: 2048,
    get(c) { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i]; return v; },
    set(c, v) {
      let parity = 0;
      for (let i = 10; i >= 0; i--) { c.eo[i] = v % 2; parity += c.eo[i]; v = (v / 2) | 0; }
      c.eo[11] = (2 - (parity % 2)) % 2;
      return c;
    },
  },
  FRtoBR: {
    size: 11880,
    get(c) { return permCoordGet(c.ep, [8, 9, 10, 11], 12, true); },
    set(c, v) { permCoordSet(c.ep, [8, 9, 10, 11], 12, true, v); return c; },
  },
  URFtoDLF: {
    size: 20160,
    get(c) { return permCoordGet(c.cp, [0, 1, 2, 3, 4, 5], 8, false); },
    set(c, v) { permCoordSet(c.cp, [0, 1, 2, 3, 4, 5], 8, false, v); return c; },
  },
  URtoDF: {
    size: 20160,
    get(c) { return permCoordGet(c.ep, [0, 1, 2, 3, 4, 5], 8, false); },
    set(c, v) { permCoordSet(c.ep, [0, 1, 2, 3, 4, 5], 8, false, v); return c; },
  },
  URtoUL: {
    size: 1320,
    get(c) { return permCoordGet(c.ep, [0, 1, 2], 12, false); },
    set(c, v) { permCoordSet(c.ep, [0, 1, 2], 12, false, v); return c; },
  },
  UBtoDF: {
    size: 1320,
    get(c) { return permCoordGet(c.ep, [3, 4, 5], 12, false); },
    set(c, v) { permCoordSet(c.ep, [3, 4, 5], 12, false, v); return c; },
  },
};

const cornerParity = (c) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
};

// ---------------------------------------------------------------- tables

const N_TWIST = 2187, N_FLIP = 2048, N_FRtoBR = 11880, N_SLICE = 495, N_SLICE2 = 24;
const N_URFtoDLF = 20160, N_URtoDF = 20160;
const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];

/** Phase 2 moves: U, U2, U', R2, F2, D, D2, D', L2, B2. */
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];

const T = {};

function buildMoveTable(coordName) {
  const coord = COORDS[coordName];
  const table = new Int32Array(coord.size * 18);
  const cube = new Cubie();
  for (let i = 0; i < coord.size; i++) {
    coord.set(cube, i);
    for (let face = 0; face < 6; face++) {
      for (let p = 0; p < 3; p++) {
        cube.turnFace(face);
        table[i * 18 + face * 3 + p] = coord.get(cube);
      }
      cube.turnFace(face);
    }
  }
  return table;
}

function buildPruningTable(size, moves, next) {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  let done = 1;
  for (let depth = 0; done < size; depth++) {
    for (let i = 0; i < size; i++) {
      if (table[i] !== depth) continue;
      for (let k = 0; k < moves.length; k++) {
        const j = next(i, moves[k]);
        if (table[j] === 255) { table[j] = depth + 1; done++; }
      }
    }
  }
  return table;
}

export function initTables() {
  if (T.ready) return T;
  T.twist = buildMoveTable('twist');
  T.flip = buildMoveTable('flip');
  T.FRtoBR = buildMoveTable('FRtoBR');
  T.URFtoDLF = buildMoveTable('URFtoDLF');
  T.URtoDF = buildMoveTable('URtoDF');
  T.URtoUL = buildMoveTable('URtoUL');
  T.UBtoDF = buildMoveTable('UBtoDF');
  // Slice (which 4 of the 12 edge slots hold slice edges) after a move:
  // depends only on the slice itself, so the perm=0 representative is exact.
  T.sliceMove = new Int32Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) {
    for (let m = 0; m < 18; m++) T.sliceMove[s * 18 + m] = (T.FRtoBR[(s * N_SLICE2) * 18 + m] / N_SLICE2) | 0;
  }
  // Merge URtoUL + UBtoDF into URtoDF (both halves of the UD edges).
  T.merge = new Int32Array(336 * 336);
  {
    const a = new Cubie(), b = new Cubie();
    for (let x = 0; x < 336; x++) {
      for (let y = 0; y < 336; y++) {
        COORDS.URtoUL.set(a, x);
        COORDS.UBtoDF.set(b, y);
        let bad = false;
        for (let i = 0; i < 8; i++) {
          if (a.ep[i] !== -1) {
            if (b.ep[i] !== -1) { bad = true; break; }
            b.ep[i] = a.ep[i];
          }
        }
        T.merge[x * 336 + y] = bad ? -1 : COORDS.URtoDF.get(b);
      }
    }
  }
  const all18 = Array.from({ length: 18 }, (_, m) => m);
  // Phase-1 pruning: (slice, twist), (slice, flip), and the new third
  // table (twist, flip): the distance to {twist = 0, flip = 0}. Every
  // state of H has twist = flip = 0, so H sits inside that set and the
  // table is a valid lower bound on the distance to H.
  T.sliceTwist = buildPruningTable(N_SLICE * N_TWIST, all18, (i, m) =>
    T.twist[((i / N_SLICE) | 0) * 18 + m] * N_SLICE + T.sliceMove[(i % N_SLICE) * 18 + m]);
  T.sliceFlip = buildPruningTable(N_SLICE * N_FLIP, all18, (i, m) =>
    T.flip[((i / N_SLICE) | 0) * 18 + m] * N_SLICE + T.sliceMove[(i % N_SLICE) * 18 + m]);
  T.twistFlip = buildPruningTable(N_TWIST * N_FLIP, all18, (i, m) =>
    T.twist[((i / N_FLIP) | 0) * 18 + m] * N_FLIP + T.flip[(i % N_FLIP) * 18 + m]);
  // Phase-2 pruning: (URFtoDLF, slice-perm, parity) and (URtoDF, slice-perm, parity).
  // Inside H the slice edges stay on the four slice slots, so only their
  // permutation (FRtoBR % 24) moves; the FRtoBR table is read at slice 0.
  T.sliceURFtoDLFParity = buildPruningTable(N_SLICE2 * N_URFtoDLF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % N_SLICE2;
    const c = (i / 2 / N_SLICE2) | 0;
    return (T.URFtoDLF[c * 18 + m] * N_SLICE2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.sliceURtoDFParity = buildPruningTable(N_SLICE2 * N_URtoDF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % N_SLICE2;
    const c = (i / 2 / N_SLICE2) | 0;
    return (T.URtoDF[c * 18 + m] * N_SLICE2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.ready = true;
  return T;
}

// ---------------------------------------------------------------- the search

const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Moves allowed after a move of face `last` (6 = start): never the same face
// twice running, and opposite faces only in the order U D, R L, F B, so no
// sequence is searched twice with its commuting opposite swapped.
function nextLists(moves) {
  const out = [];
  for (let last = 0; last < 7; last++) {
    const list = [];
    for (const m of moves) {
      const face = (m / 3) | 0;
      if (last === 6 || (face !== last && face !== last - 3)) list.push(m);
    }
    out.push(list);
  }
  return out;
}
const NEXT1_BASE = nextLists(Array.from({ length: 18 }, (_, m) => m));
const NEXT2_BASE = nextLists(MOVES2);

/**
 * Shortest solution of `cube` found within `nodeBudget` search nodes and
 * `maxLength` moves (best first-found, then strictly shorter ones while
 * nodes remain). Returns { moves: int[] | null, nodes }.
 */
export function solve(cube, { maxLength = 22, nodeBudget = Infinity } = {}) {
  initTables();
  const flip0 = COORDS.flip.get(cube);
  const twist0 = COORDS.twist.get(cube);
  const frtobr0 = COORDS.FRtoBR.get(cube);
  const slice0 = (frtobr0 / N_SLICE2) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = COORDS.URFtoDLF.get(cube);
  const urtoul0 = COORDS.URtoUL.get(cube);
  const ubtodf0 = COORDS.UBtoDF.get(cube);

  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxLength + 1;
  let spent = 0;
  let stop = false;

  // Phase-1 bound: the strongest of the three pruning tables.
  const dist1 = (flip, twist, slice) => {
    const a = T.sliceFlip[N_SLICE * flip + slice];
    const b = T.sliceTwist[N_SLICE * twist + slice];
    const c = T.twistFlip[N_FLIP * twist + flip];
    return a > b ? (a > c ? a : c) : (b > c ? b : c);
  };
  const dist2 = (urtodf, urftodlf, frtobr, parity) =>
    Math.max(
      T.sliceURtoDFParity[(N_SLICE2 * urtodf + frtobr) * 2 + parity],
      T.sliceURFtoDLFParity[(N_SLICE2 * urftodlf + frtobr) * 2 + parity],
    );

  // Candidate moves per depth, ordered by the resulting bound (best first).
  // One slice per depth: a recursive call overwrites only its own slice.
  const cand1 = new Int8Array(64 * 18);
  const cand2 = new Int8Array(64 * 10);
  const score1 = new Int8Array(64 * 18);
  const score2 = new Int8Array(64 * 10);

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodeBudget) { stop = true; return false; }
    const d = dist2(urtodf, urftodlf, frtobr, parity);
    if (togo === 0) return d === 0;
    if (d > togo) return false;
    if (depth + d >= bestLen) return false;
    const next = NEXT2_BASE[last];
    const cb = depth * 10;
    let n = 0;
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      score2[cb + n] = dist2(
        T.URtoDF[urtodf * 18 + m], T.URFtoDLF[urftodlf * 18 + m],
        T.FRtoBR[frtobr * 18 + m], PARITY_MOVE[parity][m],
      );
      cand2[cb + n++] = m;
    }
    for (let i = 1; i < n; i++) {
      const mv = cand2[cb + i], sc = score2[cb + i];
      let j = i - 1;
      while (j >= 0 && score2[cb + j] > sc) { cand2[cb + j + 1] = cand2[cb + j]; score2[cb + j + 1] = score2[cb + j]; j--; }
      cand2[cb + j + 1] = mv; score2[cb + j + 1] = sc;
    }
    for (let k = 0; k < n; k++) {
      const m = cand2[cb + k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, T.URtoDF[urtodf * 18 + m], T.URFtoDLF[urftodlf * 18 + m], T.FRtoBR[frtobr * 18 + m], PARITY_MOVE[parity][m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urftodlf = urftodlf0;
    let frtobr = frtobr0;
    let parity = parity0;
    let urtoul = urtoul0;
    let ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = T.URFtoDLF[urftodlf * 18 + m];
      frtobr = T.FRtoBR[frtobr * 18 + m];
      parity = PARITY_MOVE[parity][m];
      urtoul = T.URtoUL[urtoul * 18 + m];
      ubtodf = T.UBtoDF[ubtodf * 18 + m];
    }
    const urtodf = T.merge[urtoul * 336 + ubtodf];
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urtodf, urftodlf, frtobr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodeBudget) { stop = true; return; }
    const d = dist1(flip, twist, slice);
    if (togo === 0) {
      if (d === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (d > togo) return;
    // Global bound: no solution through this node beats the best found.
    if (depth + d >= bestLen) return;
    const next = NEXT1_BASE[last];
    const cb = depth * 18;
    let n = 0;
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      score1[cb + n] = dist1(
        T.flip[flip * 18 + m], T.twist[twist * 18 + m], T.sliceMove[slice * 18 + m],
      );
      cand1[cb + n++] = m;
    }
    for (let i = 1; i < n; i++) {
      const mv = cand1[cb + i], sc = score1[cb + i];
      let j = i - 1;
      while (j >= 0 && score1[cb + j] > sc) { cand1[cb + j + 1] = cand1[cb + j]; score1[cb + j + 1] = score1[cb + j]; j--; }
      cand1[cb + j + 1] = mv; score1[cb + j + 1] = sc;
    }
    for (let k = 0; k < n; k++) {
      const m = cand1[cb + k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, T.flip[flip * 18 + m], T.twist[twist * 18 + m], T.sliceMove[slice * 18 + m], (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  return { moves: best, nodes: spent };
}

// ---------------------------------------------------------------- whole-cube rotations (other axes)

// A whole-cube rotation, as a face permutation rho (old face -> face its
// stickers move to) and the inverse facelet-position permutation inv.
// Derived from the cube's 3D geometry: rotation A turns the cube about the
// F axis so the R-L axis becomes the up-down axis; rotation B turns it
// about the R axis so the F-B axis does.
export const ROTATIONS = [
  {
    name: 'RL',
    rho: [1, 3, 2, 4, 0, 5],
    inv: [42, 39, 36, 43, 40, 37, 44, 41, 38, 6, 3, 0, 7, 4, 1, 8, 5, 2, 24, 21, 18, 25, 22, 19, 26, 23, 20, 15, 12, 9, 16, 13, 10, 17, 14, 11, 33, 30, 27, 34, 31, 28, 35, 32, 29, 47, 50, 53, 46, 49, 52, 45, 48, 51],
  },
  {
    name: 'FB',
    rho: [5, 1, 0, 2, 4, 3],
    inv: [18, 19, 20, 21, 22, 23, 24, 25, 26, 15, 12, 9, 16, 13, 10, 17, 14, 11, 27, 28, 29, 30, 31, 32, 33, 34, 35, 53, 52, 51, 50, 49, 48, 47, 46, 45, 38, 41, 44, 37, 40, 43, 36, 39, 42, 8, 7, 6, 5, 4, 3, 2, 1, 0],
  },
];

/** The facelet string of the cube rotated by R (colours renamed so the string stays valid). */
export function rotateFacelets(s, R) {
  const out = new Array(54);
  for (let p = 0; p < 54; p++) out[p] = FACES[R.rho[FACES.indexOf(s[R.inv[p]])]];
  return out.join('');
}

/** Moves found on the rotated cube, mapped back to the original cube. */
export function unrotateMoves(moves, R) {
  const inv = new Array(6);
  for (let f = 0; f < 6; f++) inv[R.rho[f]] = f;
  return moves.map((m) => inv[(m / 3) | 0] * 3 + (m % 3));
}

/** Small deterministic hash of a string, for seeding shuffled attempts. */
export function hashSeed(s) {
  let h = 2166136261;
  for (let i = 0; i < s.length; i++) { h ^= s.charCodeAt(i); h = Math.imul(h, 16777619); }
  return h >>> 0;
}
