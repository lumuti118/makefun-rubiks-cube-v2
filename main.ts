// Rubik's Cube solver v2 — my own two-phase (Kociemba) solver, written from scratch.
//
// One program, ten cubes, one 60 s wall. For every cube it runs nine passes
// (three whole-cube axes x three move orders) and keeps the shortest solution.
// What makes this v2 different from v1: the passes share what they learn.
// Once a pass finds a solution of length L, every later pass is capped at
// L-1 — it only hunts for something strictly shorter, instead of climbing
// back down from 22 moves again. Same fixed node budgets, same determinism:
// node counts only, never the clock, no randomness, no environment reads.
//
// How it works, in brief:
//   * Cubie model: 8 corners + 12 edges, each with a permutation and an
//     orientation. A move is face*3+power in the half-turn metric.
//   * Coordinates pack one aspect of the cube into a small integer
//     (corner twist, edge flip, slice choice, corner/edge permutations),
//     so a move table (coordinate x 18 moves) and a pruning table
//     (BFS distance to solved, a lower bound) give O(1) lookups in search.
//   * Phase 1: iterative deepening into the <U,D,R2,F2,L2,B2> subgroup.
//   * Phase 2: finish inside the subgroup, where only U/U2/U', D/D2/D',
//     R2, F2, L2, B2 are allowed.
//   * All tables are computed at runtime from the geometry (~2 s); the repo
//     ships no data files.
//   * Every solution is replayed on the input cube and verified solved
//     before it is written out.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
const moveText = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ------------------------------------------------------------------ the cube
// A quarter turn of face f, clockwise as seen from outside that face.
// perm[i] = where the cubie now sitting at position i came from;
// ori[i]  = orientation added to that cubie (mod 3 corners, mod 2 edges).
// These are the cube's geometry, nothing more.
const QUARTER = [
  { // U
    cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  },
  { // R
    cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  },
  { // F
    cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  },
  { // D
    cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  },
  { // L
    cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  },
  { // B
    cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
  },
];

// Facelet slots of each cubie in Kociemba's 54-letter order (U R F D L B).
const slot = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_SLOTS = [
  [slot('U', 9), slot('R', 1), slot('F', 3)],
  [slot('U', 7), slot('F', 1), slot('L', 3)],
  [slot('U', 1), slot('L', 1), slot('B', 3)],
  [slot('U', 3), slot('B', 1), slot('R', 3)],
  [slot('D', 3), slot('F', 9), slot('R', 7)],
  [slot('D', 1), slot('L', 9), slot('F', 7)],
  [slot('D', 7), slot('B', 9), slot('L', 7)],
  [slot('D', 9), slot('R', 9), slot('B', 7)],
];
const EDGE_SLOTS = [
  [slot('U', 6), slot('R', 2)], [slot('U', 8), slot('F', 2)],
  [slot('U', 4), slot('L', 2)], [slot('U', 2), slot('B', 2)],
  [slot('D', 6), slot('R', 8)], [slot('D', 2), slot('F', 8)],
  [slot('D', 4), slot('L', 8)], [slot('D', 8), slot('B', 8)],
  [slot('F', 6), slot('R', 4)], [slot('F', 4), slot('L', 6)],
  [slot('B', 6), slot('L', 4)], [slot('B', 4), slot('R', 6)],
];
const CORNER_NAMES = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_NAMES = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

class Cube {
  constructor() {
    this.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  twistCorners(q) {
    const cp = new Array(8), co = new Array(8);
    for (let to = 0; to < 8; to++) {
      const from = q.cp[to];
      cp[to] = this.cp[from];
      co[to] = (this.co[from] + q.co[to]) % 3;
    }
    this.cp = cp; this.co = co;
    return this;
  }
  twistEdges(q) {
    const ep = new Array(12), eo = new Array(12);
    for (let to = 0; to < 12; to++) {
      const from = q.ep[to];
      ep[to] = this.ep[from];
      eo[to] = (this.eo[from] + q.eo[to]) % 2;
    }
    this.ep = ep; this.eo = eo;
    return this;
  }
  // Move m: face*3+power, applied as power+1 quarter turns.
  doMove(m) {
    const q = QUARTER[(m / 3) | 0];
    for (let k = 0; k <= (m % 3); k++) this.twistCorners(q).twistEdges(q);
    return this;
  }
  solved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }
  facelets() {
    const out = new Array(54);
    for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
    for (let i = 0; i < 8; i++)
      for (let n = 0; n < 3; n++)
        out[CORNER_SLOTS[i][(n + this.co[i]) % 3]] = CORNER_NAMES[this.cp[i]][n];
    for (let i = 0; i < 12; i++)
      for (let n = 0; n < 2; n++)
        out[EDGE_SLOTS[i][(n + this.eo[i]) % 2]] = EDGE_NAMES[this.ep[i]][n];
    return out.join('');
  }
  static parse(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
    const c = new Cube();
    const seenC = new Set(), seenE = new Set();
    for (let i = 0; i < 8; i++) {
      let ori = 0;
      while (ori < 3 && s[CORNER_SLOTS[i][ori]] !== 'U' && s[CORNER_SLOTS[i][ori]] !== 'D') ori++;
      if (ori === 3) return null;
      const a = s[CORNER_SLOTS[i][(ori + 1) % 3]];
      const b = s[CORNER_SLOTS[i][(ori + 2) % 3]];
      const j = CORNER_NAMES.findIndex((cc) => cc[0] === s[CORNER_SLOTS[i][ori]] && cc[1] === a && cc[2] === b);
      if (j < 0 || seenC.has(j)) return null;
      seenC.add(j);
      c.cp[i] = j; c.co[i] = ori;
    }
    for (let i = 0; i < 12; i++) {
      const a = s[EDGE_SLOTS[i][0]], b = s[EDGE_SLOTS[i][1]];
      let j = EDGE_NAMES.findIndex((ec) => ec[0] === a && ec[1] === b);
      let o = 0;
      if (j < 0) { j = EDGE_NAMES.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
      if (j < 0 || seenE.has(j)) return null;
      seenE.add(j);
      c.ep[i] = j; c.eo[i] = o;
    }
    if (c.facelets() !== s) return null;
    return c;
  }
}

// --------------------------------------------------------------- coordinates
// A coordinate is one number describing one aspect of the cube. Two helpers
// cover all of them: orientation coordinates (twist/flip) read as a mixed
// radix number, and permutation coordinates read as
//   combination * (k+1)! + Lehmer rank
// of the chosen cubies among their slots. `end` reads the combination from
// the far end of the permutation (used for the FR..BR slice edges).

const factorial = (n) => { let r = 1; for (let i = 2; i <= n; i++) r *= i; return r; };
const choose = (n, k) => {
  if (n < k || k < 0) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) { s *= i; s /= j; }
  return s;
};
const shiftLeft = (a, l, r) => { const t = a[l]; for (let i = l; i < r; i++) a[i] = a[i + 1]; a[r] = t; };
const shiftRight = (a, l, r) => { const t = a[r]; for (let i = r; i > l; i--) a[i] = a[i - 1]; a[l] = t; };

function permIndex(perm, n, lo, hi, end) {
  const k = hi - lo, f = factorial(k + 1);
  const ours = new Array(k + 1).fill(-1);
  let comb = 0, x = 0;
  if (end) {
    for (let j = n - 1; j >= 0; j--) {
      if (perm[j] >= lo && perm[j] <= hi) { comb += choose(n - 1 - j, x + 1); ours[k - x] = perm[j]; x++; }
    }
  } else {
    for (let j = 0; j < n; j++) {
      if (perm[j] >= lo && perm[j] <= hi) { comb += choose(j, x + 1); ours[x] = perm[j]; x++; }
    }
  }
  let rank = 0;
  for (let j = k; j >= 0; j--) {
    let r = 0;
    while (ours[j] !== lo + j) { shiftLeft(ours, 0, j); r++; }
    rank = (j + 1) * rank + r;
  }
  return comb * f + rank;
}

function permUnindex(idx, n, lo, hi, end, perm) {
  const k = hi - lo, f = factorial(k + 1);
  const ours = [];
  for (let i = 0; i <= k; i++) ours[i] = lo + i;
  let b = idx % f, a = (idx / f) | 0;
  for (let j = 1; j <= k; j++) {
    let r = b % (j + 1);
    b = (b / (j + 1)) | 0;
    while (r-- > 0) shiftRight(ours, 0, j);
  }
  for (let i = 0; i < n; i++) perm[i] = -1;
  let x = k;
  if (end) {
    for (let j = 0; j < n; j++) {
      const c = choose(n - 1 - j, x + 1);
      if (a >= c) { perm[j] = ours[k - x]; a -= c; x--; }
    }
  } else {
    for (let j = n - 1; j >= 0; j--) {
      const c = choose(j, x + 1);
      if (a >= c) { perm[j] = ours[x]; a -= c; x--; }
    }
  }
}

// One coordinate: get(cube) and set(cube, value).
function permCoord(n, lo, hi, end, corners) {
  return {
    get: (c) => permIndex(corners ? c.cp : c.ep, n, lo, hi, end),
    set: (c, v) => permUnindex(v, n, lo, hi, end, corners ? c.cp : c.ep),
  };
}

const COORD = {
  twist: {
    get: (c) => { let v = 0; for (let i = 0; i <= 6; i++) v = 3 * v + c.co[i]; return v; },
    set: (c, v) => {
      let p = 0;
      for (let i = 6; i >= 0; i--) { c.co[i] = v % 3; v = (v / 3) | 0; p += c.co[i]; }
      c.co[7] = (3 - (p % 3)) % 3;
    },
  },
  flip: {
    get: (c) => { let v = 0; for (let i = 0; i <= 10; i++) v = 2 * v + c.eo[i]; return v; },
    set: (c, v) => {
      let p = 0;
      for (let i = 10; i >= 0; i--) { c.eo[i] = v % 2; v = (v / 2) | 0; p += c.eo[i]; }
      c.eo[11] = (2 - (p % 2)) % 2;
    },
  },
  URFtoDLF: permCoord(8, 0, 5, false, true),
  URtoUL: permCoord(12, 0, 2, false, false),
  UBtoDF: permCoord(12, 3, 5, false, false),
  URtoDF: permCoord(12, 0, 5, false, false),
  FRtoBR: permCoord(12, 8, 11, true, false),
};

const cornerParity = (c) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
};

// -------------------------------------------------------------------- tables
const N_TWIST = 2187, N_FLIP = 2048, N_FRtoBR = 11880;
const N_SLICE = 495, N_SLICE2 = 24;
const N_URFtoDLF = 20160, N_URtoDF = 20160, N_URtoUL = 1320, N_UBtoDF = 1320;
// Phase-2 moves: quarter turns of U/D plus half turns of every face.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;
// How a move flips the corner permutation's parity (row: current parity).
const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];

const T = {};

// Move table for one coordinate: table[coord * 18 + move].
function moveTable(coord, size, corners) {
  const table = new Int32Array(size * 18);
  const cube = new Cube();
  const apply = corners ? 'twistCorners' : 'twistEdges';
  for (let i = 0; i < size; i++) {
    COORD[coord].set(cube, i);
    for (let j = 0; j < 6; j++) {
      for (let k = 0; k < 3; k++) {
        cube[apply](QUARTER[j]);
        table[i * 18 + j * 3 + k] = COORD[coord].get(cube);
      }
      cube[apply](QUARTER[j]); // fourth turn restores the coordinate
    }
  }
  return table;
}

// Pruning table by breadth-first search out from 0.
function pruneTable(size, moves, step) {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  const q = new Int32Array(size);
  let head = 0, tail = 0;
  q[tail++] = 0;
  while (head < tail) {
    const i = q[head++];
    const d = table[i];
    for (let n = 0; n < moves.length; n++) {
      const j = step(i, moves[n]);
      if (table[j] === 255) { table[j] = d + 1; q[tail++] = j; }
    }
  }
  return table;
}

function buildTables() {
  if (T.ready) return;
  T.twist = moveTable('twist', N_TWIST, true);
  T.flip = moveTable('flip', N_FLIP, false);
  T.FRtoBR = moveTable('FRtoBR', N_FRtoBR, false);
  T.URFtoDLF = moveTable('URFtoDLF', N_URFtoDLF, true);
  T.URtoDF = moveTable('URtoDF', N_URtoDF, false);
  T.URtoUL = moveTable('URtoUL', N_URtoUL, false);
  T.UBtoDF = moveTable('UBtoDF', N_UBtoDF, false);
  // merge[URtoUL * 336 + UBtoDF] = URtoDF. Inside the subgroup the two half
  // coordinates are each < 336; -1 where they would overlap (never in use).
  T.merge = new Int32Array(336 * 336);
  const a = new Cube(), b = new Cube();
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      COORD.URtoUL.set(a, x);
      COORD.UBtoDF.set(b, y);
      let bad = false;
      for (let i = 0; i < 12; i++) {
        if (a.ep[i] !== -1) {
          if (b.ep[i] !== -1) { bad = true; break; }
          b.ep[i] = a.ep[i];
        }
      }
      T.merge[x * 336 + y] = bad ? -1 : COORD.URtoDF.get(b);
    }
  }
  const all18 = Array.from({ length: 18 }, (_, m) => m);
  // Phase-1 bounds: slice x twist and slice x flip (slice = FRtoBR / 24).
  T.sliceTwist = pruneTable(N_SLICE * N_TWIST, all18, (i, m) => {
    const slice = i % N_SLICE, twist = (i / N_SLICE) | 0;
    return T.twist[twist * 18 + m] * N_SLICE + ((T.FRtoBR[slice * 24 * 18 + m] / 24) | 0);
  });
  T.sliceFlip = pruneTable(N_SLICE * N_FLIP, all18, (i, m) => {
    const slice = i % N_SLICE, flip = (i / N_SLICE) | 0;
    return T.flip[flip * 18 + m] * N_SLICE + ((T.FRtoBR[slice * 24 * 18 + m] / 24) | 0);
  });
  // Phase-2 bounds: (URFtoDLF, slice-perm, parity) and (URtoDF, slice-perm, parity).
  T.sliceURFtoDLFParity = pruneTable(N_SLICE2 * N_URFtoDLF * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % N_SLICE2, c = ((i / 2 / N_SLICE2) | 0);
    return (T.URFtoDLF[c * 18 + m] * N_SLICE2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.sliceURtoDFParity = pruneTable(N_SLICE2 * N_URtoDF * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % N_SLICE2, c = ((i / 2 / N_SLICE2) | 0);
    return (T.URtoDF[c * 18 + m] * N_SLICE2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.ready = true;
}

// -------------------------------------------------------------------- search
// Successor moves for each last face (6 = none): never the same face twice,
// and of an opposite pair only in the order U D, R L, F B (a face may not
// follow the face three below it). `order` is the order moves are tried in.
function successorLists(moves, order) {
  const lists = [];
  for (let last = 0; last < 7; last++) {
    const out = [];
    for (const m of order) {
      if (!moves.includes(m)) continue;
      const face = (m / 3) | 0;
      if (last !== 6 && (face === last || face === last - 3)) continue;
      out.push(m);
    }
    lists.push(Int8Array.from(out));
  }
  return lists;
}

const ORDER_A = Array.from({ length: 18 }, (_, m) => m);
const ORDER_B = [15, 16, 17, 12, 13, 14, 9, 10, 11, 6, 7, 8, 3, 4, 5, 0, 1, 2];
// A third, unrelated face order: a different depth-first prefix per cube,
// so the extra passes look where the first two orders never went.
const ORDER_C = [6, 7, 8, 12, 13, 14, 0, 1, 2, 15, 16, 17, 3, 4, 5, 9, 10, 11];

// Solve one cube. Returns the shortest solution found with total length at
// most maxLen, or null. The search stops after nodeBudget search nodes
// (phase-1 + phase-2 calls counted together); that count is the only budget,
// so the result is identical on every run.
function solveOne(cube, nodeBudget, order, maxLen = 22) {
  buildTables();
  const flip0 = COORD.flip.get(cube);
  const twist0 = COORD.twist.get(cube);
  const frtobr0 = COORD.FRtoBR.get(cube);
  const slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = COORD.URFtoDLF.get(cube);
  const urtoul0 = COORD.URtoUL.get(cube);
  const ubtodf0 = COORD.UBtoDF.get(cube);

  const next1 = successorLists(Array.from({ length: 18 }, (_, m) => m), order);
  const next2 = successorLists(MOVES2, order);
  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxLen + 1;
  let spent = 0;
  let stop = false;

  const bound1 = (flip, twist, slice) =>
    Math.max(T.sliceFlip[N_SLICE * flip + slice], T.sliceTwist[N_SLICE * twist + slice]);
  const bound2 = (urtodf, urftodlf, frtobr, parity) =>
    Math.max(
      T.sliceURtoDFParity[(N_SLICE2 * urtodf + frtobr) * 2 + parity],
      T.sliceURFtoDLFParity[(N_SLICE2 * urftodlf + frtobr) * 2 + parity],
    );

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodeBudget) { stop = true; return false; }
    if (togo === 0) return bound2(urtodf, urftodlf, frtobr, parity) === 0;
    if (bound2(urtodf, urftodlf, frtobr, parity) > togo) return false;
    const next = next2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1,
        T.URtoDF[urtodf * 18 + m], T.URFtoDLF[urftodlf * 18 + m],
        T.FRtoBR[frtobr * 18 + m], PARITY_MOVE[parity][m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function tryPhase2(d1) {
    let urftodlf = urftodlf0, frtobr = frtobr0, parity = parity0;
    let urtoul = urtoul0, ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = T.URFtoDLF[urftodlf * 18 + m];
      frtobr = T.FRtoBR[frtobr * 18 + m];
      parity = PARITY_MOVE[parity][m];
      urtoul = T.URtoUL[urtoul * 18 + m];
      ubtodf = T.UBtoDF[ubtodf * 18 + m];
    }
    const urtodf = T.merge[urtoul * 336 + ubtodf];
    if (urtodf < 0) return;
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = bound2(urtodf, urftodlf, frtobr, parity);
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
    if (togo === 0) {
      // A phase-1 ending in a phase-2 move is a duplicate of a shorter
      // phase 1, so only start phase 2 from other endings.
      if (bound1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) tryPhase2(depth);
      return;
    }
    if (bound1(flip, twist, slice) > togo) return;
    const next = next1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1,
        T.flip[flip * 18 + m], T.twist[twist * 18 + m],
        (T.FRtoBR[slice * 24 * 18 + m] / 24) | 0, (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  return best;
}

// ------------------------------------------------------------- other axes
// The same cube solved with F/B (axis 1) or R/L (axis 2) as the phase-2
// axis explores a genuinely different space. Changing axis is a whole-cube
// rotation: permute the facelets by the rotation AND rename each colour by
// the rotation's face map, so the result is still a valid cube string.
// axis 0 = identity (U/D). axis 1 = 90 deg clockwise seen from R.
// axis 2 = 90 deg clockwise seen from F.
const ROT = [
  { face: [0, 1, 2, 3, 4, 5], cornerPos: [0, 1, 2, 3, 4, 5, 6, 7], edgePos: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], invFace: [0, 1, 2, 3, 4, 5] },
  { face: [5, 1, 0, 2, 4, 3], cornerPos: [3, 2, 6, 7, 0, 1, 5, 4], edgePos: [11, 3, 10, 7, 8, 1, 9, 5, 0, 2, 6, 4], invFace: [2, 1, 3, 5, 4, 0] },
  { face: [1, 3, 2, 4, 0, 5], cornerPos: [4, 0, 3, 7, 5, 1, 2, 6], edgePos: [4, 8, 0, 11, 6, 9, 2, 10, 5, 1, 3, 7], invFace: [4, 0, 2, 1, 3, 5] },
];

function relabelFacelets(s, r) {
  const P = new Array(54);
  for (let f = 0; f < 6; f++) P[9 * f + 4] = 9 * r.face[f] + 4;
  for (let p = 0; p < 8; p++) {
    const q = r.cornerPos[p];
    for (let n = 0; n < 3; n++) {
      const i = CORNER_SLOTS[p][n];
      const f2 = r.face[(i / 9) | 0];
      for (let m = 0; m < 3; m++) {
        if (((CORNER_SLOTS[q][m] / 9) | 0) === f2) { P[i] = CORNER_SLOTS[q][m]; break; }
      }
    }
  }
  for (let p = 0; p < 12; p++) {
    const q = r.edgePos[p];
    for (let n = 0; n < 2; n++) {
      const i = EDGE_SLOTS[p][n];
      const f2 = r.face[(i / 9) | 0];
      for (let m = 0; m < 2; m++) {
        if (((EDGE_SLOTS[q][m] / 9) | 0) === f2) { P[i] = EDGE_SLOTS[q][m]; break; }
      }
    }
  }
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[P[i]] = FACES[r.face[FACES.indexOf(s[i])]];
  return out.join('');
}

// Solve as seen from another axis; map the moves back (a move of face g
// over there is a move of face invFace[g] here).
function solveOnAxis(cubeStr, axis, nodeBudget, order, maxLen = 22) {
  const r = ROT[axis];
  const c2 = Cube.parse(relabelFacelets(cubeStr, r));
  if (c2 === null) throw new Error('relabeled cube is not a cube');
  const res = solveOne(c2, nodeBudget, order, maxLen);
  if (res === null) return null;
  return res.map((m) => r.invFace[(m / 3) | 0] * 3 + (m % 3));
}

// ------------------------------------------------------- deep ordered search
// A second solver for the stubborn cubes. It differs from solveOne in two
// ways. (1) Phase 1 tries improving moves first: at each node it works out
// every successor's pruning bound and recurses into the ones that lower the
// bound before the ones that do not (two sweeps over the move list, each in
// the pass's fixed order). That steers the depth-first prefix toward the
// subgroup, so the short solutions live in the part of the tree it actually
// reaches. (2) Its budget counts only nodes it really enters: a successor
// whose bound already exceeds the remaining depth is skipped outright and
// costs nothing, so the budget buys real search instead of pruned entries.
// Per real node this costs about the same as solveOne; it just spends the
// budget where the short solutions are. Measured on the practice set: on
// i004 this finds a 15-move solution (par 14) where the plain search stops
// at 20 — but it needs ~4.5M real nodes to get there, so it is only ever
// run on cubes whose incumbent is 20 or longer, at most three times a run.
function solveOneDeep(cube, nodeBudget, order, maxLen = 22) {
  buildTables();
  const flip0 = COORD.flip.get(cube);
  const twist0 = COORD.twist.get(cube);
  const frtobr0 = COORD.FRtoBR.get(cube);
  const slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = COORD.URFtoDLF.get(cube);
  const urtoul0 = COORD.URtoUL.get(cube);
  const ubtodf0 = COORD.UBtoDF.get(cube);

  const next1 = successorLists(Array.from({ length: 18 }, (_, m) => m), order);
  const next2 = successorLists(MOVES2, order);
  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxLen + 1;
  let spent = 0;
  let stop = false;

  const bound1 = (flip, twist, slice) =>
    Math.max(T.sliceFlip[N_SLICE * flip + slice], T.sliceTwist[N_SLICE * twist + slice]);
  const bound2 = (urtodf, urftodlf, frtobr, parity) =>
    Math.max(
      T.sliceURtoDFParity[(N_SLICE2 * urtodf + frtobr) * 2 + parity],
      T.sliceURFtoDLFParity[(N_SLICE2 * urftodlf + frtobr) * 2 + parity],
    );

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodeBudget) { stop = true; return false; }
    if (togo === 0) return bound2(urtodf, urftodlf, frtobr, parity) === 0;
    if (bound2(urtodf, urftodlf, frtobr, parity) > togo) return false;
    const next = next2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1,
        T.URtoDF[urtodf * 18 + m], T.URFtoDLF[urftodlf * 18 + m],
        T.FRtoBR[frtobr * 18 + m], PARITY_MOVE[parity][m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function tryPhase2(d1) {
    let urftodlf = urftodlf0, frtobr = frtobr0, parity = parity0;
    let urtoul = urtoul0, ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = T.URFtoDLF[urftodlf * 18 + m];
      frtobr = T.FRtoBR[frtobr * 18 + m];
      parity = PARITY_MOVE[parity][m];
      urtoul = T.URtoUL[urtoul * 18 + m];
      ubtodf = T.UBtoDF[ubtodf * 18 + m];
    }
    const urtodf = T.merge[urtoul * 336 + ubtodf];
    if (urtodf < 0) return;
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = bound2(urtodf, urftodlf, frtobr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last, dist) {
    if (++spent > nodeBudget) { stop = true; return; }
    if (togo === 0) {
      if (dist === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) tryPhase2(depth);
      return;
    }
    if (dist > togo) return;
    const next = next1[last];
    // Improving successors first, then the rest; pruned successors are
    // skipped without entering (they cost no budget here).
    for (let sweep = 0; sweep < 2; sweep++) {
      for (let k = 0; k < next.length; k++) {
        const m = next[k];
        const fl = T.flip[flip * 18 + m], tw = T.twist[twist * 18 + m];
        const sl = (T.FRtoBR[slice * 24 * 18 + m] / 24) | 0;
        const d = bound1(fl, tw, sl);
        if (d > togo - 1) continue;
        if ((sweep === 0) !== (d < dist)) continue;
        path[depth] = m;
        phase1(depth + 1, togo - 1, fl, tw, sl, (m / 3) | 0, d);
        if (stop) return;
      }
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6, bound1(flip0, twist0, slice0));
  return best;
}

function solveOnAxisDeep(cubeStr, axis, nodeBudget, order, maxLen = 22) {
  const r = ROT[axis];
  const c2 = Cube.parse(relabelFacelets(cubeStr, r));
  if (c2 === null) throw new Error('relabeled cube is not a cube');
  const res = solveOneDeep(c2, nodeBudget, order, maxLen);
  if (res === null) return null;
  return res.map((m) => r.invFace[(m / 3) | 0] * 3 + (m % 3));
}

// -------------------------------------------------------------------- driver
// Nine passes per cube: three axes at 15M nodes with the natural move order,
// then three axes at 5M with the reversed order, then three axes at 5M with
// a third order. The v2 change: passes after the first are capped at (best
// length so far - 1), so every node they spend hunts for a strictly shorter
// solution instead of re-climbing from 22 — and the extra passes can only
// improve on the first six, never worsen them.
// Budgets are node counts only — no clock, no randomness, no environment —
// so two runs are byte-identical. Locally ~46 s for a 10-cube set including
// ~2 s of table building and up to three deep passes, inside the 60 s wall.
const PASSES = [
  [0, ORDER_A, 15000000], [1, ORDER_A, 15000000], [2, ORDER_A, 15000000],
  [0, ORDER_B, 5000000], [1, ORDER_B, 5000000], [2, ORDER_B, 5000000],
  [0, ORDER_C, 5000000], [1, ORDER_C, 5000000], [2, ORDER_C, 5000000],
];

const IN = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

buildTables();
let deepUsed = 0; // at most three deep passes per run: a hard wall bound
for (const id of readdirSync(IN).sort()) {
  const cubeStr = readFileSync(join(IN, id, 'cube.txt'), 'utf8').trim();
  const cube = Cube.parse(cubeStr);
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  let best = null;
  for (const [axis, order, budget] of PASSES) {
    const cap = best === null ? 22 : best.length - 1;
    const res = solveOnAxis(cubeStr, axis, budget, order, cap);
    if (res !== null && (best === null || res.length < best.length)) best = res;
  }
  // Stubborn cubes (incumbent 20+) get one ordered deep pass on axis 1
  // with the reversed order — the combination that cracked i004's 15.
  // Capped at best-1, so it can only shorten, never lengthen, the answer.
  if (best !== null && best.length >= 20 && deepUsed < 3) {
    deepUsed++;
    const deep = solveOnAxisDeep(cubeStr, 1, 4500000, ORDER_B, best.length - 1);
    if (deep !== null && deep.length < best.length) best = deep;
  }
  if (best === null) {
    // Emergency fallback (never reached in practice): one long first-solution
    // search on the main axis.
    best = solveOnAxis(cubeStr, 0, 60000000, ORDER_A, 22);
  }
  if (best === null) throw new Error(`${id}: no solution found`);
  // Safety net: verify the solution really solves the cube before writing it.
  const check = Cube.parse(cubeStr);
  for (const m of best) check.doMove(m);
  if (!check.solved()) throw new Error(`${id}: solution does not solve the cube`);
  mkdirSync(join(OUT, id), { recursive: true });
  writeFileSync(join(OUT, id, 'solution.txt'), best.map(moveText).join(' ') + '\n');
}
