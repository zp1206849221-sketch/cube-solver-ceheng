// cube-solver-ceheng: an original Kociemba two-phase solver in one file.
//
// Reads MAKEFUN_INPUT_DIR/<id>/cube.txt (54-letter facelet strings, Kociemba
// order U,R,F,D,L,B) and writes MAKEFUN_OUTPUT_DIR/<id>/solution.txt for each
// instance. No shipped tables: every move table and pruning table is built at
// startup from the cubie model. Deterministic: all search limits are fixed
// node budgets, the program never reads the wall clock.
//
// Coordinates
//   phase 1: twist 0..2186, flip 0..2047, slice combination 0..494
//   phase 2: corner permutation 0..40319, UD-edge permutation 0..40319,
//            slice permutation 0..23
// Pruning tables are the slice-paired ones (slice x twist, slice x flip,
// slice x corner-perm, slice x edge-perm), built by queue BFS from the goal.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cubie model

// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB, DR,
// DF, DL, DB, FR, FL, BL, BR. A move is {cp, co, ep, eo}: the cubie that ends
// up at position `to` comes from position cp[to], with orientation change
// co[to] / eo[to]. Applying a move M to a cube C: newCp[to] = C.cp[M.cp[to]].
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

const FACES = 'URFDLB';
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// A cube state as plain arrays. cp[i] = corner cubie at position i, co[i] its
// twist; ep[i] = edge cubie at position i, eo[i] its flip.
function solvedCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}

function applyFace(c, f) {
  const M = BASIC[f];
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let to = 0; to < 8; to++) { cp[to] = c.cp[M.cp[to]]; co[to] = (c.co[M.cp[to]] + M.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { ep[to] = c.ep[M.ep[to]]; eo[to] = (c.eo[M.ep[to]] + M.eo[to]) % 2; }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  return c;
}

// Apply move number m (face*3 + power: 0 quarter, 1 half, 2 counter-quarter).
function applyMove(c, m) {
  const f = (m / 3) | 0;
  const n = (m % 3) + 1;
  for (let k = 0; k < n; k++) applyFace(c, f);
  return c;
}

// Facelet tables (Kociemba order, faces U,R,F,D,L,B, 9 facelets each): the
// facelet indices of each corner / edge position, in cubie order.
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

// The cube a facelet string names, or null when it names no cube.
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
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
  return c;
}

function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ---------------------------------------------------------------- coordinates

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK[n] = [];
  for (let k = 0; k <= 12; k++) {
    if (k < 0 || k > n) CNK[n][k] = 0;
    else if (k === 0 || k === n) CNK[n][k] = 1;
    else CNK[n][k] = CNK[n - 1][k - 1] + CNK[n - 1][k];
  }
}

const twistOf = (c) => {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + c.co[i];
  return v;
};
const flipOf = (c) => {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i];
  return v;
};
// Slice combination: the sorted positions of the 4 slice edges (cubies 8..11).
// Ranked so the solved combination (positions 8,9,10,11) is 0.
const sliceOf = (c) => {
  let idx = 0;
  let k = 0;
  for (let i = 0; i < 12; i++) {
    if (c.ep[i] >= 8) { idx += CNK[i][k + 1]; k++; }
  }
  return 494 - idx;
};
const slicePositions = (idx) => {
  idx = 494 - idx;
  const pos = [];
  let k = 3;
  for (let i = 11; i >= 0 && k >= 0; i--) {
    if (idx >= CNK[i][k + 1]) { idx -= CNK[i][k + 1]; pos.push(i); k--; }
  }
  return pos.reverse();
};
// Lehmer code of a permutation (array of 0..n-1).
const permIndex = (p) => {
  let idx = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    idx += smaller * FACT[n - 1 - i];
  }
  return idx;
};
const permFromIndex = (idx, n) => {
  const p = [];
  const pool = [];
  for (let i = 0; i < n; i++) pool.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (idx / f) | 0;
    idx -= q * f;
    p.push(pool.splice(q, 1)[0]);
  }
  return p;
};

const cornPermOf = (c) => permIndex(c.cp);
const edgePermOf = (c) => permIndex(c.ep.slice(0, 8));
// Slice permutation: the order of the 4 slice cubies (8..11) at the 4 slice
// positions, as a Lehmer code of (cubie - 8).
const slicePermOf = (c) => {
  const seq = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) seq.push(c.ep[i] - 8);
  return permIndex(seq);
};

// ---------------------------------------------------------------- move tables

const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_CORN = 40320, N_EDGE = 40320, N_SPERM = 24;
// Phase 2 moves (the subgroup <U, D, R2, F2, L2, B2>): U, U2, U', R2, F2,
// D, D2, D', L2, B2 as move numbers.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const G2_INDEX = new Int8Array(18).fill(-1);
for (let i = 0; i < 10; i++) G2_INDEX[MOVES2[i]] = i;

// Moves allowed after a move of face `last` (6 = none): never the same face
// twice running, and opposite faces only in the order U D, R L, F B.
const NEXT1 = [];
const NEXT2 = [];
for (let last = 0; last <= 6; last++) {
  const a1 = [];
  const a2 = [];
  for (let face = 0; face < 6; face++) {
    if (last !== 6 && (face === last || face === last - 3)) continue;
    for (let p = 0; p < 3; p++) a1.push(face * 3 + p);
    const m2 = face * 3 + (face === 0 || face === 3 ? 0 : 1);
    if (face === 0 || face === 3) for (let p = 0; p < 3; p++) a2.push(face * 3 + p);
    else a2.push(m2);
  }
  NEXT1.push(Int8Array.from(a1));
  NEXT2.push(Int8Array.from(a2));
}
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

const T = {};
function buildMoveTables() {
  // twist / flip: set the orientation coordinate, apply the move, read back.
  T.twist = new Int32Array(N_TWIST * 18);
  T.flip = new Int32Array(N_FLIP * 18);
  T.slice = new Int32Array(N_SLICE * 18);
  const c = solvedCube();
  for (let i = 0; i < N_TWIST; i++) {
    let v = i;
    let sum = 0;
    for (let k = 6; k >= 0; k--) { c.co[k] = v % 3; sum += c.co[k]; v = (v / 3) | 0; }
    c.co[7] = (3 - (sum % 3)) % 3;
    for (let f = 0; f < 6; f++) {
      for (let p = 0; p < 3; p++) { applyFace(c, f); T.twist[i * 18 + f * 3 + p] = twistOf(c); }
      applyFace(c, f);
    }
    c.co.fill(0);
  }
  for (let i = 0; i < N_FLIP; i++) {
    let v = i;
    let sum = 0;
    for (let k = 10; k >= 0; k--) { c.eo[k] = v % 2; sum += c.eo[k]; v = (v / 2) | 0; }
    c.eo[11] = (2 - (sum % 2)) % 2;
    for (let f = 0; f < 6; f++) {
      for (let p = 0; p < 3; p++) { applyFace(c, f); T.flip[i * 18 + f * 3 + p] = flipOf(c); }
      applyFace(c, f);
    }
    c.eo.fill(0);
  }
  for (let i = 0; i < N_SLICE; i++) {
    const pos = slicePositions(i);
    const posSet = new Set(pos);
    let u = 0;
    let s = 0;
    for (let k = 0; k < 12; k++) {
      if (posSet.has(k)) c.ep[k] = 8 + (s++);
      else c.ep[k] = u++;
    }
    for (let f = 0; f < 6; f++) {
      for (let p = 0; p < 3; p++) { applyFace(c, f); T.slice[i * 18 + f * 3 + p] = sliceOf(c); }
      applyFace(c, f);
    }
  }
  // Phase-2 tables over the 10 subgroup moves only. They are built from G1
  // representative states (where the UD-edge and slice permutations are
  // defined), so each entry is the coordinate after that subgroup move.
  // (The full 40320 UD-edge perm is only defined inside G1, so there are no
  // 18-move versions of these tables; a phase-1 path is replayed through the
  // cubie model instead, see startPhase2.)
  T.corn = new Int32Array(N_CORN * 10);
  T.edge = new Int32Array(N_EDGE * 10);
  T.sperm = new Int32Array(N_SPERM * 10);
  for (let i = 0; i < N_CORN; i++) {
    for (let j = 0; j < 10; j++) {
      c.cp = permFromIndex(i, 8);
      c.co.fill(0);
      applyMove(c, MOVES2[j]);
      T.corn[i * 10 + j] = cornPermOf(c);
    }
    c.cp = [0, 1, 2, 3, 4, 5, 6, 7];
  }
  for (let i = 0; i < N_EDGE; i++) {
    const p = permFromIndex(i, 8);
    for (let j = 0; j < 10; j++) {
      for (let k = 0; k < 8; k++) c.ep[k] = p[k];
      for (let k = 8; k < 12; k++) c.ep[k] = k;
      c.eo.fill(0);
      applyMove(c, MOVES2[j]);
      T.edge[i * 10 + j] = edgePermOf(c);
    }
    for (let k = 0; k < 12; k++) c.ep[k] = k;
  }
  for (let i = 0; i < N_SPERM; i++) {
    const p = permFromIndex(i, 4);
    for (let j = 0; j < 10; j++) {
      for (let k = 0; k < 4; k++) c.ep[8 + k] = 8 + p[k];
      for (let k = 0; k < 8; k++) c.ep[k] = k;
      applyMove(c, MOVES2[j]);
      T.sperm[i * 10 + j] = slicePermOf(c);
    }
    for (let k = 0; k < 12; k++) c.ep[k] = k;
  }
}

// Queue BFS pruning table: index = a * strideB + b, neighbours via the two
// move tables (18 moves or the 10 subgroup moves).
function pruningTable(sizeA, sizeB, moveA, moveB, moves) {
  const size = sizeA * sizeB;
  const table = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  table[0] = 0;
  queue[0] = 0;
  let head = 0;
  let tail = 1;
  let done = 1;
  while (head < tail) {
    const cur = queue[head++];
    const depth = table[cur];
    const a = (cur / sizeB) | 0;
    const b = cur % sizeB;
    for (let k = 0; k < moves.length; k++) {
      const m = moves[k];
      const na = moveA[a * moves.length + (moves.length === 18 ? m : k)];
      const nb = moveB[b * moves.length + (moves.length === 18 ? m : k)];
      const nxt = na * sizeB + nb;
      if (table[nxt] === 255) {
        table[nxt] = depth + 1;
        queue[tail++] = nxt;
        if (++done === size) return table;
      }
    }
  }
  return table;
}

function buildPruningTables() {
  const all18 = [];
  for (let m = 0; m < 18; m++) all18.push(m);
  // slice x twist (index slice*2187 + twist), slice x flip (slice*2048 + flip)
  T.sliceTwist = pruningTable(N_SLICE, N_TWIST, T.slice, T.twist, all18);
  T.sliceFlip = pruningTable(N_SLICE, N_FLIP, T.slice, T.flip, all18);
  // phase 2: slice-perm x corner-perm, slice-perm x UD-edge-perm (10 moves)
  const g10 = [];
  for (let j = 0; j < 10; j++) g10.push(j);
  T.sliceCorn = pruningTable(N_SPERM, N_CORN, T.sperm, T.corn, g10);
  T.sliceEdge = pruningTable(N_SPERM, N_EDGE, T.sperm, T.edge, g10);
}

// ---------------------------------------------------------------- the search

// Search state, reset per cube.
const S = {
  path: new Int8Array(64),
  best: null,
  bestLen: 23,
  spent: 0,
  cap: 0,
  stop: false,
  found: false,
  flip0: 0, twist0: 0, slice0: 0,
  orig: null,
  scratch: solvedCube(),
};

const dist1 = (flip, twist, slice) =>
  Math.max(T.sliceFlip[slice * N_FLIP + flip], T.sliceTwist[slice * N_TWIST + twist]);
const dist2 = (corn, edge, sp) =>
  Math.max(T.sliceCorn[sp * N_CORN + corn], T.sliceEdge[sp * N_EDGE + edge]);

function phase2(depth, togo, corn, edge, sp, last) {
  if (++S.spent > S.cap) { S.stop = true; return false; }
  if (togo === 0) return dist2(corn, edge, sp) === 0;
  if (dist2(corn, edge, sp) > togo) return false;
  const next = NEXT2[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    const j = G2_INDEX[m];
    S.path[depth] = m;
    if (phase2(depth + 1, togo - 1, T.corn[corn * 10 + j], T.edge[edge * 10 + j], T.sperm[sp * 10 + j], (m / 3) | 0)) return true;
    if (S.stop) return false;
  }
  return false;
}

function startPhase2(d1) {
  // Replay the phase-1 path through the cubie model to reach the G1 node's
  // state, then read its phase-2 coordinates (well defined here: the node
  // is in G1, so the UD edges sit in UD positions and the slice edges in
  // slice positions).
  const g = S.scratch;
  g.cp = S.orig.cp.slice(); g.co = S.orig.co.slice(); g.ep = S.orig.ep.slice(); g.eo = S.orig.eo.slice();
  for (let i = 0; i < d1; i++) applyMove(g, S.path[i]);
  const corn = cornPermOf(g);
  const edge = edgePermOf(g);
  const sp = slicePermOf(g);
  const last = d1 === 0 ? 6 : (S.path[d1 - 1] / 3) | 0;
  const d2min = dist2(corn, edge, sp);
  for (let d2 = d2min; d1 + d2 < S.bestLen; d2++) {
    if (phase2(d1, d2, corn, edge, sp, last)) {
      S.best = Array.from(S.path.subarray(0, d1 + d2));
      S.bestLen = d1 + d2;
      return;
    }
    if (S.stop) return;
  }
}

// Phase-1 DFS over paths of exactly `togo` moves. The d1-outer order
// (increasing phase-1 depth) reaches G1 nodes at small depths, where the
// phase-2 depth left is large, so solutions come fast; larger d1 values are
// explored afterwards to shorten them.
function phase1(depth, togo, flip, twist, slice, last) {
  if (++S.spent > S.cap) { S.stop = true; return; }
  if (togo === 0) {
    if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[S.path[depth - 1]])) startPhase2(depth);
    return;
  }
  if (dist1(flip, twist, slice) > togo) return;
  const next = NEXT1[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    S.path[depth] = m;
    phase1(depth + 1, togo - 1, T.flip[flip * 18 + m], T.twist[twist * 18 + m], T.slice[slice * 18 + m], (m / 3) | 0);
    if (S.stop) return;
  }
}

// Solve one cube (cubie state) within `cap` search nodes. Returns the move
// list, or null when no solution within the cap (the caller retries with a
// bigger cap). `par` is the early-exit bar: a solution of `par` moves or
// fewer already earns full points.
function solveCube(cube, cap, par) {
  S.flip0 = flipOf(cube);
  S.twist0 = twistOf(cube);
  S.slice0 = sliceOf(cube);
  S.orig = cube;
  S.best = null;
  S.bestLen = 23;
  S.spent = 0;
  S.cap = cap;
  S.stop = false;
  S.found = false;
  for (let d1 = 0; d1 < S.bestLen && !S.stop; d1++) {
    phase1(0, d1, S.flip0, S.twist0, S.slice0, 6);
    if (S.best !== null && S.bestLen <= par) break;
  }
  return S.best;
}

// ---------------------------------------------------------------- views
//
// Extra views of the same cube, each a different two-phase subgroup, so the
// search finds the shortest solution among them:
//   identity, the inverse cube, and the two whole-cube rotations (about the
//   F axis and about the R axis), each alone and combined with the inverse.
// A rotation view solves the conjugate R.C.R^-1 (verified against the kit:
// the conjugate is solved by the pi^-1-relabeled inverse scramble, so a
// solution found for it maps back through pi). pi is the face map of the
// rotation (old face -> new position). The inverse view solves the inverse
// cube; its solution maps back by reversing and inverting each move.
const ROT1 = { cp: [1, 5, 6, 2, 0, 4, 7, 3], co: [1, 2, 1, 2, 2, 1, 2, 1], ep: [2, 9, 6, 10, 0, 8, 4, 11, 1, 5, 7, 3], eo: [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1] };
const ROT2 = { cp: [4, 5, 1, 0, 7, 6, 2, 3], co: [2, 1, 2, 1, 1, 2, 1, 2], ep: [8, 5, 9, 1, 11, 7, 10, 3, 4, 6, 2, 0], eo: [0, 1, 0, 1, 0, 1, 0, 1, 0, 0, 0, 0] };
const PI1 = [1, 3, 2, 4, 0, 5]; // U->R, R->D, F->F, D->L, L->U, B->B
const PI2 = [5, 1, 0, 2, 4, 3]; // U->B, R->R, F->U, D->F, L->L, B->D

// Multiply two cubie permutations in the kit convention (A.B: the cubie at
// `to` comes from B.cp[to], with A's orientation added).
function mul(A, B) {
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let to = 0; to < 8; to++) { cp[to] = A.cp[B.cp[to]]; co[to] = (A.co[B.cp[to]] + B.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { ep[to] = A.ep[B.ep[to]]; eo[to] = (A.eo[B.ep[to]] + B.eo[to]) % 2; }
  return { cp, co, ep, eo };
}
function invertPerm(R) {
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[R.cp[i]] = i; co[R.cp[i]] = (3 - R.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[R.ep[i]] = i; eo[R.ep[i]] = R.eo[i]; }
  return { cp, co, ep, eo };
}
const R1INV = invertPerm(ROT1);
const R2INV = invertPerm(ROT2);
function conjugate(c, R, Rinv) { return mul(mul(R, c), Rinv); }
function invertCube(c) {
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}
const invertMove = (m) => { const f = (m / 3) | 0; const p = m % 3; return f * 3 + (p === 0 ? 2 : p === 2 ? 0 : 1); };
const mapMoves = (moves, faceMap) => moves.map((m) => faceMap[(m / 3) | 0] * 3 + (m % 3));
const invertSeq = (moves) => moves.slice().reverse().map(invertMove);
const cloneCube = (c) => ({ cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() });

// Solve one cube through every view, keeping the shortest solution. Each
// view gets `capPerView` search nodes; the loop stops early at `par`.
function solveCubeMulti(cube, capPerView, par) {
  const views = [
    { t: (c) => c, u: (m) => m },
    { t: (c) => invertCube(c), u: (m) => invertSeq(m) },
    { t: (c) => conjugate(c, ROT1, R1INV), u: (m) => mapMoves(m, PI1) },
    { t: (c) => conjugate(c, ROT2, R2INV), u: (m) => mapMoves(m, PI2) },
    { t: (c) => invertCube(conjugate(c, ROT1, R1INV)), u: (m) => mapMoves(invertSeq(m), PI1) },
    { t: (c) => invertCube(conjugate(c, ROT2, R2INV)), u: (m) => mapMoves(invertSeq(m), PI2) },
  ];
  let best = null;
  for (const v of views) {
    const moves = solveCube(v.t(cloneCube(cube)), capPerView, par);
    if (moves !== null) {
      const mapped = v.u(moves);
      if (best === null || mapped.length < best.length) best = mapped;
      if (best.length <= par) break;
    }
  }
  return best;
}

// ---- driver ----
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const NODE_CAP = 3000000;
const PAR_DEFAULT = 15;

buildMoveTables();
buildPruningTables();
for (const id of readdirSync(I).sort()) {
  const cube = fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  let moves = solveCubeMulti(cube, NODE_CAP, PAR_DEFAULT);
  if (moves === null) moves = solveCubeMulti(cube, NODE_CAP * 4, PAR_DEFAULT);
  if (moves === null) moves = [];
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
