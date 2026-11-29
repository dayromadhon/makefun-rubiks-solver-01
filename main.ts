// main.ts — a two-phase (Kociemba) solver for the 3x3x3 cube, written from scratch.
//
// The algorithm is Herbert Kociemba's two-phase algorithm (see kociemba.org): phase 1 brings
// the cube into the subgroup G1 (all edges and corners oriented, E-slice edges in the slice)
// with the 18 face turns; phase 2 finishes inside G1 with the 10 subgroup moves. The code
// below is an original implementation: a cubie model, coordinates (corner twist, edge flip,
// E-slice positions, corner and edge permutations), move tables and pruning tables built at
// run time by breadth-first search, and an iterative-deepening (IDA*) search in both phases.
// The cube's face turns and facelet order are Kociemba's notation, as the competition kit's
// cube.mjs header defines them (the checker replays moves with that file).
//
// Determinism: the search is bounded by fixed node counts, never by the wall clock. It reads
// no clock, no randomness and no environment beyond the input/output directories, so two runs
// on the same set write identical bytes.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- the cube
const FACES = 'URFDLB';

// The six face turns as cubie permutations and orientation changes, in the order U R F D L B.
// cp[i] is the corner that moves into position i, co[i] the twist it gains there; likewise ep/eo.
const BASIC_CP: number[][] = [
  [3, 0, 1, 2, 4, 5, 6, 7],
  [4, 1, 2, 0, 7, 5, 6, 3],
  [1, 5, 2, 3, 0, 4, 6, 7],
  [0, 1, 2, 3, 5, 6, 7, 4],
  [0, 2, 6, 3, 4, 1, 5, 7],
  [0, 1, 3, 7, 4, 5, 2, 6],
];
const BASIC_CO: number[][] = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const BASIC_EP: number[][] = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11],
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0],
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11],
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11],
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11],
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7],
];
const BASIC_EO: number[][] = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

// Facelet indices (face * 9 + position - 1) of each corner and edge, in Kociemba's order:
// corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB, DR, DF, DL, DB,
// FR, FL, BL, BR.
const CORNER_FACELET: number[][] = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET: number[][] = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

const MOVE_NAMES = ['U', 'U2', "U'", 'R', 'R2', "R'", 'F', 'F2', "F'", 'D', 'D2', "D'", 'L', 'L2', "L'", 'B', 'B2', "B'"];
// The ten subgroup moves of phase 2, as indices into the 18 moves, in search order.
const PHASE2_MOVES = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];

const MAX_PHASE1 = 12; // every cube reaches G1 within 12 moves
const MAX_PHASE2 = 18; // the diameter of G1 in the subgroup moves
const MAX_TOTAL = 22; // never look for a solution longer than this
// Fixed, deterministic node budget per cube (counted search nodes, never the clock).
// The three phase-2 axes share it: the U/D axis gets half, the R/L and F/B axes a
// quarter each. Measured on the practice set: this split beats a single axis at the
// same total budget, and doubling it buys almost nothing.
const AXIS1_BUDGET = 5000000;
const AXIS2_BUDGET = 2500000;
const AXIS3_BUDGET = 2500000;
// Generous budget for the last-resort first-solution search (only used when the main
// search finds nothing at all, which the node budget makes all but impossible).
const FALLBACK_BUDGET = 20000000;

interface Cubie { cp: number[]; co: number[]; ep: number[]; eo: number[]; }
interface Move { cp: number[]; co: number[]; ep: number[]; eo: number[]; }

// ---------------------------------------------------------------- moves
function composeMove(a: Move, b: Move): Move {
  // The move "apply a, then b".
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = a.cp[b.cp[i]]; co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = a.ep[b.ep[i]]; eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2; }
  return { cp, co, ep, eo };
}

const IDENTITY: Move = {
  cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
  ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
};

// The 18 moves: face * 3 + power, power 0 a quarter turn, 1 a half, 2 a counter-quarter.
const MOVE18: Move[] = [];
for (let f = 0; f < 6; f++) {
  const base: Move = { cp: BASIC_CP[f], co: BASIC_CO[f], ep: BASIC_EP[f], eo: BASIC_EO[f] };
  let m = IDENTITY;
  for (let p = 0; p < 3; p++) { m = composeMove(m, base); MOVE18[f * 3 + p] = m; }
}

function solvedCubie(): Cubie {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

function cloneCubie(c: Cubie): Cubie {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

function applyMoveTo(c: Cubie, m: number): void {
  const M = MOVE18[m];
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = c.cp[M.cp[i]]; co[i] = (c.co[M.cp[i]] + M.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = c.ep[M.ep[i]]; eo[i] = (c.eo[M.ep[i]] + M.eo[i]) % 2; }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
}

function isSolved(c: Cubie): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ---------------------------------------------------------------- facelets
function toFacelets(c: Cubie): string {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  }
  return out.join('');
}

function fromFacelets(s: string): Cubie | null {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCubie();
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex(
      (cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2,
    );
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set<number>();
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
  if (toFacelets(c) !== s) return null;
  return c;
}

// ---------------------------------------------------------------- coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function binom(n: number, k: number): number {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}

// Corner twist: base-3 digits of co[0..6]; co[7] follows from the orientation sum.
function twistEncode(co: number[]): number {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + co[i];
  return t;
}
function twistDecode(t: number, co: number[]): void {
  let s = 0;
  for (let i = 6; i >= 0; i--) { co[i] = t % 3; t = (t / 3) | 0; s += co[i]; }
  co[7] = (3 - (s % 3)) % 3;
}

// Edge flip: bits of eo[0..10]; eo[11] follows from the orientation sum.
function flipEncode(eo: number[]): number {
  let f = 0;
  for (let i = 0; i < 11; i++) f = (f << 1) | eo[i];
  return f;
}
function flipDecode(f: number, eo: number[]): void {
  let s = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = f & 1; f >>= 1; s += eo[i]; }
  eo[11] = s % 2;
}

// E-slice positions: the four positions holding a slice edge (FR, FL, BL, BR), as a
// combination index over 12 positions. The index is the reversed colex order, so the
// solved state — slice edges at positions 8, 9, 10, 11 — has index 0, as the pruning
// tables and the search expect.
function sliceEncode(p: number[]): number {
  return 494 - (binom(p[0], 1) + binom(p[1], 2) + binom(p[2], 3) + binom(p[3], 4));
}
function sliceDecode(s: number, p: number[]): void {
  s = 494 - s;
  for (let k = 4; k >= 1; k--) {
    let n = 11;
    while (binom(n, k) > s) n--;
    p[k - 1] = n;
    s -= binom(n, k);
  }
}

// A permutation of n elements as a Lehmer (factorial number system) index.
function permEncode(a: number[], n: number): number {
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++;
    idx += c * FACT[n - 1 - i];
  }
  return idx;
}
function permDecode(idx: number, n: number, a: number[]): void {
  const rem = [0, 1, 2, 3, 4, 5, 6, 7];
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const d = (idx / f) | 0;
    idx -= d * f;
    a[i] = rem[d];
    rem.splice(d, 1);
  }
}

function sliceFromEp(ep: number[]): number {
  const p: number[] = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) p.push(i);
  return sliceEncode(p);
}

// ---------------------------------------------------------------- move tables
const TWIST_N = 2187;
const FLIP_N = 2048;
const SLICE_N = 495;
const PERM8_N = 40320;

const twistMove = new Int32Array(TWIST_N * 18);
const flipMove = new Int32Array(FLIP_N * 18);
const sliceMove = new Int32Array(SLICE_N * 18);
const cornerMove = new Int32Array(PERM8_N * 10);
const edgeMove = new Int32Array(PERM8_N * 10);
const slicePermMove = new Int32Array(24 * 10);

function buildMoveTables(): void {
  const co = new Array(8);
  const nco = new Array(8);
  for (let t = 0; t < TWIST_N; t++) {
    twistDecode(t, co);
    for (let m = 0; m < 18; m++) {
      const M = MOVE18[m];
      for (let i = 0; i < 8; i++) nco[i] = (co[M.cp[i]] + M.co[i]) % 3;
      twistMove[t * 18 + m] = twistEncode(nco);
    }
  }
  const eo = new Array(12);
  const neo = new Array(12);
  for (let f = 0; f < FLIP_N; f++) {
    flipDecode(f, eo);
    for (let m = 0; m < 18; m++) {
      const M = MOVE18[m];
      for (let i = 0; i < 12; i++) neo[i] = (eo[M.ep[i]] + M.eo[i]) % 2;
      flipMove[f * 18 + m] = flipEncode(neo);
    }
  }
  const p = new Array(4);
  const inSlice = new Array(12);
  for (let s = 0; s < SLICE_N; s++) {
    sliceDecode(s, p);
    for (let i = 0; i < 12; i++) inSlice[i] = false;
    for (let k = 0; k < 4; k++) inSlice[p[k]] = true;
    for (let m = 0; m < 18; m++) {
      const M = MOVE18[m];
      const np: number[] = [];
      for (let to = 0; to < 12; to++) if (inSlice[M.ep[to]]) np.push(to);
      sliceMove[s * 18 + m] = sliceEncode(np);
    }
  }
  const cp = new Array(8);
  const ncp = new Array(8);
  for (let c = 0; c < PERM8_N; c++) {
    permDecode(c, 8, cp);
    for (let i = 0; i < 10; i++) {
      const M = MOVE18[PHASE2_MOVES[i]];
      for (let to = 0; to < 8; to++) ncp[to] = cp[M.cp[to]];
      cornerMove[c * 10 + i] = permEncode(ncp, 8);
    }
  }
  const sub = new Array(8);
  const nsub = new Array(8);
  for (let e = 0; e < PERM8_N; e++) {
    permDecode(e, 8, sub);
    for (let i = 0; i < 10; i++) {
      const M = MOVE18[PHASE2_MOVES[i]];
      for (let to = 0; to < 8; to++) nsub[to] = sub[M.ep[to]];
      edgeMove[e * 10 + i] = permEncode(nsub, 8);
    }
  }
  const ssub = new Array(4);
  const nssub = new Array(4);
  for (let s = 0; s < 24; s++) {
    permDecode(s, 4, ssub);
    for (let i = 0; i < 10; i++) {
      const M = MOVE18[PHASE2_MOVES[i]];
      for (let j = 0; j < 4; j++) nssub[j] = ssub[M.ep[8 + j] - 8];
      slicePermMove[s * 10 + i] = permEncode(nssub, 4);
    }
  }
}

// ---------------------------------------------------------------- pruning tables
// A pruning table holds, for each pair of coordinates, the shortest distance to the
// solved pair, found by breadth-first search from the solved state over the moves.
function buildPruningTable(
  sizeA: number, sizeB: number, numMoves: number,
  moveA: Int32Array, moveB: Int32Array,
): Int8Array {
  const n = sizeA * sizeB;
  const table = new Int8Array(n).fill(-1);
  const queue = new Int32Array(n);
  let head = 0;
  let tail = 0;
  table[0] = 0;
  queue[tail++] = 0;
  let depth = 0;
  while (head < tail) {
    const end = tail;
    depth++;
    while (head < end) {
      const idx = queue[head++];
      const a = (idx / sizeB) | 0;
      const b = idx - a * sizeB;
      const baseA = a * numMoves;
      const baseB = b * numMoves;
      for (let m = 0; m < numMoves; m++) {
        const nidx = moveA[baseA + m] * sizeB + moveB[baseB + m];
        if (table[nidx] < 0) { table[nidx] = depth; queue[tail++] = nidx; }
      }
    }
  }
  return table;
}

let sliceTwistPrun: Int8Array;
let sliceFlipPrun: Int8Array;
let sliceCornerPrun: Int8Array;
let sliceEdgePrun: Int8Array;

function buildTables(): void {
  buildMoveTables();
  sliceTwistPrun = buildPruningTable(SLICE_N, TWIST_N, 18, sliceMove, twistMove);
  sliceFlipPrun = buildPruningTable(SLICE_N, FLIP_N, 18, sliceMove, flipMove);
  sliceCornerPrun = buildPruningTable(24, PERM8_N, 10, slicePermMove, cornerMove);
  sliceEdgePrun = buildPruningTable(24, PERM8_N, 10, slicePermMove, edgeMove);
}

// ---------------------------------------------------------------- three axes
// The two-phase search is run under three choices of subgroup axis (U/D, R/L, F/B),
// keeping the shortest solution over the three. A different axis is a whole-cube
// rotation: the facelets move (a permutation of the 54 positions, derived from the
// 3D geometry of the kit's net) and the colours are relabelled so the centres sit in
// standard order again. A move on a face of the rotated cube is the same-power move
// on the face it came from, so solutions map back by relabelling the faces.
type Vec3 = [number, number, number];

function faceletGeom(i: number): { pos: Vec3; nrm: Vec3 } {
  const face = (i / 9) | 0;
  const p = i % 9;
  const r = (p / 3) | 0;
  const c = p % 3;
  if (face === 0) return { pos: [c - 1, 1, r - 1], nrm: [0, 1, 0] }; // U
  if (face === 1) return { pos: [1, 1 - r, 1 - c], nrm: [1, 0, 0] }; // R
  if (face === 2) return { pos: [c - 1, 1 - r, 1], nrm: [0, 0, 1] }; // F
  if (face === 3) return { pos: [c - 1, -1, 1 - r], nrm: [0, -1, 0] }; // D
  if (face === 4) return { pos: [-1, 1 - r, c - 1], nrm: [-1, 0, 0] }; // L
  return { pos: [1 - c, 1 - r, -1], nrm: [0, 0, -1] }; // B
}

function rotationPerm(rot: (v: Vec3) => Vec3): number[] {
  const key = (v: Vec3): string => v[0] + ',' + v[1] + ',' + v[2];
  const byGeom = new Map<string, number>();
  for (let j = 0; j < 54; j++) {
    const g = faceletGeom(j);
    byGeom.set(key(g.pos) + '|' + key(g.nrm), j);
  }
  // perm[i] is the old index whose sticker the rotation moves to position i.
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const g = faceletGeom(i);
    let found = -1;
    for (let j = 0; j < 54; j++) {
      const h = faceletGeom(j);
      if (key(rot(h.pos)) === key(g.pos) && key(rot(h.nrm)) === key(g.nrm)) { found = j; break; }
    }
    if (found < 0) throw new Error('rotation has no source for facelet ' + i);
    perm[i] = found;
  }
  return perm;
}

// R -> U, U -> L, L -> D, D -> R (about the F-B axis); F -> U, U -> B, B -> D, D -> F (about R-L).
const PERM_A = rotationPerm((v: Vec3): Vec3 => [-v[1], v[0], v[2]]);
const PERM_B = rotationPerm((v: Vec3): Vec3 => [v[0], v[2], -v[1]]);
// Colour relabelling (old colour -> new colour) that puts the rotated centres back in
// standard order: A: U->L, R->U, F->F, D->R, L->D, B->B; B: U->B, R->R, F->U, D->F, L->L, B->D.
const SIGMA_A = [4, 0, 2, 1, 3, 5];
const SIGMA_B = [5, 1, 0, 2, 4, 3];
// Face relabelling for mapping a solution back (rotated face -> original face):
// A: U->R, R->D, F->F, D->L, L->U, B->B; B: U->F, R->R, F->D, D->B, L->L, B->U.
const FACE_MAP_A = [1, 3, 2, 4, 0, 5];
const FACE_MAP_B = [2, 1, 3, 5, 4, 0];

function axisFacelets(s: string, perm: number[], sigma: number[]): string {
  let out = '';
  for (let i = 0; i < 54; i++) out += FACES[sigma[FACES.indexOf(s[perm[i]])]];
  return out;
}

function remapMoves(moves: number[], faceMap: number[]): number[] {
  return moves.map((m) => faceMap[(m / 3) | 0] * 3 + (m % 3));
}

// ---------------------------------------------------------------- search
// Search state, one cube at a time. Everything here is deterministic: the only stop
// condition is the fixed node budget.
let nodeBudget = 0;
let nodes = 0;
let bestLen = MAX_TOTAL + 1;
let bestMoves: number[] = [];
let stopAtFirst = false;
let curCube: Cubie = solvedCubie();
let d2Limit = 0;
const seq1 = new Int32Array(MAX_PHASE1);
const seq2 = new Int32Array(MAX_PHASE2);
const ABORT = { kind: 'abort' };
const FOUND = { kind: 'found' };

function phase1Heuristic(twist: number, flip: number, slice: number): number {
  const a = sliceTwistPrun[slice * TWIST_N + twist];
  const b = sliceFlipPrun[slice * FLIP_N + flip];
  return a > b ? a : b;
}

function phase2Heuristic(cp: number, ep: number, sp: number): number {
  const a = sliceCornerPrun[sp * PERM8_N + cp];
  const b = sliceEdgePrun[sp * PERM8_N + ep];
  return a > b ? a : b;
}

// Phase 2: iterative deepening over the subgroup moves, from the phase-1 solution at
// depth d1 (whose moves sit in seq1). Records the best full solution found.
function phase2(d1: number, prevFace: number): void {
  const g1 = cloneCubie(curCube);
  for (let i = 0; i < d1; i++) applyMoveTo(g1, seq1[i]);
  const cp = permEncode(g1.cp, 8);
  const ud = new Array(8);
  for (let i = 0; i < 8; i++) ud[i] = g1.ep[i];
  const ep = permEncode(ud, 8);
  const ss = new Array(4);
  for (let j = 0; j < 4; j++) ss[j] = g1.ep[8 + j] - 8;
  const sp = permEncode(ss, 4);
  const lb2 = phase2Heuristic(cp, ep, sp);
  const limit = Math.min(bestLen - 1 - d1, MAX_PHASE2);
  if (lb2 > limit) return;
  for (let d2 = lb2; d2 <= limit; d2++) {
    d2Limit = d2;
    if (dfs2(d2, cp, ep, sp, prevFace)) {
      // Verify by replaying the whole solution on the scrambled cube.
      const check = cloneCubie(curCube);
      for (let i = 0; i < d1; i++) applyMoveTo(check, seq1[i]);
      for (let i = 0; i < d2; i++) applyMoveTo(check, seq2[i]);
      if (!isSolved(check)) return;
      bestLen = d1 + d2;
      bestMoves = [];
      for (let i = 0; i < d1; i++) bestMoves.push(seq1[i]);
      for (let i = 0; i < d2; i++) bestMoves.push(seq2[i]);
      if (stopAtFirst) throw FOUND;
      return;
    }
    if (nodes > nodeBudget) throw ABORT;
  }
}

function dfs2(depthLeft: number, cp: number, ep: number, sp: number, prevFace: number): boolean {
  if (++nodes > nodeBudget) throw ABORT;
  if (phase2Heuristic(cp, ep, sp) > depthLeft) return false;
  if (depthLeft === 0) return cp === 0 && ep === 0 && sp === 0;
  const d = d2Limit - depthLeft;
  for (let i = 0; i < 10; i++) {
    const m = PHASE2_MOVES[i];
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if (prevFace >= 3 && face === prevFace - 3) continue;
    seq2[d] = m;
    if (dfs2(
      depthLeft - 1,
      cornerMove[cp * 10 + i], edgeMove[ep * 10 + i], slicePermMove[sp * 10 + i],
      face,
    )) return true;
  }
  return false;
}

let d1Limit = 0;
// Phase 1: iterative deepening over the phase-1 depth. At each depth limit the search
// finds the phase-1 solutions of exactly that length, so short phase-1 prefixes — the
// ones that can still finish short — are all tried before deeper ones. Move order is
// fixed; two moves on the same face never follow each other, and opposite faces only run
// in U-D, R-L, F-B order, so no move sequence is tried twice.
function dfs1(depthLeft: number, twist: number, flip: number, slice: number, prevFace: number): void {
  if (++nodes > nodeBudget) throw ABORT;
  const d = d1Limit - depthLeft;
  const h1 = phase1Heuristic(twist, flip, slice);
  if (h1 > depthLeft) return;
  if (d + h1 >= bestLen) return;
  if (depthLeft === 0) {
    if (twist === 0 && flip === 0 && slice === 0) {
      phase2(d, prevFace);
      if (stopAtFirst && bestMoves.length > 0) throw FOUND;
    }
    return;
  }
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if (prevFace >= 3 && face === prevFace - 3) continue;
    seq1[d] = m;
    dfs1(depthLeft - 1, twistMove[twist * 18 + m], flipMove[flip * 18 + m], sliceMove[slice * 18 + m], face);
  }
}

function solveCube(facelets: string, budget: number): number[] {
  const cube = fromFacelets(facelets);
  if (cube === null) return [];
  curCube = cube;
  const twist = twistEncode(cube.co);
  const flip = flipEncode(cube.eo);
  const slice = sliceFromEp(cube.ep);
  nodes = 0;
  nodeBudget = budget;
  bestLen = MAX_TOTAL + 1;
  bestMoves = [];
  stopAtFirst = false;
  try {
    const lb1 = phase1Heuristic(twist, flip, slice);
    for (let d = lb1; d <= MAX_PHASE1; d++) {
      d1Limit = d;
      dfs1(d, twist, flip, slice, -1);
    }
  } catch (e) {
    if (e !== ABORT) throw e;
  }
  if (bestMoves.length === 0) {
    // Last resort: the first solution of any length, with a generous budget.
    nodes = 0;
    nodeBudget = FALLBACK_BUDGET;
    bestLen = MAX_TOTAL + 1;
    bestMoves = [];
    stopAtFirst = true;
    try {
      const lb1 = phase1Heuristic(twist, flip, slice);
      for (let d = lb1; d <= MAX_PHASE1; d++) {
        d1Limit = d;
        dfs1(d, twist, flip, slice, -1);
      }
    } catch (e) {
      if (e !== ABORT && e !== FOUND) throw e;
    }
    stopAtFirst = false;
  }
  return bestMoves;
}

// Solve under the three subgroup axes and keep the shortest solution that replays to
// a solved cube. Each axis is a deterministic, fixed-budget search, so the result is
// still identical across runs.
function solveThreeAxes(facelets: string): number[] {
  const cube = fromFacelets(facelets);
  if (cube === null) return [];
  let best: number[] = [];
  const tryAxis = (s: string, budget: number, faceMap: number[] | null): void => {
    const moves = solveCube(s, budget);
    if (moves.length === 0) return;
    const remapped = faceMap ? remapMoves(moves, faceMap) : moves;
    const cleaned = cleanup(remapped, facelets);
    const check = cloneCubie(cube);
    for (const m of cleaned) applyMoveTo(check, m);
    if (isSolved(check) && (best.length === 0 || cleaned.length < best.length)) best = cleaned;
  };
  tryAxis(facelets, AXIS1_BUDGET, null);
  tryAxis(axisFacelets(facelets, PERM_A, SIGMA_A), AXIS2_BUDGET, FACE_MAP_A);
  tryAxis(axisFacelets(facelets, PERM_B, SIGMA_B), AXIS3_BUDGET, FACE_MAP_B);
  return best;
}

// Merge adjacent moves on one face (U U -> U2, U U' -> nothing) and re-verify.
function cleanup(moves: number[], facelets: string): number[] {
  const out: number[] = [];
  for (const m of moves) {
    const last = out.length > 0 ? out[out.length - 1] : -1;
    if (last >= 0 && ((last / 3) | 0) === ((m / 3) | 0)) {
      const total = (((last % 3) + 1) + ((m % 3) + 1)) % 4;
      out.pop();
      if (total !== 0) out.push((((last / 3) | 0) * 3) + (total - 1));
    } else {
      out.push(m);
    }
  }
  const cube = fromFacelets(facelets);
  if (cube !== null) {
    const check = cloneCubie(cube);
    for (const m of out) applyMoveTo(check, m);
    if (isSolved(check)) return out;
    const check2 = cloneCubie(cube);
    for (const m of moves) applyMoveTo(check2, m);
    if (isSolved(check2)) return moves;
  }
  return out;
}

// ---------------------------------------------------------------- main
function main(): void {
  buildTables();
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  for (const id of readdirSync(I).sort()) {
    const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const moves = solveThreeAxes(facelets);
    const cleaned = cleanup(moves, facelets);
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(
      join(O, id, 'solution.txt'),
      cleaned.length > 0 ? cleaned.map((m) => MOVE_NAMES[m]).join(' ') + '\n' : '\n',
    );
  }
}

main();
