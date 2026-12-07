// Rubik's Cube solver — two-phase (Kociemba-style) algorithm, implemented from scratch.
//
// Approach (my own implementation of the published two-phase algorithm):
//   Phase 1: IDA* search into the subgroup G1 = <U,D,R2,L2,F2,B2>, i.e. all edges
//   oriented, all corners oriented, and the four UD-slice edges inside the UD slice.
//   Coordinates: edge flip (2048), corner twist (2187), slice-edge positions (495),
//   with BFS pruning tables (flip,slice) and (twist,slice).
//   Phase 2: IDA* inside G1 with the 10 moves U,U',U2,D,D',D2,R2,L2,F2,B2.
//   Coordinates: corner permutation (40320), UD-edge permutation (40320),
//   slice-edge permutation (24), with BFS pruning tables (cornerPerm,slicePerm)
//   and (udEdgePerm).
//   For each cube we collect several short phase-1 paths and solve phase 2 for
//   each of them, keeping the shortest total solution. Search effort is bounded
//   by fixed node budgets (never by the wall clock), so two runs are
//   byte-identical. No file is written beside the script; only /output is written.
//
// Cube model: the competition's own published definition (kit
// generator/subject/cube.mjs header): 54-letter facelet string in Kociemba order
// U,R,F,D,L,B, cubie arrays cp/co (8 corners) and ep/eo (12 edges), the six face
// turns below. The search, coordinates, pruning tables and IDA* are all mine.

// ---------------------------------------------------------------- cube model
const FACES = 'URFDLB';
// Corner slots: URF UFL ULB UBR DFR DLF DBL DRB  (0..7)
// Edge slots:   UR UF UL UB DR DF DL DB FR FL BL BR (0..11)
// The six clockwise face turns, as cubie permutations + orientation deltas.
const BASIC_CP: number[][] = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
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
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B
];
const BASIC_EO: number[][] = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

// Facelet positions of each corner / edge (kit's published net, faces U,R,F,D,L,B).
const f = (face: string, n: number): number => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET: number[][] = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELET: number[][] = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Move m (0..17): face = m/3|0, power = m%3 (0 = quarter, 1 = half, 2 = counter).
const moveName = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const FACE_OF = (m: number): number => (m / 3) | 0;
// Opposite face of face f (U<->D, R<->L, F<->B).
const OPP = [3, 4, 5, 0, 1, 2];

interface Cubie { cp: number[]; co: number[]; ep: number[]; eo: number[]; }
const solvedCubie = (): Cubie => ({
  cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
  ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
});
const cloneCubie = (c: Cubie): Cubie => ({ cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() });

// Apply one clockwise quarter turn of `face` (in place on the arrays).
function turnOnce(cp: number[], co: number[], ep: number[], eo: number[], face: number): void {
  const bcp = BASIC_CP[face], bco = BASIC_CO[face], bep = BASIC_EP[face], beo = BASIC_EO[face];
  const ncp = new Array<number>(8), nco = new Array<number>(8);
  const nep = new Array<number>(12), neo = new Array<number>(12);
  for (let to = 0; to < 8; to++) { const from = bcp[to]; ncp[to] = cp[from]; nco[to] = (co[from] + bco[to]) % 3; }
  for (let to = 0; to < 12; to++) { const from = bep[to]; nep[to] = ep[from]; neo[to] = (eo[from] + beo[to]) % 2; }
  for (let i = 0; i < 8; i++) { cp[i] = ncp[i]; co[i] = nco[i]; }
  for (let i = 0; i < 12; i++) { ep[i] = nep[i]; eo[i] = neo[i]; }
}
function applyMove(c: Cubie, m: number): void {
  const face = FACE_OF(m);
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) turnOnce(c.cp, c.co, c.ep, c.eo, face);
}
function applyMoves(c: Cubie, moves: number[]): void { for (const m of moves) applyMove(c, m); }
function isSolved(c: Cubie): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// Parse a 54-letter facelet string into cubie form (same layout as the kit's model).
function fromFacelets(s: string): Cubie | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCubie();
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j; c.co[i] = ori;
  }
  const seenE = new Set<number>();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j; c.eo[i] = o;
  }
  return c;
}

// ---------------------------------------------------------------- combinatorics
const C: number[][] = [];
for (let n = 0; n <= 12; n++) {
  C[n] = [];
  for (let k = 0; k <= 12; k++) C[n][k] = k === 0 ? 1 : n === 0 ? 0 : (k > n ? 0 : C[n - 1][k - 1] + C[n - 1][k]);
}
// Lehmer code of a permutation (values 0..n-1).
function permCoord(p: number[]): number {
  const n = p.length;
  let c = 0;
  for (let i = 0; i < n; i++) {
    let s = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) s++;
    c = c * (n - i) + s;
  }
  return c;
}
// Inverse Lehmer code.
function permFromCoord(coord: number, n: number): number[] {
  const digits = new Array<number>(n);
  let rem = coord;
  for (let i = n - 1; i >= 0; i--) { digits[i] = rem % (n - i); rem = (rem / (n - i)) | 0; }
  const avail: number[] = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array<number>(n);
  for (let i = 0; i < n; i++) p[i] = avail.splice(digits[i], 1)[0];
  return p;
}

// Phase-1 coordinates.
function twistCoord(co: number[]): number {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
function flipCoord(eo: number[]): number {
  let f2 = 0;
  for (let i = 10; i >= 0; i--) f2 = f2 * 2 + eo[i];
  return f2;
}
// Slice coordinate: positions of the four slice edges (ep 8..11) among the 12 slots.
function sliceCoord(ep: number[]): number {
  let c = 0, k = 0;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { c += C[i][k + 1]; k++; }
  return c;
}
function slicePositions(coord: number): number[] {
  const pos = [0, 0, 0, 0];
  let rem = coord;
  for (let i = 3; i >= 0; i--) {
    let n = i;
    while (C[n + 1][i + 1] <= rem) n++;
    pos[i] = n;
    rem -= C[n][i + 1];
  }
  return pos;
}
function twistFromCoord(t: number): number[] {
  const co = new Array<number>(8).fill(0);
  let rem = t, sum = 0;
  for (let i = 0; i < 7; i++) { co[i] = rem % 3; sum += co[i]; rem = (rem / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function flipFromCoord(f2: number): number[] {
  const eo = new Array<number>(12).fill(0);
  let rem = f2, sum = 0;
  for (let i = 0; i < 11; i++) { eo[i] = rem % 2; sum += eo[i]; rem = (rem / 2) | 0; }
  eo[11] = sum % 2;
  return eo;
}

// Phase-2 coordinates (state is in G1: slice edges stay in slice slots).
// Corner permutation (40320), UD-edge permutation over the 8 non-slice slots (40320),
// slice-edge permutation over the 4 slice slots (24).
function cpCoordOf(cp: number[]): number { return permCoord(cp); }
function udCoordOf(ep: number[]): number {
  const seq: number[] = [];
  for (let i = 0; i < 12; i++) if (ep[i] < 8) seq.push(ep[i]);
  return permCoord(seq);
}
function spCoordOf(ep: number[]): number {
  const seq: number[] = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) seq.push(ep[i] - 8);
  return permCoord(seq);
}

// ---------------------------------------------------------------- move tables
const N18 = 18;
// Phase-1 coordinate move tables: [coord * 18 + m].
const flipMove = new Int32Array(2048 * N18);
const twistMove = new Int32Array(2187 * N18);
const sliceMove = new Int32Array(495 * N18);
// Phase-2: the 10 moves of G1, as indices into the 18.
const P2: number[] = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U U2 U' D D2 D' R2 L2 F2 B2
const N10 = 10;
const cpMove2 = new Int32Array(40320 * N10);
const udMove2 = new Int32Array(40320 * N10);
const spMove2 = new Int32Array(24 * N10);

function buildMoveTables(): void {
  // flip: eo only (orientation transition is independent of permutation).
  for (let f2 = 0; f2 < 2048; f2++) {
    const eo = flipFromCoord(f2);
    for (let m = 0; m < N18; m++) {
      const c = solvedCubie();
      c.eo = eo.slice();
      applyMove(c, m);
      flipMove[f2 * N18 + m] = flipCoord(c.eo);
    }
  }
  for (let t = 0; t < 2187; t++) {
    const co = twistFromCoord(t);
    for (let m = 0; m < N18; m++) {
      const c = solvedCubie();
      c.co = co.slice();
      applyMove(c, m);
      twistMove[t * N18 + m] = twistCoord(c.co);
    }
  }
  for (let s = 0; s < 495; s++) {
    const pos = slicePositions(s);
    const ep = new Array<number>(12).fill(-1);
    for (let k = 0; k < 4; k++) ep[pos[k]] = 8 + k;
    let u = 0;
    for (let i = 0; i < 12; i++) if (ep[i] < 0) ep[i] = u++;
    for (let m = 0; m < N18; m++) {
      const c = solvedCubie();
      c.ep = ep.slice();
      applyMove(c, m);
      sliceMove[s * N18 + m] = sliceCoord(c.ep);
    }
  }
  // Phase-2 tables, from G1 representatives.
  for (let cp = 0; cp < 40320; cp++) {
    const perm = permFromCoord(cp, 8);
    for (let j = 0; j < N10; j++) {
      const c = solvedCubie();
      c.cp = perm.slice();
      applyMove(c, P2[j]);
      cpMove2[cp * N10 + j] = cpCoordOf(c.cp);
    }
  }
  for (let ud = 0; ud < 40320; ud++) {
    const seq = permFromCoord(ud, 8);
    const ep = new Array<number>(12).fill(-1);
    let k = 0;
    for (let i = 0; i < 12; i++) if (i !== 8 && i !== 9 && i !== 10 && i !== 11) ep[i] = seq[k++];
    // slice slots hold slice edges in identity order (slots 8..11 hold 8..11).
    ep[8] = 8; ep[9] = 9; ep[10] = 10; ep[11] = 11;
    for (let j = 0; j < N10; j++) {
      const c = solvedCubie();
      c.ep = ep.slice();
      applyMove(c, P2[j]);
      udMove2[ud * N10 + j] = udCoordOf(c.ep);
    }
  }
  for (let sp = 0; sp < 24; sp++) {
    const seq = permFromCoord(sp, 4);
    const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8 + seq[0], 8 + seq[1], 8 + seq[2], 8 + seq[3]];
    for (let j = 0; j < N10; j++) {
      const c = solvedCubie();
      c.ep = ep.slice();
      applyMove(c, P2[j]);
      spMove2[sp * N10 + j] = spCoordOf(c.ep);
    }
  }
}

// ---------------------------------------------------------------- pruning tables (BFS, Int8 depths)
// BFS distances to the solved state. `origin` is the solved state's index:
// flip and twist are 0 when solved, but the slice coordinate of the solved
// cube is 494 (slice edges in slots 8,9,10,11), not 0.
function bfsPrune(size: number, nMoves: number, move: (s: number, m: number) => number, origin: number): Int8Array {
  const depth = new Int8Array(size).fill(-1);
  const queue = new Int32Array(size);
  depth[origin] = 0;
  queue[0] = origin;
  let head = 0, tail = 1;
  while (head < tail) {
    const s = queue[head++];
    const d = depth[s] + 1;
    for (let m = 0; m < nMoves; m++) {
      const ns = move(s, m);
      if (depth[ns] < 0) { depth[ns] = d; queue[tail++] = ns; }
    }
  }
  return depth;
}

let flipSlicePrun: Int8Array;
let twistSlicePrun: Int8Array;
let cpSlicePrun: Int8Array;
let udPrun: Int8Array;

function buildPruningTables(): void {
  flipSlicePrun = bfsPrune(2048 * 495, N18, (s, m) => {
    const fl = (s / 495) | 0, sl = s % 495;
    return flipMove[fl * N18 + m] * 495 + sliceMove[sl * N18 + m];
  }, 494);
  twistSlicePrun = bfsPrune(2187 * 495, N18, (s, m) => {
    const tw = (s / 495) | 0, sl = s % 495;
    return twistMove[tw * N18 + m] * 495 + sliceMove[sl * N18 + m];
  }, 494);
  cpSlicePrun = bfsPrune(40320 * 24, N10, (s, m) => {
    const cp = (s / 24) | 0, sp = s % 24;
    return cpMove2[cp * N10 + m] * 24 + spMove2[sp * N10 + m];
  }, 0);
  udPrun = bfsPrune(40320, N10, (s, m) => udMove2[s * N10 + m], 0);
}

// ---------------------------------------------------------------- search
// Fixed node budgets: determinism comes from never using the clock.
// Search effort is bounded by fixed node counts (never the wall clock), so two
// runs are byte-identical. A global pool bounds the whole set's work; each
// cube also has its own cap, and an emergency allowance guarantees every cube
// still gets a valid solution even if the pool runs dry.
const TOTAL_NODE_BUDGET = 35000000;
const PER_CUBE_NODES = 10000000;
const EMERGENCY_NODES = 300000;
const P1_PER_LEVEL = 3000;
const P1_MAX_DEPTH = 12;
const P2_MAX_DEPTH = 18;

let nodesUsed = 0;
let nodeLimit = 0;
const nodesLeft = (): boolean => nodesUsed < nodeLimit;

// Phase-1 DFS collecting solutions of exactly `targetDepth` length (h == 0 at
// that depth). `out` receives move arrays. Stops when out is full or budget ends.
function phase1Collect(
  flip: number, twist: number, slice: number, targetDepth: number,
  out: number[][], path: number[], maxCollect: number, orderOffset: number,
): void {
  const h = Math.max(flipSlicePrun[flip * 495 + slice], twistSlicePrun[twist * 495 + slice]);
  const depth = path.length;
  if (depth + h > targetDepth) return;
  if (h === 0) {
    if (depth === targetDepth) out.push(path.slice());
    return;
  }
  if (depth === targetDepth) return;
  if (!nodesLeft()) return;
  nodesUsed++;
  const lastFace = depth === 0 ? -1 : FACE_OF(path[depth - 1]);
  for (let k = 0; k < N18; k++) {
    const m = (orderOffset + k) % N18;
    const face = FACE_OF(m);
    if (face === lastFace) continue;
    if (lastFace >= 0 && face === OPP[lastFace] && face < lastFace) continue; // commuting pair dedup
    path.push(m);
    phase1Collect(
      flipMove[flip * N18 + m], twistMove[twist * N18 + m], sliceMove[slice * N18 + m],
      targetDepth, out, path, maxCollect, orderOffset,
    );
    path.pop();
    if (out.length >= maxCollect || !nodesLeft()) return;
  }
}

// Phase-2 DFS: find a solution of at most `maxDepth` moves from (cp, ud, sp).
// Returns the move list (in P2 indices) or null. `lastFace` is the face of the
// last phase-1 move, so the first phase-2 move never repeats that face.
function phase2Search(
  cp: number, ud: number, sp: number, maxDepth: number, lastFace: number,
): number[] | null {
  const path: number[] = [];
  const dfs = (cp2: number, ud2: number, sp2: number): number[] | null => {
    const h = Math.max(cpSlicePrun[cp2 * 24 + sp2], udPrun[ud2]);
    const depth = path.length;
    if (depth + h > maxDepth) return null;
    if (h === 0) return path.slice();
    if (depth === maxDepth) return null;
    if (!nodesLeft()) return null;
    nodesUsed++;
    const lf = depth === 0 ? lastFace : FACE_OF(P2[path[depth - 1]]);
    for (let j = 0; j < N10; j++) {
      const face = FACE_OF(P2[j]);
      if (face === lf) continue;
      if (lf >= 0 && face === OPP[lf] && face < lf) continue;
      path.push(j);
      const r = dfs(cpMove2[cp2 * N10 + j], udMove2[ud2 * N10 + j], spMove2[sp2 * N10 + j]);
      if (r !== null) return r;
      path.pop();
      if (!nodesLeft()) return null;
    }
    return null;
  };
  return dfs(cp, ud, sp);
}

// Merge adjacent moves on the same face (U U -> U2, U U' -> cancel, ...).
function cleanup(moves: number[]): number[] {
  const out: number[] = [];
  for (const m of moves) {
    const top = out.length - 1;
    if (top >= 0 && FACE_OF(out[top]) === FACE_OF(m)) {
      const combined = ((out[top] % 3) + 1 + ((m % 3) + 1)) % 4;
      out.pop();
      if (combined !== 0) out.push(FACE_OF(m) * 3 + (combined - 1));
    } else {
      out.push(m);
    }
  }
  return out;
}

export const solveStats = { nodes: 0, p1Paths: 0, p1Depth: 0, bestLen: 0 };

function cubeNodeBudget(): number {
  const remaining = TOTAL_NODE_BUDGET - nodesUsed;
  return Math.min(PER_CUBE_NODES, Math.max(EMERGENCY_NODES, remaining));
}

function solveCube(start: Cubie): number[] {
  const nodesBefore = nodesUsed;
  nodeLimit = nodesUsed + cubeNodeBudget();
  const flip0 = flipCoord(start.eo);
  const twist0 = twistCoord(start.co);
  const slice0 = sliceCoord(start.ep);
  const h0 = Math.max(flipSlicePrun[flip0 * 495 + slice0], twistSlicePrun[twist0 * 495 + slice0]);
  if (h0 === 0 && isSolved(start)) return [];

  let best: number[] | null = null;
  let bestLen = Infinity;
  let bestP1Len = -1;
  const seenP2 = new Set<string>();

  // Try one phase-1 path: solve phase 2 optimally for it (first depth with a
  // solution is optimal for this path) and keep the shortest total.
  const tryPath = (p1: number[]): void => {
    if (!nodesLeft()) return;
    if (p1.length + 1 >= bestLen) return;
    const mid = cloneCubie(start);
    applyMoves(mid, p1);
    const cp = cpCoordOf(mid.cp);
    const ud = udCoordOf(mid.ep);
    const sp = spCoordOf(mid.ep);
    const key = cp + ',' + ud + ',' + sp;
    if (seenP2.has(key)) return;
    seenP2.add(key);
    const h2 = Math.max(cpSlicePrun[cp * 24 + sp], udPrun[ud]);
    if (p1.length + h2 >= bestLen) return;
    const lastFace = FACE_OF(p1[p1.length - 1]);
    for (let d2 = h2; d2 <= Math.min(P2_MAX_DEPTH, bestLen - p1.length - 1); d2++) {
      if (!nodesLeft()) return;
      const p2 = phase2Search(cp, ud, sp, d2, lastFace);
      if (p2 !== null) {
        const total = p1.concat(p2.map((j) => P2[j]));
        if (total.length < bestLen) { best = total; bestLen = total.length; bestP1Len = p1.length; }
        return; // first d2 with a solution is optimal for this path
      }
    }
  };

  // Collect phase-1 paths level by level (shortest first), several per level:
  // a slightly longer phase-1 path often has a much shorter phase 2.
  let p1Total = 0;
  for (let L = h0; L <= P1_MAX_DEPTH; L++) {
    if (!nodesLeft()) break;
    const level: number[][] = [];
    for (const off of [0, 6, 12]) {
      if (!nodesLeft()) break;
      const chunk: number[][] = [];
      phase1Collect(flip0, twist0, slice0, L, chunk, [], P1_PER_LEVEL / 3, off);
      level.push(...chunk);
    }
    p1Total += level.length;
    // Cheapest phase-2 lower bound first, so bestLen drops early and prunes.
    const scored = level.map((p1) => {
      const mid = cloneCubie(start);
      applyMoves(mid, p1);
      const cp = cpCoordOf(mid.cp);
      const ud = udCoordOf(mid.ep);
      const sp = spCoordOf(mid.ep);
      const h2 = Math.max(cpSlicePrun[cp * 24 + sp], udPrun[ud]);
      return { p1, lb: p1.length + h2 };
    }).sort((a, b) => a.lb - b.lb);
    for (const { p1 } of scored) {
      tryPath(p1);
      if (!nodesLeft()) break;
    }
  }

  // Fallback (should not trigger: phase 1 is <= 12 and phase 2 <= 18 always
  // has a solution): widen the search with whatever budget is left.
  if (best === null) {
    nodeLimit = nodesUsed + Math.min(1500000, cubeNodeBudget());
    for (let L = P1_MAX_DEPTH + 1; L <= 14 && best === null; L++) {
      const extra: number[][] = [];
      phase1Collect(flip0, twist0, slice0, L, extra, [], P1_PER_LEVEL, 0);
      for (const p1 of extra) {
        const mid = cloneCubie(start);
        applyMoves(mid, p1);
        const p2 = phase2Search(cpCoordOf(mid.cp), udCoordOf(mid.ep), spCoordOf(mid.ep), P2_MAX_DEPTH, FACE_OF(p1[p1.length - 1]));
        if (p2 !== null) { best = p1.concat(p2.map((j) => P2[j])); break; }
        if (!nodesLeft()) break;
      }
    }
  }
  if (best === null) throw new Error('no solution found within node budget');

  const cleaned = cleanup(best);
  // Safety: verify the cleaned solution really solves the cube.
  const check = cloneCubie(start);
  applyMoves(check, cleaned);
  if (!isSolved(check)) return best;
  solveStats.nodes = nodesUsed - nodesBefore;
  solveStats.p1Paths = p1Total;
  solveStats.p1Depth = bestP1Len;
  solveStats.bestLen = cleaned.length;
  return cleaned;
}


// Tables are built lazily on first solve (also at module load for the CLI).
buildMoveTables();
buildPruningTables();

export { solveCube, fromFacelets, applyMoves, cloneCubie, isSolved, moveName, flipCoord, twistCoord, sliceCoord, cpCoordOf, udCoordOf, spCoordOf, flipMove, twistMove, sliceMove, cpMove2, udMove2, spMove2, flipSlicePrun, twistSlicePrun, cpSlicePrun, udPrun, P2, N18, N10, FACE_OF };
