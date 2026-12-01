// Rubik's Cube solver: Kociemba two-phase algorithm, implemented from scratch.
// Reads /input/<id>/cube.txt (54-letter facelet string, faces U,R,F,D,L,B in
// Kociemba order) and writes /output/<id>/solution.txt with a short solution
// in the half-turn metric. Fully deterministic: search effort is budgeted by
// node counts, never by the clock.
//
// Method: cubie representation with move tables derived from cube geometry;
// phase-1 coordinates (corner twist, edge flip, UD-slice combination) with
// BFS pruning tables; bounded phase-1 passes (bound on depth + heuristic)
// that try a bounded phase-2 search at every G1 state reached, keeping the
// shortest complete solution found within a fixed node budget per cube.
import { existsSync, mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- geometry
const FACES = ['U', 'R', 'F', 'D', 'L', 'B'];
const NORMALS = { U: [0, 1, 0], D: [0, -1, 0], R: [1, 0, 0], L: [-1, 0, 0], F: [0, 0, 1], B: [0, 0, -1] };
const FACE_OF_NORMAL = new Map(Object.entries(NORMALS).map(([f, n]) => [n.join(','), f]));

// Facelet positions in Kociemba order (U1..U9, R1..R9, F1..F9, D1..D9, L1..L9, B1..B9).
function faceletsFor(face) {
  const out = [];
  if (face === 'U') { for (const z of [-1, 0, 1]) for (const x of [-1, 0, 1]) out.push([[x, 1, z], NORMALS.U]); }
  if (face === 'R') { for (const y of [1, 0, -1]) for (const z of [1, 0, -1]) out.push([[1, y, z], NORMALS.R]); }
  if (face === 'F') { for (const y of [1, 0, -1]) for (const x of [-1, 0, 1]) out.push([[x, y, 1], NORMALS.F]); }
  if (face === 'D') { for (const z of [1, 0, -1]) for (const x of [-1, 0, 1]) out.push([[x, -1, z], NORMALS.D]); }
  if (face === 'L') { for (const y of [1, 0, -1]) for (const z of [-1, 0, 1]) out.push([[-1, y, z], NORMALS.L]); }
  if (face === 'B') { for (const y of [1, 0, -1]) for (const x of [1, 0, -1]) out.push([[x, y, -1], NORMALS.B]); }
  return out;
}
const FACELET_INDEX = new Map();
for (const f of FACES) for (const [p, n] of faceletsFor(f)) FACELET_INDEX.set(p.join(',') + '|' + n.join(','), FACELET_INDEX.size);
function fidx(p, n) { return FACELET_INDEX.get(p.join(',') + '|' + n.join(',')); }

// Clockwise quarter-turn rotations (viewed from outside the named face).
const ROT = {
  U: ([x, y, z]) => [-z, y, x],
  D: ([x, y, z]) => [z, y, -x],
  R: ([x, y, z]) => [x, z, -y],
  L: ([x, y, z]) => [x, -z, y],
  F: ([x, y, z]) => [y, -x, z],
  B: ([x, y, z]) => [-y, x, z],
};
const INLAYER = {
  U: (p) => p[1] === 1, D: (p) => p[1] === -1,
  R: (p) => p[0] === 1, L: (p) => p[0] === -1,
  F: (p) => p[2] === 1, B: (p) => p[2] === -1,
};
// Move m = face*3 + power; power 0 = clockwise, 1 = half, 2 = counter-clockwise.
function rotVec(face, power, v) { let r = v; for (let i = 0; i <= power; i++) r = ROT[face](r); return r; }

// Cubie positions: coordinates plus the face directions of their stickers,
// primary (U/D for corners and UD edges, F/B for slice edges) first.
const CORNERS = [
  [[1, 1, 1], ['U', 'R', 'F']], [[-1, 1, 1], ['U', 'F', 'L']],
  [[-1, 1, -1], ['U', 'L', 'B']], [[1, 1, -1], ['U', 'B', 'R']],
  [[1, -1, 1], ['D', 'F', 'R']], [[-1, -1, 1], ['D', 'L', 'F']],
  [[-1, -1, -1], ['D', 'B', 'L']], [[1, -1, -1], ['D', 'R', 'B']],
];
const EDGES = [
  [[1, 1, 0], ['U', 'R']], [[0, 1, 1], ['U', 'F']], [[-1, 1, 0], ['U', 'L']], [[0, 1, -1], ['U', 'B']],
  [[1, -1, 0], ['D', 'R']], [[0, -1, 1], ['D', 'F']], [[-1, -1, 0], ['D', 'L']], [[0, -1, -1], ['D', 'B']],
  [[1, 0, 1], ['F', 'R']], [[-1, 0, 1], ['F', 'L']], [[-1, 0, -1], ['B', 'L']], [[1, 0, -1], ['B', 'R']],
];
const CORNER_POS = new Map(CORNERS.map(([p], i) => [p.join(','), i]));
const EDGE_POS = new Map(EDGES.map(([p], i) => [p.join(','), i]));

// Cubie-level move tables derived from the geometry.
const posDestC = [], coMove = [], posDestE = [], eoMove = [];
for (let pos = 0; pos < 8; pos++) {
  const [p, dirs] = CORNERS[pos];
  posDestC.push([]); coMove.push([[], [], []]);
  for (let m = 0; m < 18; m++) {
    const face = FACES[(m / 3) | 0], power = m % 3;
    const dest = INLAYER[face](p) ? CORNER_POS.get(rotVec(face, power, p).join(',')) : pos;
    posDestC[pos].push(dest);
    for (let k = 0; k < 3; k++) {
      let n = NORMALS[dirs[k]];
      if (INLAYER[face](p)) n = rotVec(face, power, n);
      coMove[pos][k].push(CORNERS[dest][1].indexOf(FACE_OF_NORMAL.get(n.join(','))));
    }
  }
}
for (let pos = 0; pos < 12; pos++) {
  const [p, dirs] = EDGES[pos];
  posDestE.push([]); eoMove.push([[], []]);
  for (let m = 0; m < 18; m++) {
    const face = FACES[(m / 3) | 0], power = m % 3;
    const dest = INLAYER[face](p) ? EDGE_POS.get(rotVec(face, power, p).join(',')) : pos;
    posDestE[pos].push(dest);
    for (let k = 0; k < 2; k++) {
      let n = NORMALS[dirs[k]];
      if (INLAYER[face](p)) n = rotVec(face, power, n);
      eoMove[pos][k].push(FACE_OF_NORMAL.get(n.join(',')) === EDGES[dest][1][0] ? 0 : 1);
    }
  }
}

const CORNER_BY_COLORS = new Map(CORNERS.map(([, dirs], i) => [[...dirs].sort().join(''), i]));
const EDGE_BY_COLORS = new Map(EDGES.map(([, dirs], i) => [[...dirs].sort().join(''), i]));

function parseCube(text) {
  const f = text.replace(/[^URFDLB]/g, '');
  if (f.length !== 54) throw new Error('cube.txt must hold 54 facelets');
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let pos = 0; pos < 8; pos++) {
    const [p, dirs] = CORNERS[pos];
    const cols = dirs.map((d) => f[fidx(p, NORMALS[d])]);
    const cub = CORNER_BY_COLORS.get([...cols].sort().join(''));
    if (cub === undefined) throw new Error('invalid corner');
    cp[pos] = cub;
    co[pos] = cols.findIndex((c) => c === 'U' || c === 'D');
  }
  for (let pos = 0; pos < 12; pos++) {
    const [p, dirs] = EDGES[pos];
    const cols = dirs.map((d) => f[fidx(p, NORMALS[d])]);
    const cub = EDGE_BY_COLORS.get([...cols].sort().join(''));
    if (cub === undefined) throw new Error('invalid edge');
    ep[pos] = cub;
    eo[pos] = cols[0] === EDGES[cub][1][0] ? 0 : 1;
  }
  return { cp, co, ep, eo };
}

const _cpA = new Array(8), _coA = new Array(8), _epA = new Array(12), _eoA = new Array(12);
const _cpB = new Array(8), _coB = new Array(8), _epB = new Array(12), _eoB = new Array(12);
function cubieAfter(init, moves) {
  let cp = _cpA, co = _coA, ep = _epA, eo = _eoA;
  for (let i = 0; i < 8; i++) { cp[i] = init.cp[i]; co[i] = init.co[i]; }
  for (let i = 0; i < 12; i++) { ep[i] = init.ep[i]; eo[i] = init.eo[i]; }
  for (const m of moves) {
    const cp2 = cp === _cpA ? _cpB : _cpA, co2 = co === _coA ? _coB : _coA;
    const ep2 = ep === _epA ? _epB : _epA, eo2 = eo === _eoA ? _eoB : _eoA;
    for (let pos = 0; pos < 8; pos++) { const d = posDestC[pos][m]; cp2[d] = cp[pos]; co2[d] = coMove[pos][co[pos]][m]; }
    for (let pos = 0; pos < 12; pos++) { const d = posDestE[pos][m]; ep2[d] = ep[pos]; eo2[d] = eoMove[pos][eo[pos]][m]; }
    cp = cp2; co = co2; ep = ep2; eo = eo2;
  }
  return { cp, co, ep, eo };
}

// ------------------------------------------------------------- coordinates
const POW3 = [1, 3, 9, 27, 81, 243, 729];
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const POP = new Uint8Array(256);
for (let i = 1; i < 256; i++) POP[i] = POP[i >> 1] + (i & 1);
function popcount(x) { return POP[x & 255] + POP[(x >> 8) & 255]; }

function encodeTwist(co) { let t = 0; for (let i = 0; i < 7; i++) t += co[i] * POW3[i]; return t; }
function decodeTwist(t) { const co = new Array(8); let s = 0; for (let i = 0; i < 7; i++) { co[i] = t % 3; s += co[i]; t = (t / 3) | 0; } co[7] = (3 - (s % 3)) % 3; return co; }
function encodeFlip(eo) { let t = 0; for (let i = 0; i < 11; i++) t += eo[i] << i; return t; }
function decodeFlip(t) { const eo = new Array(12); let s = 0; for (let i = 0; i < 11; i++) { eo[i] = t & 1; s += eo[i]; t >>= 1; } eo[11] = s & 1; return eo; }

const BINOM = [];
for (let n = 0; n <= 12; n++) { BINOM.push([]); for (let k = 0; k <= 12; k++) BINOM[n][k] = k > n ? 0 : k === 0 || k === n ? 1 : BINOM[n - 1][k - 1] + BINOM[n - 1][k]; }
const sliceMaskByRank = new Int32Array(495);
const sliceRankByMask = new Int32Array(4096).fill(-1);
for (let mask = 0; mask < 4096; mask++) {
  if (popcount(mask) !== 4) continue;
  const p = [];
  for (let i = 0; i < 12; i++) if (mask & (1 << i)) p.push(i);
  const rank = BINOM[11 - p[3]][1] + BINOM[11 - p[2]][2] + BINOM[11 - p[1]][3] + BINOM[11 - p[0]][4];
  sliceMaskByRank[rank] = mask;
  sliceRankByMask[mask] = rank;
}

function rankPerm(p) {
  const n = p.length;
  let rank = 0, used = 0;
  for (let i = 0; i < n; i++) {
    const v = p[i];
    rank += (v - popcount(used & ((1 << v) - 1))) * FACT[n - 1 - i];
    used |= 1 << v;
  }
  return rank;
}
function rankPermOff(p, start, n, off) {
  let rank = 0, used = 0;
  for (let i = 0; i < n; i++) {
    const v = p[start + i] - off;
    rank += (v - popcount(used & ((1 << v) - 1))) * FACT[n - 1 - i];
    used |= 1 << v;
  }
  return rank;
}
function unrankPerm(rank, n) {
  const p = new Array(n);
  let used = 0;
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    let idx = (rank / f) | 0;
    rank %= f;
    for (let v = 0; v < n; v++) {
      if (used & (1 << v)) continue;
      if (idx === 0) { p[i] = v; used |= 1 << v; break; }
      idx--;
    }
  }
  return p;
}

// ------------------------------------------------------------------- tables
const P2 = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16]; // U U2 U' D D2 D' R2 F2 L2 B2
let twistMove, flipMove, sliceMove, cornerPermMove, edgePermMove, slicePermMove;
let twistSlicePrun, flipSlicePrun, cornerSlicePrun, edgeSlicePrun, twistFlipPrun;

function bfs(size, neighbors) {
  const dist = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  dist[0] = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const cur = queue[head++];
    const d = dist[cur] + 1;
    neighbors(cur, (nxt) => { if (dist[nxt] === 255) { dist[nxt] = d; queue[tail++] = nxt; } });
  }
  return dist;
}

function buildTables() {
  twistMove = new Int32Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    const co = decodeTwist(t);
    for (let m = 0; m < 18; m++) {
      const co2 = new Array(8);
      for (let pos = 0; pos < 8; pos++) co2[posDestC[pos][m]] = coMove[pos][co[pos]][m];
      twistMove[t * 18 + m] = encodeTwist(co2);
    }
  }
  flipMove = new Int32Array(2048 * 18);
  for (let t = 0; t < 2048; t++) {
    const eo = decodeFlip(t);
    for (let m = 0; m < 18; m++) {
      const eo2 = new Array(12);
      for (let pos = 0; pos < 12; pos++) eo2[posDestE[pos][m]] = eoMove[pos][eo[pos]][m];
      flipMove[t * 18 + m] = encodeFlip(eo2);
    }
  }
  sliceMove = new Int32Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    const mask = sliceMaskByRank[s];
    for (let m = 0; m < 18; m++) {
      let nm = 0;
      for (let pos = 0; pos < 12; pos++) if (mask & (1 << pos)) nm |= 1 << posDestE[pos][m];
      sliceMove[s * 18 + m] = sliceRankByMask[nm];
    }
  }
  cornerPermMove = new Int32Array(40320 * 18);
  for (let r = 0; r < 40320; r++) {
    const cp = unrankPerm(r, 8);
    for (let m = 0; m < 18; m++) {
      const cp2 = new Array(8);
      for (let pos = 0; pos < 8; pos++) cp2[posDestC[pos][m]] = cp[pos];
      cornerPermMove[r * 18 + m] = rankPerm(cp2);
    }
  }
  edgePermMove = new Int32Array(40320 * 10);
  for (let r = 0; r < 40320; r++) {
    const ep = unrankPerm(r, 8);
    for (let i = 0; i < 10; i++) {
      const m = P2[i];
      const ep2 = new Array(8);
      for (let pos = 0; pos < 8; pos++) ep2[posDestE[pos][m]] = ep[pos];
      edgePermMove[r * 10 + i] = rankPerm(ep2);
    }
  }
  slicePermMove = new Int32Array(24 * 10);
  for (let r = 0; r < 24; r++) {
    const sp = unrankPerm(r, 4);
    for (let i = 0; i < 10; i++) {
      const m = P2[i];
      const sp2 = new Array(4);
      for (let j = 0; j < 4; j++) sp2[posDestE[8 + j][m] - 8] = sp[j];
      slicePermMove[r * 10 + i] = rankPerm(sp2);
    }
  }
  twistSlicePrun = bfs(2187 * 495, (cur, emit) => {
    const t = (cur / 495) | 0, s = cur % 495;
    for (let m = 0; m < 18; m++) emit(twistMove[t * 18 + m] * 495 + sliceMove[s * 18 + m]);
  });
  flipSlicePrun = bfs(2048 * 495, (cur, emit) => {
    const t = (cur / 495) | 0, s = cur % 495;
    for (let m = 0; m < 18; m++) emit(flipMove[t * 18 + m] * 495 + sliceMove[s * 18 + m]);
  });
  twistFlipPrun = (() => {
    const size = 2187 * 2048;
    const dist = new Uint8Array(size).fill(255);
    const queue = new Int32Array(size);
    let head = 0, tail = 0;
    dist[0] = 0; queue[tail++] = 0;
    while (head < tail) {
      const cur = queue[head++];
      const d = dist[cur] + 1;
      const t = (cur / 2048) | 0, f = cur % 2048;
      for (let m = 0; m < 18; m++) {
        const nxt = twistMove[t * 18 + m] * 2048 + flipMove[f * 18 + m];
        if (dist[nxt] === 255) { dist[nxt] = d; queue[tail++] = nxt; }
      }
    }
    return dist;
  })();
  cornerSlicePrun = bfs(40320 * 24, (cur, emit) => {
    const c = (cur / 24) | 0, s = cur % 24;
    for (let i = 0; i < 10; i++) emit(cornerPermMove[c * 18 + P2[i]] * 24 + slicePermMove[s * 10 + i]);
  });
  edgeSlicePrun = bfs(40320 * 24, (cur, emit) => {
    const e = (cur / 24) | 0, s = cur % 24;
    for (let i = 0; i < 10; i++) emit(edgePermMove[e * 10 + i] * 24 + slicePermMove[s * 10 + i]);
  });
}

// ------------------------------------------------------------------- search
let nodeBudget = 10000000; // deterministic node budget for the current cube
let nodes, stopped, best, bestMoves, initState;
const path1 = [], path2 = [];
const phase2Cache = new Map(); // (cp,ep,sp,prevFace) -> max depthLeft proven unsolvable
const noG1Cache = new Map(); // (twist,flip,slice,prevFace) -> max remaining proven to hold no G1 state

function simplify(moves) {
  const stack = [];
  for (const m of moves) {
    stack.push(m);
    while (stack.length >= 2) {
      const a = stack[stack.length - 2], b = stack[stack.length - 1];
      if (((a / 3) | 0) !== ((b / 3) | 0)) break;
      const sum = ((a % 3) + 1 + (b % 3) + 1) % 4;
      stack.length -= 2;
      if (sum !== 0) stack.push(((a / 3) | 0) * 3 + (sum - 1));
    }
  }
  return stack;
}

function dfs2(cp, ep, sp, depthLeft, prevFace, prevAxis) {
  nodes++;
  if (bestMoves !== null && nodes > nodeBudget) { stopped = true; return false; }
  if (cp === 0 && ep === 0 && sp === 0) return true;
  if (depthLeft === 0) return false;
  const h = Math.max(cornerSlicePrun[cp * 24 + sp], edgeSlicePrun[ep * 24 + sp]);
  if (h > depthLeft) return false;
  const key = ((cp * 40320 + ep) * 24 + sp) * 7 + (prevFace + 1);
  const cached = phase2Cache.get(key);
  if (cached !== undefined && cached >= depthLeft) return false;
  for (let i = 0; i < 10; i++) {
    const m = P2[i];
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    const axis = face % 3;
    if (axis === prevAxis && face < prevFace) continue;
    path2.push(m);
    if (dfs2(cornerPermMove[cp * 18 + m], edgePermMove[ep * 10 + i], slicePermMove[sp * 10 + i], depthLeft - 1, face, axis)) return true;
    path2.pop();
    if (stopped) return false;
  }
  if (!stopped && phase2Cache.size < 120000) phase2Cache.set(key, Math.max(cached || 0, depthLeft));
  return false;
}

function tryG1(g) {
  const st = cubieAfter(initState, path1);
  const cp = rankPerm(st.cp);
  const ep = rankPermOff(st.ep, 0, 8, 0);
  const sp = rankPermOff(st.ep, 8, 4, 8);
  const h2 = Math.max(cornerSlicePrun[cp * 24 + sp], edgeSlicePrun[ep * 24 + sp]);
  if (g + h2 >= best) return;
  if (best === Infinity) {
    for (let d2 = h2; d2 <= 24; d2++) {
      path2.length = 0;
      if (dfs2(cp, ep, sp, d2, -1, -1)) {
        const sol = simplify(path1.concat(path2));
        if (sol.length < best) { best = sol.length; bestMoves = sol; }
        break;
      }
      if (stopped) return;
    }
    return;
  }
  path2.length = 0;
  if (dfs2(cp, ep, sp, best - g, -1, -1)) {
    const sol = simplify(path1.concat(path2));
    if (sol.length < best) { best = sol.length; bestMoves = sol; }
  }
}

const _candH = [], _candM = [], _candT = [], _candF = [], _candS = [], _candOrd = [], _candCnt = [];
for (let d = 0; d < 20; d++) {
  _candH.push(new Int16Array(18)); _candM.push(new Int8Array(18));
  _candT.push(new Int32Array(18)); _candF.push(new Int32Array(18)); _candS.push(new Int32Array(18));
  _candOrd.push(new Int8Array(18)); _candCnt.push(new Int16Array(16));
}

function dfsBounded(twist, flip, slice, g, B1, prevFace, prevAxis) {
  nodes++;
  if (bestMoves !== null && nodes > nodeBudget) { stopped = true; return false; }
  const inG1 = twist === 0 && flip === 0 && slice === 0;
  if (inG1) tryG1(g);
  if (g === B1) return inG1;
  const h = Math.max(twistSlicePrun[twist * 495 + slice], flipSlicePrun[flip * 495 + slice], twistFlipPrun[twist * 2048 + flip]);
  if (g + h > B1) return inG1;
  const r = B1 - g;
  const key = ((twist * 2048 + flip) * 495 + slice) * 7 + (prevFace + 1);
  const cached = noG1Cache.get(key);
  if (cached !== undefined && cached >= r) return false;
  const cH = _candH[g], cM = _candM[g], cT = _candT[g], cF = _candF[g], cS = _candS[g], cO = _candOrd[g], cC = _candCnt[g];
  let cn = 0;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    const axis = face % 3;
    if (axis === prevAxis && face < prevFace) continue;
    if (inG1 && (face === 0 || face === 3 || m % 3 === 1)) continue;
    const t2 = twistMove[twist * 18 + m], f2 = flipMove[flip * 18 + m], s2 = sliceMove[slice * 18 + m];
    const hc = g <= 7 ? Math.max(twistSlicePrun[t2 * 495 + s2], flipSlicePrun[f2 * 495 + s2]) : 0;
    if (g + 1 + hc > B1) continue;
    cH[cn] = hc; cM[cn] = m; cT[cn] = t2; cF[cn] = f2; cS[cn] = s2; cn++;
  }
  cC.fill(0);
  for (let i = 0; i < cn; i++) cC[cH[i]]++;
  let sum = 0;
  for (let v = 0; v < 16; v++) { const c = cC[v]; cC[v] = sum; sum += c; }
  for (let i = 0; i < cn; i++) cO[cC[cH[i]]++] = i;
  let found = inG1;
  for (let i = 0; i < cn; i++) {
    const ci = cO[i];
    const m = cM[ci];
    const face = (m / 3) | 0;
    const axis = face % 3;
    path1.push(m);
    if (dfsBounded(cT[ci], cF[ci], cS[ci], g + 1, B1, face, axis)) found = true;
    path1.pop();
    if (stopped) return found;
  }
  if (!found && !stopped && noG1Cache.size < 120000) noG1Cache.set(key, Math.max(cached || 0, r));
  return found;
}

function solve(state, budget) {
  noG1Cache.clear();
  phase2Cache.clear();
  initState = state;
  nodeBudget = budget;
  best = Infinity;
  bestMoves = null;
  nodes = 0;
  stopped = false;
  const twist0 = encodeTwist(state.co);
  const flip0 = encodeFlip(state.eo);
  let mask = 0;
  for (let pos = 0; pos < 12; pos++) if (state.ep[pos] >= 8) mask |= 1 << pos;
  const slice0 = sliceRankByMask[mask];
  const h1 = Math.max(twistSlicePrun[twist0 * 495 + slice0], flipSlicePrun[flip0 * 495 + slice0], twistFlipPrun[twist0 * 2048 + flip0]);
  for (let B1 = h1; B1 <= 16 && B1 < best && best > 14; B1++) {
    path1.length = 0;
    dfsBounded(twist0, flip0, slice0, 0, B1, -1, -1);
    if (stopped) break;
  }
  return bestMoves;
}

const MOVE_NAME = [];
for (let m = 0; m < 18; m++) MOVE_NAME.push(FACES[(m / 3) | 0] + ['', '2', "'"][m % 3]);

// --------------------------------------------------------------------- main
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
buildTables();
const ids = readdirSync(I).sort().filter((id) => existsSync(join(I, id, 'cube.txt')));
for (const id of ids) {
  let answer = '\n';
  try {
    const state = parseCube(readFileSync(join(I, id, 'cube.txt'), 'utf8'));
    const moves = solve(state, 6500000);
    if (moves === null) throw new Error('no solution found');
    answer = moves.map((m) => MOVE_NAME[m]).join(' ') + '\n';
  } catch {
    answer = '\n';
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), answer);
}
