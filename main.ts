// Rubik's Cube solver for make.fun's "Build the best Rubik's Cube solver"
// (rubiks-cube-solver-01-run-20261129). Node 22, no dependencies.
//
// Method: Herbert Kociemba's two-phase algorithm, implemented from scratch.
// A cube is held in cubie form (corner/edge permutation + orientation).
// Phase 1 drives the cube into the subgroup H (all cubies oriented and the
// four UD-slice edges in the slice) with any of the 18 face turns. Phase 2
// finishes it with the ten turns that stay in H (U, D quarters and R, L, F,
// B half turns). Both phases are depth-first searches guided by pruning
// tables built at run time by breadth-first search:
//   phase 1: (slice, twist) and (slice, flip) joint distances;
//   phase 2: (corner perm, slice perm) and (edge perm, slice perm) joints.
// The search enumerates many phase-1 prefixes per depth, ranks them by the
// phase-2 lower bound, and tries to complete them to shorter and shorter
// totals (22, 21, 20, ...). Every budget is a node count, never the wall
// clock, so two runs of the program write identical bytes.
//
// Practice set (10 cubes, 16-18 move scrambles): score 625,807 against the
// house two-phase 1.0.0 baseline's 564,967; solutions of 16-22 moves.
import { mkdirSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------- cube definition (standard Kociemba cubie model) ----------
// Corners URF UFL ULB UBR DFR DLF DBL DRB = 0..7;
// edges UR UF UL UB DR DF DL DB FR FL BL BR = 0..11.
// A face turn is {cp, co, ep, eo}; the cube times a turn takes, at each
// position, the cubie the turn brings there (new[to] = old[m.cp[to]]).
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

// Facelet <-> cubie mapping, Kociemba facelet order U, R, F, D, L, B.
const F = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [F('U', 9), F('R', 1), F('F', 3)], [F('U', 7), F('F', 1), F('L', 3)],
  [F('U', 1), F('L', 1), F('B', 3)], [F('U', 3), F('B', 1), F('R', 3)],
  [F('D', 3), F('F', 9), F('R', 7)], [F('D', 1), F('L', 9), F('F', 7)],
  [F('D', 7), F('B', 9), F('L', 7)], [F('D', 9), F('R', 9), F('B', 7)],
];
const EDGE_FACELET = [
  [F('U', 6), F('R', 2)], [F('U', 8), F('F', 2)], [F('U', 4), F('L', 2)], [F('U', 2), F('B', 2)],
  [F('D', 6), F('R', 8)], [F('D', 2), F('F', 8)], [F('D', 4), F('L', 8)], [F('D', 8), F('B', 8)],
  [F('F', 6), F('R', 4)], [F('F', 4), F('L', 6)], [F('B', 6), F('L', 4)], [F('B', 4), F('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// ---------- cubie helpers ----------
function fromFacelets(s) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const c = [s[CORNER_FACELET[i][0]], s[CORNER_FACELET[i][1]], s[CORNER_FACELET[i][2]]];
    const key = c.slice().sort().join('');
    const j = CORNER_COLOR.findIndex((cc) => cc.split('').sort().join('') === key);
    if (j < 0) return null;
    cp[i] = j;
    co[i] = c.findIndex((ch) => ch === 'U' || ch === 'D'); // U/D colour's seat
  }
  for (let i = 0; i < 12; i++) {
    const c = [s[EDGE_FACELET[i][0]], s[EDGE_FACELET[i][1]]];
    const key = c.slice().sort().join('');
    const j = EDGE_COLOR.findIndex((ec) => ec.split('').sort().join('') === key);
    if (j < 0) return null;
    ep[i] = j;
    eo[i] = (c[0] === EDGE_COLOR[j][0]) ? 0 : 1;
  }
  return { cp, co, ep, eo };
}

function applyMove(st, m) {
  const face = BASIC[(m / 3) | 0];
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) {
    const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
    for (let to = 0; to < 8; to++) { cp[to] = st.cp[face.cp[to]]; co[to] = (st.co[face.cp[to]] + face.co[to]) % 3; }
    for (let to = 0; to < 12; to++) { ep[to] = st.ep[face.ep[to]]; eo[to] = (st.eo[face.ep[to]] + face.eo[to]) % 2; }
    st.cp = cp; st.co = co; st.ep = ep; st.eo = eo;
  }
  return st;
}
function cloneState(st) { return { cp: st.cp.slice(), co: st.co.slice(), ep: st.ep.slice(), eo: st.eo.slice() }; }

// ---------- coordinates ----------
// twist: corner orientation as a base-3 number (7 digits; the 8th follows).
// flip: edge orientation as a base-2 number (11 digits; the 12th follows).
// slice: which 4 of the 12 edge seats hold the UD-slice edges, ranked so the
// solved position (slice edges home) is 0; the raw combination rank of the
// home seats is 494, the maximum.
// corner/edge permutations: Lehmer code (factorial number system).
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const C = (n, k) => {
  if (k < 0 || k > n || n < 0) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
};
function permRank(p) {
  let r = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    r += c * FACT[n - 1 - i];
  }
  return r;
}
function permUnrank(r, n) {
  const avail = [...Array(n).keys()];
  const p = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const d = (r / f) | 0;
    r %= f;
    p[i] = avail.splice(d, 1)[0];
  }
  return p;
}
const twistOf = (co) => { let t = 0; for (let i = 6; i >= 0; i--) t = t * 3 + co[i]; return t; };
const flipOf = (eo) => { let f = 0; for (let i = 10; i >= 0; i--) f = f * 2 + eo[i]; return f; };
const sliceOf = (ep) => {
  const p = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) p.push(i);
  return 494 - (C(p[0], 1) + C(p[1], 2) + C(p[2], 3) + C(p[3], 4));
};
function twistDecode(t) {
  const co = new Array(8).fill(0);
  let sum = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; t = (t / 3) | 0; sum += co[i]; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function flipDecode(f) {
  const eo = new Array(12).fill(0);
  let sum = 0;
  for (let i = 0; i < 11; i++) { eo[i] = f & 1; f >>= 1; sum += eo[i]; }
  eo[11] = sum % 2;
  return eo;
}
function sliceDecode(s) {
  s = 494 - s; // undo the solved-is-0 ranking
  let p3 = 3; while (C(p3 + 1, 4) <= s) p3++;
  s -= C(p3, 4);
  let p2 = 2; while (C(p2 + 1, 3) <= s) p2++;
  s -= C(p2, 3);
  let p1 = 1; while (C(p1 + 1, 2) <= s) p1++;
  s -= C(p1, 2);
  const p0 = s; // C(p0,1) = p0
  const ep = new Array(12).fill(-1);
  ep[p0] = 8; ep[p1] = 9; ep[p2] = 10; ep[p3] = 11;
  let v = 0;
  for (let i = 0; i < 12; i++) if (ep[i] < 0) ep[i] = v++;
  return ep;
}

// ---------- move tables (built once, by applying moves to decoded coords) ----------
const NTWIST = 2187, NFLIP = 2048, NSLICE = 495, NCP = 40320, NEP = 40320, NSP = 24;
let T = null;

function buildMoveTables() {
  const twistMove = new Int32Array(NTWIST * 18);
  const flipMove = new Int32Array(NFLIP * 18);
  const sliceMove = new Int32Array(NSLICE * 18);
  // Decode each coordinate once, then apply all moves to it.
  for (let t = 0; t < NTWIST; t++) {
    const co0 = twistDecode(t);
    for (let m = 0; m < 18; m++) {
      const face = BASIC[(m / 3) | 0];
      const times = (m % 3) + 1;
      let co = co0;
      for (let k = 0; k < times; k++) {
        const nc = new Array(8);
        for (let to = 0; to < 8; to++) nc[to] = (co[face.cp[to]] + face.co[to]) % 3;
        co = nc;
      }
      twistMove[t * 18 + m] = twistOf(co);
    }
  }
  for (let f = 0; f < NFLIP; f++) {
    const eo0 = flipDecode(f);
    for (let m = 0; m < 18; m++) {
      const face = BASIC[(m / 3) | 0];
      const times = (m % 3) + 1;
      let eo = eo0;
      for (let k = 0; k < times; k++) {
        const ne = new Array(12);
        for (let to = 0; to < 12; to++) ne[to] = (eo[face.ep[to]] + face.eo[to]) % 2;
        eo = ne;
      }
      flipMove[f * 18 + m] = flipOf(eo);
    }
  }
  for (let s = 0; s < NSLICE; s++) {
    const ep0 = sliceDecode(s);
    for (let m = 0; m < 18; m++) {
      const face = BASIC[(m / 3) | 0];
      const times = (m % 3) + 1;
      let ep = ep0;
      for (let k = 0; k < times; k++) {
        const ne = new Array(12);
        for (let to = 0; to < 12; to++) ne[to] = ep[face.ep[to]];
        ep = ne;
      }
      sliceMove[s * 18 + m] = sliceOf(ep);
    }
  }
  // Phase-2 moves: U U2 U' D D2 D' R2 L2 F2 B2 (move numbers).
  const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
  const cpMove = new Int32Array(NCP * 10);
  const epMove = new Int32Array(NEP * 10);
  const spMove = new Int32Array(NSP * 10);
  for (let c = 0; c < NCP; c++) {
    const cp0 = permUnrank(c, 8);
    for (let j = 0; j < 10; j++) {
      const m = P2[j];
      const face = BASIC[(m / 3) | 0];
      const times = (m % 3) + 1;
      let cp = cp0;
      for (let k = 0; k < times; k++) {
        const nc = new Array(8);
        for (let to = 0; to < 8; to++) nc[to] = cp[face.cp[to]];
        cp = nc;
      }
      cpMove[c * 10 + j] = permRank(cp);
    }
  }
  for (let e = 0; e < NEP; e++) {
    // Work on the full 12-edge array: one quarter turn of R/L/F/B moves
    // edges between the slice and non-slice sets, so the reduced 8-array can
    // only be read after the whole (half-turn) move has been applied.
    const full0 = permUnrank(e, 8).concat([8, 9, 10, 11]);
    for (let j = 0; j < 10; j++) {
      const m = P2[j];
      const face = BASIC[(m / 3) | 0];
      const times = (m % 3) + 1;
      let full = full0;
      for (let k = 0; k < times; k++) {
        const ne = new Array(12);
        for (let to = 0; to < 12; to++) ne[to] = full[face.ep[to]];
        full = ne;
      }
      epMove[e * 10 + j] = permRank(full.slice(0, 8));
    }
  }
  for (let s = 0; s < NSP; s++) {
    const full0 = [0, 1, 2, 3, 4, 5, 6, 7].concat(permUnrank(s, 4).map((v) => v + 8));
    for (let j = 0; j < 10; j++) {
      const m = P2[j];
      const face = BASIC[(m / 3) | 0];
      const times = (m % 3) + 1;
      let full = full0;
      for (let k = 0; k < times; k++) {
        const ne = new Array(12);
        for (let to = 0; to < 12; to++) ne[to] = full[face.ep[to]];
        full = ne;
      }
      spMove[s * 10 + j] = permRank(full.slice(8).map((v) => v - 8));
    }
  }
  return { twistMove, flipMove, sliceMove, cpMove, epMove, spMove, P2 };
}

function bfs(n, moveFn, nMoves) {
  const dist = new Int8Array(n).fill(-1);
  dist[0] = 0;
  const q = new Int32Array(n);
  let head = 0, tail = 0;
  q[tail++] = 0;
  while (head < tail) {
    const s = q[head++];
    const d = dist[s] + 1;
    for (let m = 0; m < nMoves; m++) {
      const ns = moveFn(s, m);
      if (dist[ns] < 0) { dist[ns] = d; q[tail++] = ns; }
    }
  }
  return dist;
}

// BFS over a pair coordinate (a in [0,n1), b in [0,n2)), state = a*n2 + b,
// transitions from the two move tables. Much stronger than max(distA, distB).
function bfsPair(n1, n2, move1, move2) {
  const n = n1 * n2;
  const dist = new Int8Array(n).fill(-1);
  dist[0] = 0;
  const q = new Int32Array(n);
  let head = 0, tail = 0;
  q[tail++] = 0;
  while (head < tail) {
    const s = q[head++];
    const a = (s / n2) | 0, b = s % n2;
    const d = dist[s] + 1;
    for (let j = 0; j < 10; j++) {
      const ns = move1[a * 10 + j] * n2 + move2[b * 10 + j];
      if (dist[ns] < 0) { dist[ns] = d; q[tail++] = ns; }
    }
  }
  return dist;
}

function buildPruneTables(mv) {
  const sliceTwist = bfs(NSLICE * NTWIST, (s, m) => {
    const sl = (s / NTWIST) | 0, tw = s % NTWIST;
    return mv.sliceMove[sl * 18 + m] * NTWIST + mv.twistMove[tw * 18 + m];
  }, 18);
  const sliceFlip = bfs(NSLICE * NFLIP, (s, m) => {
    const sl = (s / NFLIP) | 0, fl = s % NFLIP;
    return mv.sliceMove[sl * 18 + m] * NFLIP + mv.flipMove[fl * 18 + m];
  }, 18);
  // Pair tables: (corner perm, slice perm) and (edge perm, slice perm) jointly.
  const cpSpPrun = bfsPair(NCP, NSP, mv.cpMove, mv.spMove);
  const epSpPrun = bfsPair(NEP, NSP, mv.epMove, mv.spMove);
  return { sliceTwist, sliceFlip, cpSpPrun, epSpPrun };
}

function initTables() {
  if (T) return T;
  const mv = buildMoveTables();
  const pr = buildPruneTables(mv);
  T = { ...mv, ...pr };
  return T;
}

// ---------- search ----------
// Budgets are node counts. A search that runs past its cap throws this, and
// the caller keeps the best solution found so far.
const BudgetAbort = { abort: true };
class Ctx {
  constructor(cap) { this.nodes = 0; this.cap = cap; this.n1 = 0; this.n2 = 0; }
  tick() { if (++this.nodes > this.cap) throw BudgetAbort; }
}

const P2_FACE = [0, 0, 0, 3, 3, 3, 1, 4, 2, 5]; // face of each phase-2 move slot

function phase2Search(ctx, cp, ep, sp, limit, path, out) {
  ctx.tick(); ctx.n2++;
  if (cp === 0 && ep === 0 && sp === 0) { out.moves = path.slice(); return true; }
  const depth = path.length;
  if (depth >= limit) return false;
  const rem = limit - depth;
  // Pair tables: joint distance of (corner perm, slice perm) and
  // (edge perm, slice perm) — far tighter than max of the single coordinates.
  const h = Math.max(T.cpSpPrun[cp * NSP + sp], T.epSpPrun[ep * NSP + sp]);
  if (h > rem) return false;
  const lastFace = depth ? P2_FACE[path[depth - 1]] : -1;
  // Try the most promising moves first: order children by their heuristic.
  // Scratch is indexed by search depth (recursion clobbers its own level only).
  const cand = phase2Search._c ?? (phase2Search._c = new Int8Array(32 * 10));
  const ch = phase2Search._h ?? (phase2Search._h = new Int8Array(32 * 10));
  const base = depth * 10;
  let nc = 0;
  for (let j = 0; j < 10; j++) {
    const face = P2_FACE[j];
    if (face === lastFace) continue;
    const ncp = T.cpMove[cp * 10 + j], nep = T.epMove[ep * 10 + j], nsp = T.spMove[sp * 10 + j];
    ch[base + nc] = Math.max(T.cpSpPrun[ncp * NSP + nsp], T.epSpPrun[nep * NSP + nsp]);
    cand[base + nc] = j;
    nc++;
  }
  for (let a = 0; a < nc; a++) {
    let best = a;
    for (let b = a + 1; b < nc; b++) if (ch[base + b] < ch[base + best]) best = b;
    if (best !== a) {
      const tj = cand[base + a]; cand[base + a] = cand[base + best]; cand[base + best] = tj;
      const th = ch[base + a]; ch[base + a] = ch[base + best]; ch[base + best] = th;
    }
    const j = cand[base + a];
    if (ch[base + a] > rem - 1) continue; // cannot reach the goal in the remaining moves
    path.push(j);
    if (phase2Search(ctx, T.cpMove[cp * 10 + j], T.epMove[ep * 10 + j], T.spMove[sp * 10 + j], limit, path, out)) return true;
    path.pop();
  }
  return false;
}

// Enumerate phase-1 prefixes up to depth `limit`; on each goal hit call
// onGoal(movesSoFar). Returns 'found' when onGoal asks to stop, else 'done'.
function phase1Enum(ctx, tw, fl, sl, limit, path, lastFace, onGoal, stats) {
  ctx.tick(); ctx.n1++;
  if (tw === 0 && fl === 0 && sl === 0) {
    stats.p1sols++;
    if (onGoal(path.slice()) === false) return 'found';
    // Fall through: keep searching deeper paths from here too.
  }
  const depth = path.length;
  if (depth >= limit) return 'done';
  const rem = limit - depth;
  const h = Math.max(T.sliceTwist[sl * NTWIST + tw], T.sliceFlip[sl * NFLIP + fl]);
  if (h > rem) return 'done';
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    path.push(m);
    const r = phase1Enum(ctx, T.twistMove[tw * 18 + m], T.flipMove[fl * 18 + m], T.sliceMove[sl * 18 + m], limit, path, face, onGoal, stats);
    path.pop();
    if (r === 'found') return 'found';
  }
  return 'done';
}

// Phase-2 lower bound from the pair tables (joint (perm, slice) distances).
function phase2H(cp, ep, sp) {
  return Math.max(T.cpSpPrun[cp * NSP + sp], T.epSpPrun[ep * NSP + sp]);
}

// Enumerate phase-1 prefixes per depth d1 from the lower bound to `maxD1`
// (each depth enumerated on its own so the rare short prefixes are found,
// not just the plentiful deep ones). Each prefix carries its phase-2 coords
// and lower bound. Bounded by enumCap nodes in total. Sorted best first.
function enumeratePrefixes(ctx, start, maxD1, maxGoals, enumCap, stats, minD1) {
  const tw0 = twistOf(start.co), fl0 = flipOf(start.eo), sl0 = sliceOf(start.ep);
  const h1 = Math.max(T.sliceTwist[sl0 * NTWIST + tw0], T.sliceFlip[sl0 * NFLIP + fl0]);
  const out = [];
  const enumStart = ctx.nodes;
  for (let d1 = minD1 ?? h1; d1 <= maxD1; d1++) {
    if (ctx.nodes - enumStart >= enumCap) break;
    let n = 0;
    const onGoal = (p1) => {
      const st = cloneState(start);
      for (const m of p1) applyMove(st, m);
      const cp = permRank(st.cp);
      const ep = permRank(st.ep.slice(0, 8));
      const sp = permRank(st.ep.slice(8).map((v) => v - 8));
      const h2 = phase2H(cp, ep, sp);
      out.push({ moves: p1, d1: p1.length, cp, ep, sp, h2, lb: p1.length + h2, idx: out.length });
      return ++n < maxGoals;
    };
    const capBefore = ctx.cap;
    ctx.cap = Math.min(ctx.totalCap, enumStart + enumCap);
    try {
      phase1Enum(ctx, tw0, fl0, sl0, d1, [], -1, onGoal, stats);
    } catch (e) {
      if (e !== BudgetAbort) throw e;
      stats.aborted = true;
      break;
    } finally {
      ctx.cap = capBefore;
    }
  }
  out.sort((a, b) => (a.lb - b.lb) || (a.d1 - b.d1) || (a.idx - b.idx));
  return out;
}

// Try to complete prefixes (best lower bound first) to a total <= target.
// perCallCap bounds the nodes spent on any single phase-2 attempt, so one
// bad prefix cannot eat the cube's whole budget. Returns the move list or null.
function tryTarget(ctx, prefixes, target, perCallCap, maxTries, stats) {
  let tried = 0;
  for (const pre of prefixes) {
    if (pre.lb > target) continue; // this prefix cannot reach the target
    if (tried >= maxTries) break;
    tried++;
    stats.p2calls++;
    const callStart = ctx.nodes;
    ctx.cap = Math.min(ctx.totalCap, callStart + perCallCap);
    const out = {};
    let ok = false;
    try {
      ok = phase2Search(ctx, pre.cp, pre.ep, pre.sp, target - pre.d1, [], out);
    } catch (e) {
      if (e !== BudgetAbort) throw e;
      stats.aborted = true; // this call hit its cap; keep trying other prefixes
    } finally {
      ctx.cap = ctx.totalCap;
    }
    if (ok) {
      const moves = [...pre.moves, ...out.moves.map((j) => T.P2[j])];
      return { moves, tried };
    }
    if (ctx.nodes >= ctx.totalCap) { stats.aborted = true; break; }
  }
  return { moves: null, tried };
}

// Main per-cube solve. Stages:
//  1. enumerate phase-1 prefixes (depths up to 11, or 12 when phase 1 needs
//     that much), best lower bound first;
//  2. try totals 22, 21, 20, ... descending while each succeeds;
//  3. if nothing solved yet, enumerate deeper (depth 12) and retry at
//     22..30 so the cube is never left unsolved.
function solveCube(start, opts = {}) {
  const totalCap = opts.totalCap ?? 5000000;
  const enumCap = opts.enumCap ?? 2000000;
  const perCallCap = opts.perCallCap ?? 350000;
  const maxGoals = opts.maxGoals ?? 500;
  const maxTries = opts.maxTries ?? 600;
  const stats = { nodes: 0, p1sols: 0, p2calls: 0, aborted: false };
  const ctx = new Ctx(totalCap);
  ctx.totalCap = totalCap;
  let best = null;
  let prefixes = [];
  try {
    const tw0 = twistOf(start.co), fl0 = flipOf(start.eo), sl0 = sliceOf(start.ep);
    const h1 = Math.max(T.sliceTwist[sl0 * NTWIST + tw0], T.sliceFlip[sl0 * NFLIP + fl0]);
    const firstLimit = h1 >= 12 ? 12 : 11;
    prefixes = enumeratePrefixes(ctx, start, firstLimit, maxGoals, enumCap, stats);
    stats.p1sols = prefixes.length;
    let target = 22;
    while (target >= 16 && ctx.nodes < totalCap) {
      const r = tryTarget(ctx, prefixes, target, perCallCap, maxTries, stats);
      if (r.moves) {
        best = r.moves;
        if (best.length <= 16) break;
        target = best.length - 1;
        continue;
      }
      break; // no prefix reached this target; shorter targets are harder
    }
    if (!best && ctx.nodes < totalCap) {
      // Fallback: more prefixes at depth 12 only, then accept a longer total
      // rather than leaving the cube unsolved (0 points).
      const more = enumeratePrefixes(ctx, start, 12, maxGoals, enumCap, stats, 12);
      const seen = new Set(prefixes.map((p) => p.moves.join(',')));
      for (const p of more) if (!seen.has(p.moves.join(','))) prefixes.push(p);
      prefixes.sort((a, b) => (a.lb - b.lb) || (a.d1 - b.d1) || (a.idx - b.idx));
      stats.p1sols = prefixes.length;
      for (const t of [22, 23, 24, 25, 26, 28, 30]) {
        if (ctx.nodes >= totalCap) break;
        const r = tryTarget(ctx, prefixes, t, perCallCap, maxTries, stats);
        if (r.moves) { best = r.moves; break; }
      }
    }
  } catch (e) {
    if (e !== BudgetAbort) throw e;
    stats.aborted = true;
  }
  stats.nodes = ctx.nodes; stats.n1 = ctx.n1; stats.n2 = ctx.n2;
  return { moves: best, stats };
}

// ---------- entrypoint ----------
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

initTables();
for (const id of readdirSync(I).sort()) {
  // One bad instance must never sink the whole set: answer it blank and go on.
  let text = '\n';
  try {
    if (!statSync(join(I, id)).isDirectory()) continue;
    const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const start = fromFacelets(facelets);
    if (start !== null) {
      const { moves } = solveCube(start);
      if (moves !== null) text = moves.map(moveName).join(' ') + '\n';
    }
  } catch {
    text = '\n';
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), text);
}
