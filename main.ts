// Rubik's cube solver v2: two-phase search with a sorted G1-endpoint pool, tail search and
// an inverse pass; cubes that stay at 19+ moves get fresh decompositions on two rotated
// frames (the G1 axis moved onto R/L and onto F/B by whole-cube rotation conjugation).
// All budgets are node counts (deterministic). Pruning tables are generated at startup by
// BFS over coordinate projections. Reads MAKEFUN_INPUT_DIR/<id>/cube.txt (Kociemba facelet
// string), writes MAKEFUN_OUTPUT_DIR/<id>/solution.txt (HTM move string).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------- facelet parsing (net: faces U R F D L B, 9 facelets each, row by row) ----------
const FACES = 'URFDLB';
const f9 = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [f9('U', 9), f9('R', 1), f9('F', 3)], [f9('U', 7), f9('F', 1), f9('L', 3)],
  [f9('U', 1), f9('L', 1), f9('B', 3)], [f9('U', 3), f9('B', 1), f9('R', 3)],
  [f9('D', 3), f9('F', 9), f9('R', 7)], [f9('D', 1), f9('L', 9), f9('F', 7)],
  [f9('D', 7), f9('B', 9), f9('L', 7)], [f9('D', 9), f9('R', 9), f9('B', 7)],
];
const EDGE_FACELET = [
  [f9('U', 6), f9('R', 2)], [f9('U', 8), f9('F', 2)], [f9('U', 4), f9('L', 2)], [f9('U', 2), f9('B', 2)],
  [f9('D', 6), f9('R', 8)], [f9('D', 2), f9('F', 8)], [f9('D', 4), f9('L', 8)], [f9('D', 8), f9('B', 8)],
  [f9('F', 6), f9('R', 4)], [f9('F', 4), f9('L', 6)], [f9('B', 6), f9('L', 4)], [f9('B', 4), f9('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
function parseCube(s) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    const c1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const c2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    cp[i] = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === c1 && cc[2] === c2);
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// ---------- cubie moves (corners URF UFL ULB UBR DFR DLF DBL DRB; edges UR UF UL UB DR DF DL DB FR FL BL BR) ----------
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];
function multiply(a, b) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { const j = b.cp[i]; cp[i] = a.cp[j]; co[i] = (a.co[j] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { const j = b.ep[i]; ep[i] = a.ep[j]; eo[i] = (a.eo[j] + b.eo[i]) % 2; }
  return { cp, co, ep, eo };
}
const IDENTITY = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
const MOVES = [];
for (let fc = 0; fc < 6; fc++) {
  let cur = IDENTITY;
  for (let p = 0; p < 3; p++) { cur = multiply(cur, BASIC[fc]); MOVES.push(cur); }
}
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------- coordinates and their move tables ----------
const Cnk = (n, k) => { if (k < 0 || k > n) return 0; let r = 1; for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1); return r; };
const twistOf = (co) => { let t = 0; for (let i = 0; i < 7; i++) t = t * 3 + co[i]; return t; };
const flipOf = (eo) => { let x = 0; for (let i = 0; i < 11; i++) x = x * 2 + eo[i]; return x; };
const sliceOf = (ep) => { let s = 0, k = 0; for (let i = 0; i < 12; i++) if (ep[i] >= 8) { k++; s += Cnk(i, k); } return s; };
const SLICE_GOAL = sliceOf(IDENTITY.ep);
const cornerPermOf = (cp) => { let c = 0; for (let i = 0; i < 8; i++) { let n = 0; for (let j = i + 1; j < 8; j++) if (cp[j] < cp[i]) n++; c = c * (8 - i) + n; } return c; };
const edge8Of = (ep) => { let c = 0; for (let i = 0; i < 8; i++) { let n = 0; for (let j = i + 1; j < 8; j++) if (ep[j] < ep[i]) n++; c = c * (8 - i) + n; } return c; };
const slicePermOf = (ep) => { let c = 0; for (let i = 8; i < 12; i++) { let n = 0; for (let j = i + 1; j < 12; j++) if (ep[j] < ep[i]) n++; c = c * (12 - i) + n; } return c; };
function cubeFromTwist(t) { const co = new Array(8).fill(0); let s = 0; for (let i = 6; i >= 0; i--) { co[i] = t % 3; s += co[i]; t = (t / 3) | 0; } co[7] = (3 - (s % 3)) % 3; return { cp: IDENTITY.cp.slice(), co, ep: IDENTITY.ep.slice(), eo: IDENTITY.eo.slice() }; }
function cubeFromFlip(x) { const eo = new Array(12).fill(0); let s = 0; for (let i = 10; i >= 0; i--) { eo[i] = x % 2; s += eo[i]; x = (x / 2) | 0; } eo[11] = s % 2; return { cp: IDENTITY.cp.slice(), co: IDENTITY.co.slice(), ep: IDENTITY.ep.slice(), eo }; }
function cubeFromSlice(s) {
  const ep = new Array(12).fill(-1);
  let rest = s, k = 4;
  const pos = [];
  for (let i = 11; i >= 0 && k > 0; i--) if (Cnk(i, k) <= rest) { rest -= Cnk(i, k); pos.push(i); k--; }
  pos.reverse();
  const isSlicePos = new Set(pos);
  let se = 8, ue = 0;
  for (let i = 0; i < 12; i++) ep[i] = isSlicePos.has(i) ? se++ : ue++;
  return { cp: IDENTITY.cp.slice(), co: IDENTITY.co.slice(), ep, eo: IDENTITY.eo.slice() };
}
function cubeFromCornerPerm(c) {
  const cp = new Array(8); const pool = [0, 1, 2, 3, 4, 5, 6, 7];
  let x = c; const digits = new Array(8);
  for (let i = 1; i <= 8; i++) { digits[8 - i] = x % i; x = (x / i) | 0; }
  for (let i = 0; i < 8; i++) cp[i] = pool.splice(digits[i], 1)[0];
  return { cp, co: IDENTITY.co.slice(), ep: IDENTITY.ep.slice(), eo: IDENTITY.eo.slice() };
}
function coordMoveTable(size, fromCoord, coordOf) {
  const table = new Int32Array(size * 18);
  for (let c = 0; c < size; c++) {
    const cube = fromCoord(c);
    for (let m = 0; m < 18; m++) table[c * 18 + m] = coordOf(multiply(cube, MOVES[m]));
  }
  return table;
}
const twistMove = coordMoveTable(2187, cubeFromTwist, (c) => twistOf(c.co));
const flipMove = coordMoveTable(2048, cubeFromFlip, (c) => flipOf(c.eo));
const sliceMove = coordMoveTable(495, cubeFromSlice, (c) => sliceOf(c.ep));
const cornerPermMove = coordMoveTable(40320, cubeFromCornerPerm, (c) => cornerPermOf(c.cp));

// ---------- phase-2 (G1) machinery ----------
const G1_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
function unrankPerm(rank, n, base = 0) {
  const pool = Array.from({ length: n }, (_, i) => base + i);
  const digits = new Array(n);
  let x = rank;
  for (let i = 1; i <= n; i++) { digits[n - i] = x % i; x = (x / i) | 0; }
  return digits.map((d) => pool.splice(d, 1)[0]);
}
function applyEp(ep, m) { const mep = MOVES[m].ep; const out = new Array(12); for (let i = 0; i < 12; i++) out[i] = ep[mep[i]]; return out; }
const edge8Move = new Int32Array(40320 * 10);
const slicePermMove = new Int32Array(24 * 10);
for (let r = 0; r < 40320; r++) { const ep = [...unrankPerm(r, 8), 8, 9, 10, 11]; for (let k = 0; k < 10; k++) edge8Move[r * 10 + k] = edge8Of(applyEp(ep, G1_MOVES[k])); }
for (let r = 0; r < 24; r++) { const ep = [0, 1, 2, 3, 4, 5, 6, 7, ...unrankPerm(r, 4, 8)]; for (let k = 0; k < 10; k++) slicePermMove[r * 10 + k] = slicePermOf(applyEp(ep, G1_MOVES[k])); }
const cornerPermMoveG1 = new Int32Array(40320 * 10);
for (let r = 0; r < 40320; r++) for (let k = 0; k < 10; k++) cornerPermMoveG1[r * 10 + k] = cornerPermMove[r * 18 + G1_MOVES[k]];

// ---------- pruning tables (BFS at startup) ----------
function buildPrunePair(sizeA, sizeB, transA, transB, nMoves, startA, startB) {
  const dist = new Uint8Array(sizeA * sizeB).fill(255);
  const queue = new Int32Array(sizeA * sizeB);
  let head = 0, tail = 0;
  const start = startA * sizeB + startB;
  dist[start] = 0;
  queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const a = (cur / sizeB) | 0;
    const b = cur - a * sizeB;
    const d = dist[cur] + 1;
    const aBase = a * nMoves, bBase = b * nMoves;
    for (let k = 0; k < nMoves; k++) {
      const nxt = transA[aBase + k] * sizeB + transB[bBase + k];
      if (dist[nxt] === 255) { dist[nxt] = d; queue[tail++] = nxt; }
    }
  }
  return dist;
}
const pruneTS = buildPrunePair(2187, 495, twistMove, sliceMove, 18, 0, SLICE_GOAL);
const pruneFS = buildPrunePair(2048, 495, flipMove, sliceMove, 18, 0, SLICE_GOAL);
const pruneTF = buildPrunePair(2187, 2048, twistMove, flipMove, 18, 0, 0);
const pruneP2C = buildPrunePair(40320, 24, cornerPermMoveG1, slicePermMove, 10, 0, 0);
const pruneP2E = buildPrunePair(40320, 24, edge8Move, slicePermMove, 10, 0, 0);
const h1 = (tw, fl, sl) => Math.max(pruneTS[tw * 495 + sl], pruneFS[fl * 495 + sl], pruneTF[tw * 2048 + fl]);
const h2 = (pm, e8, sp) => Math.max(pruneP2C[pm * 24 + sp], pruneP2E[e8 * 24 + sp]);

// ---------- search ----------
let nodesUsed = 0;
let nodeCap = Infinity;
let subCap = Infinity;
let attemptNodes = 0;
const tick = () => { if (++nodesUsed > nodeCap) throw new Error('node cap'); };
const tickA = () => { tick(); if (++attemptNodes > subCap) throw new Error('attempt cap'); };

const P2D = 26;
const qPM = new Int32Array(P2D + 1), qE8 = new Int32Array(P2D + 1), qSP = new Int32Array(P2D + 1);
const qPath = new Int8Array(P2D);
function dfs2(g, bound, lastFace) {
  tickA();
  const hh = h2(qPM[g], qE8[g], qSP[g]);
  if (g + hh > bound) return false;
  if (hh === 0) { dfs2.found = g; return true; }
  if (g === bound) return false;
  const pmB = qPM[g] * 10, e8B = qE8[g] * 10, spB = qSP[g] * 10;
  for (let k = 0; k < 10; k++) {
    const m = G1_MOVES[k];
    const fc = (m / 3) | 0;
    if (fc === lastFace) continue;
    if (lastFace >= 3 && fc === lastFace - 3) continue;
    qPM[g + 1] = cornerPermMoveG1[pmB + k];
    qE8[g + 1] = edge8Move[e8B + k];
    qSP[g + 1] = slicePermMove[spB + k];
    qPath[g] = m;
    if (dfs2(g + 1, bound, fc)) return true;
  }
  return false;
}
function phase2(pm, e8, sp, bound, perAttemptCap) {
  subCap = perAttemptCap;
  attemptNodes = 0;
  qPM[0] = pm; qE8[0] = e8; qSP[0] = sp;
  try {
    for (let b = h2(pm, e8, sp); b <= bound; b++) if (dfs2(0, b, -1)) return Array.from(qPath.slice(0, dfs2.found));
  } catch (e) {
    if (e.message === 'node cap') throw e;
    return null;
  }
  return null;
}

const D = 20;
const aCP = [], aCO = [], aEP = [], aEO = [];
for (let d = 0; d <= D; d++) { aCP.push(new Int8Array(8)); aCO.push(new Int8Array(8)); aEP.push(new Int8Array(12)); aEO.push(new Int8Array(12)); }
const aTW = new Int32Array(D + 1), aFL = new Int32Array(D + 1), aSL = new Int32Array(D + 1), aPM = new Int32Array(D + 1);
const aPath = new Int8Array(D);
function applyLevel(g, m) {
  const mv = MOVES[m];
  const cp = aCP[g], co = aCO[g], ep = aEP[g], eo = aEO[g];
  const ncp = aCP[g + 1], nco = aCO[g + 1], nep = aEP[g + 1], neo = aEO[g + 1];
  const mcp = mv.cp, mco = mv.co, mep = mv.ep, meo = mv.eo;
  for (let i = 0; i < 8; i++) { const j = mcp[i]; ncp[i] = cp[j]; const s = co[j] + mco[i]; nco[i] = s < 3 ? s : s - 3; }
  for (let i = 0; i < 12; i++) { const j = mep[i]; nep[i] = ep[j]; neo[i] = eo[j] ^ meo[i]; }
  aTW[g + 1] = twistMove[aTW[g] * 18 + m];
  aFL[g + 1] = flipMove[aFL[g] * 18 + m];
  aSL[g + 1] = sliceMove[aSL[g] * 18 + m];
  aPM[g + 1] = cornerPermMove[aPM[g] * 18 + m];
}
function setRoot(cube) {
  aCP[0].set(cube.cp); aCO[0].set(cube.co); aEP[0].set(cube.ep); aEO[0].set(cube.eo);
  aTW[0] = twistOf(cube.co); aFL[0] = flipOf(cube.eo); aSL[0] = sliceOf(cube.ep); aPM[0] = cornerPermOf(cube.cp);
}
const inG1At = (g) => aTW[g] === 0 && aFL[g] === 0 && aSL[g] === SLICE_GOAL;
function collectEndpoints(d1, seen, out) {
  const dfs = (g, lastFace) => {
    tick();
    if (out.length >= 20000) return;
    if (g + h1(aTW[g], aFL[g], aSL[g]) > d1) return;
    if (g === d1) {
      if (!inG1At(g)) return;
      const pm = aPM[g], e8 = edge8Of(aEP[g]), sp = slicePermOf(aEP[g]);
      const key = pm * 1000000 + e8 * 25 + sp;
      if (seen.has(key)) return;
      seen.add(key);
      out.push({
        d1, pm, e8, sp, lb: h2(pm, e8, sp),
        path: Array.from(aPath.slice(0, d1)),
        state: { cp: Array.from(aCP[g]), co: Array.from(aCO[g]), ep: Array.from(aEP[g]), eo: Array.from(aEO[g]) },
      });
      return;
    }
    for (let m = 0; m < 18; m++) {
      const fc = (m / 3) | 0;
      if (fc === lastFace) continue;
      if (lastFace >= 3 && fc === lastFace - 3) continue;
      applyLevel(g, m);
      aPath[g] = m;
      dfs(g + 1, fc);
    }
  };
  dfs(0, -1);
}
let incumbent = null;
function tailDfs(g, base, maxTail, lastFace) {
  const t = g - base;
  const used = incumbent.prefixLen + t;
  if (inG1At(g)) {
    const pm = aPM[g], e8 = edge8Of(aEP[g]), sp = slicePermOf(aEP[g]);
    const room = incumbent.total - 1 - used;
    if (room >= 0 && h2(pm, e8, sp) <= room) {
      const tail = phase2(pm, e8, sp, room, 400000);
      if (tail) {
        incumbent = { prefixLen: incumbent.prefixLen, total: used + tail.length, moves: [...incumbent.prefixMoves, ...Array.from(aPath.slice(base, g)), ...tail] };
        return true;
      }
    }
  }
  if (t === maxTail) return false;
  if (used + h1(aTW[g], aFL[g], aSL[g]) >= incumbent.total) return false;
  for (let m = 0; m < 18; m++) {
    const fc = (m / 3) | 0;
    if (fc === lastFace) continue;
    if (lastFace >= 3 && fc === lastFace - 3) continue;
    applyLevel(g, m);
    aPath[g] = m;
    if (tailDfs(g + 1, base, maxTail, fc)) return true;
  }
  return false;
}
function loadState(state) {
  aCP[0].set(state.cp); aCO[0].set(state.co); aEP[0].set(state.ep); aEO[0].set(state.eo);
  aTW[0] = twistOf(state.co); aFL[0] = flipOf(state.eo); aSL[0] = sliceOf(state.ep); aPM[0] = cornerPermOf(state.cp);
}
function solveOne(cube, cap) {
  const startNodes = nodesUsed;
  nodeCap = startNodes + cap;
  setRoot(cube);
  const seen = new Set();
  let best = null;
  let d1 = h1(aTW[0], aFL[0], aSL[0]);
  try {
    for (; d1 <= 14; d1++) {
      setRoot(cube);
      const batch = [];
      collectEndpoints(d1, seen, batch);
      batch.sort((x, y) => (x.d1 + x.lb) - (y.d1 + y.lb));
      for (const ep of batch) {
        const target = best ? best.length - 1 : 22;
        if (ep.d1 + ep.lb > target) continue;
        const tail = phase2(ep.pm, ep.e8, ep.sp, target - ep.d1, 1500000);
        if (tail) best = [...ep.path, ...tail];
        if (best && best.length <= 16) return { moves: best, nodes: nodesUsed - startNodes };
      }
      if (best && best.length > 17) {
        for (const ep of batch.slice(0, 10)) {
          if (ep.d1 + ep.lb >= best.length) continue;
          loadState(ep.state);
          const savedInc = incumbent;
          incumbent = { prefixLen: ep.d1, total: best.length, prefixMoves: ep.path, moves: null };
          const improved = tailDfs(0, 0, 3, ep.path.length ? (ep.path[ep.path.length - 1] / 3 | 0) : -1);
          if (improved && incumbent.moves) best = incumbent.moves;
          incumbent = savedInc;
          if (best.length <= 16) return { moves: best, nodes: nodesUsed - startNodes };
        }
      }
      if (best && d1 >= 12) break;
    }
  } catch (e) {
    if (e.message !== 'node cap') throw e;
  }
  if (!best) throw new Error('no solution');
  return { moves: best, nodes: nodesUsed - startNodes };
}
function invertCube(cube) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) cp[cube.cp[i]] = i;
  for (let i = 0; i < 8; i++) co[i] = (3 - cube.co[cp[i]]) % 3;
  for (let i = 0; i < 12; i++) ep[cube.ep[i]] = i;
  for (let i = 0; i < 12; i++) eo[i] = cube.eo[ep[i]];
  return { cp, co, ep, eo };
}
const INV_POWER = [2, 1, 0];
function invertSolution(moves) {
  const out = [];
  for (let i = moves.length - 1; i >= 0; i--) { const m = moves[i]; out.push(((m / 3) | 0) * 3 + INV_POWER[m % 3]); }
  return out;
}
function solveCube(cube, budget) {
  let best = null;
  let used = 0;
  try { const r = solveOne(cube, Math.floor(budget * 0.55)); best = r.moves; used = r.nodes; } catch { /* inverse may still work */ }
  if (!best || best.length > 16) {
    try {
      const r = solveOne(invertCube(cube), budget - used);
      const inv = invertSolution(r.moves);
      if (!best || inv.length < best.length) best = inv;
    } catch { /* keep best */ }
  }
  if (!best) throw new Error('no solution');
  return best;
}
/** Guaranteed fallback: plain two-phase (first endpoint, uncapped phase-2). Always terminates. */
function fallbackSolve(cube) {
  nodeCap = Infinity;
  setRoot(cube);
  const seen = new Set();
  for (let d1 = h1(aTW[0], aFL[0], aSL[0]); d1 <= 16; d1++) {
    setRoot(cube);
    const batch = [];
    collectEndpoints(d1, seen, batch);
    if (batch.length) {
      const ep = batch[0];
      const tail = phase2(ep.pm, ep.e8, ep.sp, 24, Infinity);
      if (tail) return [...ep.path, ...tail];
    }
  }
  return [];
}

// ---------- three-axis frames (rotations derived + verified in axis.mjs) ----------
const PA = [42,39,36,43,40,37,44,41,38,6,3,0,7,4,1,8,5,2,24,21,18,25,22,19,26,23,20,15,12,9,16,13,10,17,14,11,33,30,27,34,31,28,35,32,29,47,50,53,46,49,52,45,48,51];
const PB = [53,52,51,50,49,48,47,46,45,11,14,17,10,13,16,9,12,15,0,1,2,3,4,5,6,7,8,18,19,20,21,22,23,24,25,26,42,39,36,43,40,37,44,41,38,35,34,33,32,31,30,29,28,27];
const RNA = 'RDFLUB';
const RNB = 'FRDBLU';
const INV_MPA = [12,13,14,0,1,2,6,7,8,3,4,5,9,10,11,15,16,17];
const INV_MPB = [15,16,17,3,4,5,0,1,2,6,7,8,12,13,14,9,10,11];
function rotateString(s, P, RN) {
  const out = new Array(54);
  for (let j = 0; j < 54; j++) out[j] = RN[FACES.indexOf(s[P[j]])];
  return out.join('');
}
let lastTier2 = 0;
function solveTier1(s, mainBudget) {
  return solveCube(parseCube(s), mainBudget);
}
function solveTier2(s, best, reserveBudget) {
  lastTier2 = 0;
  let tier2Mark = -1;
  if ((!best || best.length >= 19) && reserveBudget > 0) {
    tier2Mark = nodesUsed;
    const frames = [
      { cube: parseCube(rotateString(s, PA, RNA)), inv: INV_MPA },
      { cube: parseCube(rotateString(s, PB, RNB)), inv: INV_MPB },
    ];
    const plan = [
      { f: 0, flip: false, share: 0.5 }, { f: 1, flip: true, share: 0.5 },
    ];
    for (const p of plan) {
      if (best && best.length <= 17) break;
      const sub = Math.max(600000, Math.floor(reserveBudget * p.share));
      try {
        const fr = frames[p.f];
        const r = solveOne(p.flip ? invertCube(fr.cube) : fr.cube, sub);
        let cand = p.flip ? invertSolution(r.moves) : r.moves;
        if (fr.inv) cand = cand.map((m) => fr.inv[m]);
        if (!best || cand.length < best.length) best = cand;
      } catch { /* pass failed */ }
    }
  }
  if (tier2Mark >= 0) lastTier2 = nodesUsed - tier2Mark;
  if (!best) throw new Error('no solution');
  return best;
}



// ---------- main ----------
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const ids = readdirSync(I).sort();
let pool = 140000000; // global node budget across all cubes (deterministic work bound)
let rpool = 30000000; // planning pool for the rotated-frame passes on hard cubes
const jobs = [];
for (let idx = 0; idx < ids.length; idx++) {
  const id = ids[idx];
  const s = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const left = ids.length - idx;
  const budget = Math.max(8000000, Math.min(36000000, Math.floor((pool / left) * 1.6)));
  const before = nodesUsed;
  let sol = null;
  try { sol = solveTier1(s, budget); } catch { sol = null; }
  pool -= (nodesUsed - before);
  if (pool < 0) pool = 0;
  jobs.push({ id, s, sol });
}
const needy = jobs.filter((j) => !j.sol || j.sol.length >= 19)
  .sort((x, y) => (y.sol ? y.sol.length : 99) - (x.sol ? x.sol.length : 99));
for (const j of needy) {
  if (nodesUsed >= 152000000) break;
  const reserve = Math.max(0, Math.min(3000000, rpool));
  const before = nodesUsed;
  try { j.sol = solveTier2(j.s, j.sol, reserve); } catch { /* keep tier-1 result */ }
  rpool -= (nodesUsed - before);
  if (rpool < 0) rpool = 0;
}
for (const j of jobs) {
  let sol = j.sol;
  if (!sol) sol = fallbackSolve(parseCube(j.s));
  mkdirSync(join(O, j.id), { recursive: true });
  writeFileSync(join(O, j.id, 'solution.txt'), sol.map(moveName).join(' ') + '\n');
}
