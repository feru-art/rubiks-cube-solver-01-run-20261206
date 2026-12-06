// Deterministic two-phase Rubik's Cube solver.
// Reads /input/i001..i010/cube.txt (54 facelets, Kociemba order U,R,F,D,L,B)
// and writes /output/<id>/solution.txt with a half-turn-metric move string.
// Search budgets are node counts, never wall-clock, so two runs agree byte for byte.

import { readFileSync, writeFileSync, mkdirSync, existsSync } from "node:fs";
import { join } from "node:path";

const CONFIG = {
  baseNodes: 1500000,
  extraDepth: 6,
  improveNodes: 1500000,
  improveThreshold: 20,
  improveExtra: 5,
  deepNodes: 3000000,
  totalCap: 52000000,
};

// ---------- cube geometry (derived from coordinates, no copied tables) ----------

const FACES = ["U", "R", "F", "D", "L", "B"]; // facelet string order

const CPOS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
]; // URF UFL ULB UBR DFR DLF DBL DRB
const EPOS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
]; // UR UF UL UB DR DF DL DB FR FL BL BR

function posKey(p) { return (p[0] + 1) + 3 * (p[1] + 1) + 9 * (p[2] + 1); }
const cornerIndex = new Map(CPOS.map((p, i) => [posKey(p), i]));
const edgeIndex = new Map(EPOS.map((p, i) => [posKey(p), i]));

function stickerPos(face, idx) {
  const r = (idx / 3) | 0, c = idx % 3;
  if (face === 0) return [c - 1, 1, r - 1];       // U: B at top, F at bottom
  if (face === 1) return [1, 1 - r, 1 - c];       // R: F at left, B at right
  if (face === 2) return [c - 1, 1 - r, 1];       // F
  if (face === 3) return [c - 1, -1, 1 - r];      // D: F at top
  if (face === 4) return [-1, 1 - r, c - 1];      // L: B at left, F at right
  return [1 - c, 1 - r, -1];                      // B: R at left, L at right
}
function stickerNormal(face) {
  return [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]][face];
}

function cornerOrder(p) {
  const yd = [0, p[1], 0], xd = [p[0], 0, 0], zd = [0, 0, p[2]];
  // one handedness for every corner so twist deltas stay consistent
  return p[0] * p[1] * p[2] < 0 ? [yd, xd, zd] : [yd, zd, xd];
}
function vecEq(a, b) { return a[0] === b[0] && a[1] === b[1] && a[2] === b[2]; }

function rotVec(v, face) {
  const x = v[0], y = v[1], z = v[2];
  if (face === 0) return [-z, y, x];   // U
  if (face === 3) return [z, y, -x];   // D
  if (face === 1) return [x, z, -y];   // R
  if (face === 4) return [x, -z, y];   // L
  if (face === 2) return [y, -x, z];   // F
  return [-y, x, z];                   // B
}
function inLayer(p, face) {
  if (face === 0) return p[1] === 1;
  if (face === 3) return p[1] === -1;
  if (face === 1) return p[0] === 1;
  if (face === 4) return p[0] === -1;
  if (face === 2) return p[2] === 1;
  return p[2] === -1;
}
function rotPos(p, face, power) {
  let v = p;
  if (inLayer(p, face)) for (let i = 0; i < power; i++) v = rotVec(v, face);
  return v;
}
function rotNormalAt(n, face, power, pos) {
  let v = n;
  if (inLayer(pos, face)) for (let i = 0; i < power; i++) v = rotVec(v, face);
  return v;
}

// 18 moves: index = face*3 + (power-1), power 3 is the counter-clockwise turn.
const MOVES = [];
for (let face = 0; face < 6; face++) {
  for (let power = 1; power <= 3; power++) {
    const cPerm = [], cDelta = [], ePerm = [], eDelta = [];
    for (let i = 0; i < 8; i++) {
      const p = CPOS[i];
      const dest = cornerIndex.get(posKey(rotPos(p, face, power)));
      cPerm.push(dest);
      const n1 = rotNormalAt(cornerOrder(p)[0], face, power, p);
      const ord = cornerOrder(CPOS[dest]);
      cDelta.push(ord.findIndex((d) => vecEq(d, n1)));
    }
    for (let i = 0; i < 12; i++) {
      const p = EPOS[i];
      const dest = edgeIndex.get(posKey(rotPos(p, face, power)));
      ePerm.push(dest);
      const pd = p[1] !== 0 ? [0, p[1], 0] : [0, 0, p[2]];
      const n1 = rotNormalAt(pd, face, power, p);
      const axis = EPOS[dest][1] !== 0 ? 1 : 2;
      eDelta.push(n1[axis] !== 0 ? 0 : 1);
    }
    MOVES.push({
      face, power,
      name: FACES[face] + (power === 2 ? "2" : power === 3 ? "'" : ""),
      cPerm, cDelta, ePerm, eDelta,
      inv: face * 3 + (power === 2 ? 1 : power === 1 ? 2 : 0),
    });
  }
}
const MOVE_ORDER = [0, 1, 2, 9, 10, 11, 3, 4, 5, 12, 13, 14, 6, 7, 8, 15, 16, 17];
const PHASE2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U,D any; R2 L2 F2 B2
const MOVE_FACE = MOVES.map((mv) => mv.face);
// Moves allowed after a previous face: never the same face twice, and within
// one axis the faces stay in increasing order (opposite faces commute).
function allowedAfter(prevFace, pool) {
  return pool.filter((m) => {
    const f = MOVE_FACE[m];
    if (f === prevFace) return false;
    if (prevFace >= 0 && f % 3 === prevFace % 3 && f < prevFace) return false;
    return true;
  });
}
const ALLOWED1V = [];
{
  const orders = [
    MOVE_ORDER,
    [4, 5, 3, 13, 14, 12, 7, 8, 6, 16, 17, 15, 1, 2, 0, 10, 11, 9],
    [8, 7, 6, 17, 16, 15, 2, 1, 0, 11, 10, 9, 5, 4, 3, 14, 13, 12],
    [15, 16, 17, 6, 7, 8, 12, 13, 14, 3, 4, 5, 9, 10, 11, 0, 1, 2],
    [10, 9, 11, 1, 0, 2, 16, 15, 17, 7, 6, 8, 13, 12, 14, 4, 3, 5],
  ];
  for (const order of orders) {
    const per = [];
    for (let pf = -1; pf < 6; pf++) per[pf + 1] = allowedAfter(pf, order);
    ALLOWED1V.push(per);
  }
}
const ALLOWED2 = [];
for (let pf = -1; pf < 6; pf++) {
  ALLOWED2[pf + 1] = allowedAfter(pf, PHASE2_MOVES).map((m) => PHASE2_MOVES.indexOf(m));
}

const tmpCp = new Int8Array(8), tmpCo = new Int8Array(8);
const tmpEp = new Int8Array(12), tmpEo = new Int8Array(12);
function applyMove(st, m) {
  const mv = MOVES[m];
  tmpCp.set(st.cp); tmpCo.set(st.co); tmpEp.set(st.ep); tmpEo.set(st.eo);
  for (let i = 0; i < 8; i++) {
    st.cp[mv.cPerm[i]] = tmpCp[i];
    st.co[mv.cPerm[i]] = (tmpCo[i] + mv.cDelta[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    st.ep[mv.ePerm[i]] = tmpEp[i];
    st.eo[mv.ePerm[i]] = tmpEo[i] ^ mv.eDelta[i];
  }
}
function isSolved(st) {
  for (let i = 0; i < 8; i++) if (st.cp[i] !== i || st.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (st.ep[i] !== i || st.eo[i] !== 0) return false;
  return true;
}

// ---------- facelet string -> cubie state ----------

function homeColors(p) {
  const cs = [];
  if (p[0] !== 0) cs.push(p[0] > 0 ? "R" : "L");
  if (p[1] !== 0) cs.push(p[1] > 0 ? "U" : "D");
  if (p[2] !== 0) cs.push(p[2] > 0 ? "F" : "B");
  return cs;
}
const cornerByColors = new Map(CPOS.map((p, i) => [homeColors(p).sort().join(""), i]));
const edgeByColors = new Map(EPOS.map((p, i) => [homeColors(p).sort().join(""), i]));

function parseCube(s) {
  if (typeof s !== "string" || s.length < 54) return null;
  const atPos = new Map();
  for (let face = 0; face < 6; face++) {
    for (let idx = 0; idx < 9; idx++) {
      const ch = s[face * 9 + idx];
      if (!"URFDLB".includes(ch)) return null;
      const k = posKey(stickerPos(face, idx));
      if (!atPos.has(k)) atPos.set(k, []);
      atPos.get(k).push({ color: ch, normal: stickerNormal(face) });
    }
  }
  const cp = new Int8Array(8), co = new Int8Array(8);
  const ep = new Int8Array(12), eo = new Int8Array(12);
  for (let i = 0; i < 8; i++) {
    const st = atPos.get(posKey(CPOS[i]));
    if (!st || st.length !== 3) return null;
    const cubie = cornerByColors.get(st.map((x) => x.color).sort().join(""));
    if (cubie === undefined) return null;
    cp[i] = cubie;
    const primary = st.find((x) => x.color === "U" || x.color === "D");
    co[i] = cornerOrder(CPOS[i]).findIndex((d) => vecEq(d, primary.normal));
  }
  for (let i = 0; i < 12; i++) {
    const st = atPos.get(posKey(EPOS[i]));
    if (!st || st.length !== 2) return null;
    const cubie = edgeByColors.get(st.map((x) => x.color).sort().join(""));
    if (cubie === undefined) return null;
    ep[i] = cubie;
    const home = EPOS[cubie];
    const primary = home[1] !== 0
      ? st.find((x) => x.color === "U" || x.color === "D")
      : st.find((x) => x.color === "F" || x.color === "B");
    const axis = EPOS[i][1] !== 0 ? 1 : 2;
    eo[i] = primary.normal[axis] !== 0 ? 0 : 1;
  }
  // validity: permutations, orientation sums, parity agreement
  const seenC = new Set(cp), seenE = new Set(ep);
  if (seenC.size !== 8 || seenE.size !== 12) return null;
  let coSum = 0, eoSum = 0;
  for (let i = 0; i < 8; i++) coSum += co[i];
  for (let i = 0; i < 12; i++) eoSum += eo[i];
  if (coSum % 3 !== 0 || eoSum % 2 !== 0) return null;
  const parity = (p) => {
    let inv = 0;
    for (let i = 0; i < p.length; i++) for (let j = i + 1; j < p.length; j++) if (p[j] < p[i]) inv++;
    return inv % 2;
  };
  if (parity(cp) !== parity(ep)) return null;
  return { cp, co, ep, eo };
}

// ---------- coordinates and tables ----------

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];
const POW3 = [1, 3, 9, 27, 81, 243, 729, 2187];
const POP = new Uint8Array(256);
for (let i = 1; i < 256; i++) POP[i] = POP[i >> 1] + (i & 1);

function permRank(p, n) {
  let rank = 0, used = 0;
  for (let i = 0; i < n; i++) {
    const v = p[i];
    const smaller = v - POP[used & ((1 << v) - 1)];
    rank += smaller * FACT[n - 1 - i];
    used |= 1 << v;
  }
  return rank;
}
function permUnrank(rank, n, out) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const d = (rank / f) | 0;
    rank -= d * f;
    out[i] = avail.splice(d, 1)[0];
  }
}

function encodeTwist(co) {
  let t = 0;
  for (let i = 0; i < 7; i++) t += co[i] * POW3[i];
  return t;
}
function encodeFlip(eo) {
  let f = 0;
  for (let i = 0; i < 11; i++) f |= eo[i] << i;
  return f;
}

let twistMove, flipMove, sliceMove, cornerMove, edgeMove, slicePermMove;
let distST, distSF, distCS, distES;
let p2table; // exact phase-2 distances within radius 6 of solved: key -> distance
const P2_RADIUS = 7;
function p2key(c, e, s) { return (c * 40320 + e) * 24 + s; }
const SLICE_GOAL_MASK = (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11);
let SLICE_GOAL = 0;

function buildTables() {
  // slice combination ranks
  const maskRank = new Int16Array(4096).fill(-1);
  const sliceMask = new Int16Array(495);
  const C = (n, k) => (n < k || k < 0 ? 0 : FACT[n] / (FACT[k] * FACT[n - k]));
  for (let mask = 0; mask < 4096; mask++) {
    if (POP[mask & 255] + POP[mask >> 8] !== 4) continue;
    const ps = [];
    for (let i = 0; i < 12; i++) if (mask & (1 << i)) ps.push(i);
    const rank = C(ps[3], 4) + C(ps[2], 3) + C(ps[1], 2) + C(ps[0], 1);
    maskRank[mask] = rank;
    sliceMask[rank] = mask;
  }
  SLICE_GOAL = maskRank[SLICE_GOAL_MASK];

  twistMove = new Int16Array(2187 * 18);
  const co = new Int8Array(8), nco = new Int8Array(8);
  for (let t = 0; t < 2187; t++) {
    let sum = 0;
    for (let i = 0; i < 7; i++) { co[i] = ((t / POW3[i]) | 0) % 3; sum += co[i]; }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      for (let i = 0; i < 8; i++) nco[mv.cPerm[i]] = (co[i] + mv.cDelta[i]) % 3;
      twistMove[t * 18 + m] = encodeTwist(nco);
    }
  }

  flipMove = new Int16Array(2048 * 18);
  const eo = new Int8Array(12), neo = new Int8Array(12);
  for (let f = 0; f < 2048; f++) {
    for (let i = 0; i < 11; i++) eo[i] = (f >> i) & 1;
    eo[11] = (POP[f & 255] + POP[f >> 8]) % 2;
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      for (let i = 0; i < 12; i++) neo[mv.ePerm[i]] = eo[i] ^ mv.eDelta[i];
      flipMove[f * 18 + m] = encodeFlip(neo);
    }
  }

  sliceMove = new Int16Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    const mask = sliceMask[s];
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      let nm = 0;
      for (let i = 0; i < 12; i++) if (mask & (1 << i)) nm |= 1 << mv.ePerm[i];
      sliceMove[s * 18 + m] = maskRank[nm];
    }
  }

  cornerMove = new Int32Array(40320 * 10);
  edgeMove = new Int32Array(40320 * 10);
  const perm = new Int8Array(8), nperm = new Int8Array(8);
  for (let r = 0; r < 40320; r++) {
    permUnrank(r, 8, perm);
    for (let mi = 0; mi < 10; mi++) {
      const mv = MOVES[PHASE2_MOVES[mi]];
      for (let i = 0; i < 8; i++) nperm[mv.cPerm[i]] = perm[i];
      cornerMove[r * 10 + mi] = permRank(nperm, 8);
      for (let i = 0; i < 8; i++) nperm[mv.ePerm[i]] = perm[i];
      edgeMove[r * 10 + mi] = permRank(nperm, 8);
    }
  }

  slicePermMove = new Int16Array(24 * 10);
  const sp = new Int8Array(4), nsp = new Int8Array(4);
  for (let r = 0; r < 24; r++) {
    permUnrank(r, 4, sp);
    for (let mi = 0; mi < 10; mi++) {
      const mv = MOVES[PHASE2_MOVES[mi]];
      for (let i = 0; i < 4; i++) nsp[mv.ePerm[i + 8] - 8] = sp[i];
      slicePermMove[r * 10 + mi] = permRank(nsp, 4);
    }
  }

  distST = bfsPair(495, 2187, sliceMove, twistMove, SLICE_GOAL, 0, 18);
  distSF = bfsPair(495, 2048, sliceMove, flipMove, SLICE_GOAL, 0, 18);
  distCS = bfsPair(40320, 24, cornerMove, slicePermMove, 0, 0, 10);
  distES = bfsPair(40320, 24, edgeMove, slicePermMove, 0, 0, 10);

  // Exact phase-2 ball around solved: BFS out from (0,0,0) storing exact
  // distances; solving paths are reconstructed by descending the table.
  p2table = new Map();
  p2table.set(0, 0);
  let frontier = [[0, 0, 0]];
  for (let d = 1; d <= P2_RADIUS; d++) {
    const next = [];
    for (const [c, e, s] of frontier) {
      for (let mi = 0; mi < 10; mi++) {
        const nc = cornerMove[c * 10 + mi];
        const ne = edgeMove[e * 10 + mi];
        const ns = slicePermMove[s * 10 + mi];
        const k = p2key(nc, ne, ns);
        if (p2table.has(k)) continue;
        p2table.set(k, d);
        next.push([nc, ne, ns]);
      }
    }
    frontier = next;
    if (process.argv.includes("--debug")) console.error(`p2table radius=${d} size=${p2table.size}`);
  }
}

function p2path(c, e, s) {
  const path = [];
  let d = p2table.get(p2key(c, e, s));
  while (d > 0) {
    for (let mi = 0; mi < 10; mi++) {
      const nc = cornerMove[c * 10 + mi];
      const ne = edgeMove[e * 10 + mi];
      const ns = slicePermMove[s * 10 + mi];
      if (p2table.get(p2key(nc, ne, ns)) === d - 1) {
        path.push(PHASE2_MOVES[mi]);
        c = nc; e = ne; s = ns; d--;
        break;
      }
    }
  }
  return path;
}

function bfsPair(nA, nB, moveA, moveB, startA, startB, nMoves) {
  const dist = new Int16Array(nA * nB).fill(-1);
  const queue = new Int32Array(nA * nB);
  let head = 0, tail = 0;
  const start = startA * nB + startB;
  dist[start] = 0;
  queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const a = (cur / nB) | 0, b = cur % nB;
    const d = dist[cur] + 1;
    for (let m = 0; m < nMoves; m++) {
      const nxt = moveA[a * nMoves + m] * nB + moveB[b * nMoves + m];
      if (dist[nxt] === -1) { dist[nxt] = d; queue[tail++] = nxt; }
    }
  }
  return dist;
}

// ---------- two-phase search ----------

// Candidate buffers are shared across solve calls: search is sequential,
// so one set of per-depth buffers serves every cube and variant.
const CAND1 = [];
const CAND2 = [];
for (let d = 0; d < 128; d++) {
  CAND1.push({ m: new Int16Array(18), ch: new Int16Array(18), nt: new Int16Array(18), nf: new Int16Array(18), ns: new Int16Array(18), cnt: new Int16Array(32), ord: new Int16Array(18) });
  CAND2.push({ mi: new Int16Array(10), ch: new Int16Array(10), nc: new Int32Array(10), ne: new Int32Array(10), ns: new Int16Array(10), cnt: new Int16Array(32), ord: new Int16Array(10) });
}

// Phase-2 cache lives inside each solve call: a cached path is the first
// path found under one depth bound, not necessarily the shortest, so
// reusing it under a different bound can return a longer path than a
// fresh search would find.

// Merge same-face neighbours (including across an opposite-face move,
// which commutes) until no merge applies. Preserves the cube state.
function simplifyMoves(sol) {
  let a = sol.slice();
  let changed = true;
  while (changed) {
    changed = false;
    for (let i = 0; i < a.length; i++) {
      const f = MOVE_FACE[a[i]];
      if (i + 1 < a.length && MOVE_FACE[a[i + 1]] === f) {
        const p = (MOVES[a[i]].power + MOVES[a[i + 1]].power) % 4;
        const rep = p === 0 ? [] : [f * 3 + (p - 1)];
        a = a.slice(0, i).concat(rep, a.slice(i + 2));
        changed = true;
        break;
      }
      if (i + 2 < a.length && MOVE_FACE[a[i + 2]] === f && MOVE_FACE[a[i + 1]] === (f + 3) % 6) {
        const p = (MOVES[a[i]].power + MOVES[a[i + 2]].power) % 4;
        const rep = p === 0 ? [a[i + 1]] : [f * 3 + (p - 1), a[i + 1]];
        a = a.slice(0, i).concat(rep, a.slice(i + 3));
        changed = true;
        break;
      }
    }
  }
  return a;
}

function solveCube(st0, budget, extraDepth, initBestLen, initSol, variant) {
  const allowed1 = ALLOWED1V[variant || 0];
  const st = {
    cp: Int8Array.from(st0.cp), co: Int8Array.from(st0.co),
    ep: Int8Array.from(st0.ep), eo: Int8Array.from(st0.eo),
  };
  let bestLen = initBestLen;
  let bestSol = initSol ? initSol.slice() : null;
  let nodes = 0;
  let nodes1 = 0, nodes2 = 0;
  let endpoints = 0;
  let aborted = false;

  const twist0 = encodeTwist(st.co);
  const flip0 = encodeFlip(st.eo);
  let sliceMask0 = 0;
  for (let i = 0; i < 12; i++) if (st.ep[i] >= 8) sliceMask0 |= 1 << i;
  // slice coordinate of the start state
  let slice0 = -1;
  {
    const ps = [];
    for (let i = 0; i < 12; i++) if (sliceMask0 & (1 << i)) ps.push(i);
    const C = (n, k) => (n < k ? 0 : FACT[n] / (FACT[k] * FACT[n - k]));
    slice0 = C(ps[3], 4) + C(ps[2], 3) + C(ps[1], 2) + C(ps[0], 1);
  }

  const cand1 = CAND1;
  const cand2 = CAND2;
  const p2cache = new Map();
  function phase2(stEnd, maxD2) {
    const c0 = permRank(stEnd.cp, 8);
    const e0 = permRank(stEnd.ep, 8);
    const sp = [stEnd.ep[8] - 8, stEnd.ep[9] - 8, stEnd.ep[10] - 8, stEnd.ep[11] - 8];
    const s0 = permRank(sp, 4);
    const key = (c0 * 40320 + e0) * 24 + s0;
    const hit = p2cache.get(key);
    if (hit) {
      if (hit.path && hit.path.length <= maxD2) return hit.path;
      if (!hit.path && hit.lower > maxD2) return null;
    }
    const exact = p2table.get(key);
    if (exact !== undefined) {
      if (exact <= maxD2) return p2path(c0, e0, s0);
      p2cache.set(key, { lower: exact });
      return null;
    }
    const h2 = Math.max(distCS[c0 * 24 + s0], distES[e0 * 24 + s0], hit && hit.lower ? hit.lower : 0);
    if (h2 > maxD2) { p2cache.set(key, { lower: h2 }); return null; }
    const p2 = [];
    const seen2 = new Set();
    function dfs2(c, e, s, depthLeft, prevFace) {
      if (aborted) return false;
      nodes2++;
      if (++nodes > budget) { aborted = true; return false; }
      if (c === 0 && e === 0 && s === 0) return true;
      if (depthLeft === 0) return false;
      if (depthLeft <= P2_RADIUS) {
        const exact = p2table.get(p2key(c, e, s));
        if (exact === undefined || exact > depthLeft) return false;
        for (const m of p2path(c, e, s)) p2.push(m);
        return true;
      }
      const h = Math.max(distCS[c * 24 + s], distES[e * 24 + s]);
      if (h > depthLeft) return false;
      const sk = (p2key(c, e, s) * 128 + depthLeft) * 8 + (prevFace + 1);
      if (seen2.has(sk)) return false;
      seen2.add(sk);
      const buf = cand2[p2.length];
      let n = 0, maxCh = 0;
      for (let w = 0; w < 32; w++) buf.cnt[w] = 0;
      for (const mi of ALLOWED2[prevFace + 1]) {
        const nc = cornerMove[c * 10 + mi];
        const ne = edgeMove[e * 10 + mi];
        const ns = slicePermMove[s * 10 + mi];
        const ch = Math.max(distCS[nc * 24 + ns], distES[ne * 24 + ns]);
        if (ch <= depthLeft - 1) {
          buf.mi[n] = mi; buf.ch[n] = ch; buf.nc[n] = nc; buf.ne[n] = ne; buf.ns[n] = ns;
          buf.cnt[ch]++;
          if (ch > maxCh) maxCh = ch;
          n++;
        }
      }
      let sum = 0;
      for (let w = 0; w <= maxCh; w++) { const cc = buf.cnt[w]; buf.cnt[w] = sum; sum += cc; }
      for (let i = 0; i < n; i++) buf.ord[buf.cnt[buf.ch[i]]++] = i;
      for (let k = 0; k < n; k++) {
        const i = buf.ord[k];
        const mi = buf.mi[i];
        p2.push(PHASE2_MOVES[mi]);
        if (dfs2(buf.nc[i], buf.ne[i], buf.ns[i], depthLeft - 1, MOVE_FACE[PHASE2_MOVES[mi]])) return true;
        p2.pop();
        if (aborted) return false;
      }
      return false;
    }
    p2.length = 0;
    if (dfs2(c0, e0, s0, maxD2, -1)) {
      const found = p2.slice();
      const prev = p2cache.get(key);
      if (!prev || !prev.path || found.length < prev.path.length) p2cache.set(key, { path: found });
      return found;
    }
    if (aborted) return null;
    p2cache.set(key, { lower: maxD2 + 1 });
    return null;
  }

  const path = [];
  let targetDepth = 0;
  // Endpoints at the current phase-1 depth are collected first, then tried
  // in order of their phase-2 lower bound, so the best total drops early
  // and prunes the remaining phase-2 searches.
  const pending = [];
  function collectEndpoint() {
    const stEnd = {
      cp: Int8Array.from(st0.cp), co: Int8Array.from(st0.co),
      ep: Int8Array.from(st0.ep), eo: Int8Array.from(st0.eo),
    };
    for (const m of path) applyMove(stEnd, m);
    const c0 = permRank(stEnd.cp, 8);
    const e0 = permRank(stEnd.ep, 8);
    const sp = [stEnd.ep[8] - 8, stEnd.ep[9] - 8, stEnd.ep[10] - 8, stEnd.ep[11] - 8];
    const s0 = permRank(sp, 4);
    const h2 = Math.max(distCS[c0 * 24 + s0], distES[e0 * 24 + s0]);
    pending.push({ p: path.slice(), stEnd, h2 });
    if (pending.length >= 16) drainEndpoints();
  }
  function drainEndpoints() {
    pending.sort((a, b) => a.h2 - b.h2);
    for (const ep of pending) {
      if (aborted) break;
      const maxD2 = bestLen - targetDepth - 1;
      if (ep.h2 > maxD2) break;
      endpoints++;
      const sol2 = phase2(ep.stEnd, maxD2);
      if (sol2) {
        bestSol = simplifyMoves(ep.p.concat(sol2));
        bestLen = bestSol.length;
        if (bestLen <= 17) { aborted = true; break; }
      }
    }
    pending.length = 0;
  }
  function dfs1(twist, flip, slice, depthLeft, prevFace) {
    if (aborted) return;
    nodes1++;
    if (++nodes > budget) { aborted = true; return; }
    if (twist === 0 && flip === 0 && slice === SLICE_GOAL) {
      // Shorter endpoints were already processed in their own depth round.
      if (path.length === targetDepth) collectEndpoint();
      return;
    }
    if (depthLeft === 0) return;
    const h = Math.max(
      distST[slice * 2187 + twist],
      distSF[slice * 2048 + flip],
    );
    if (h > depthLeft) return;
    if (path.length + h >= bestLen) return;
    const buf = cand1[path.length];
    let n = 0, maxCh = 0;
    for (let w = 0; w < 32; w++) buf.cnt[w] = 0;
    const tBase = twist * 18, fBase = flip * 18, sBase = slice * 18;
    for (const m of allowed1[prevFace + 1]) {
      const nt = twistMove[tBase + m];
      const nf = flipMove[fBase + m];
      const ns = sliceMove[sBase + m];
      const ch = Math.max(
        distST[ns * 2187 + nt],
        distSF[ns * 2048 + nf],
      );
      if (ch <= depthLeft - 1 && path.length + 1 + ch < bestLen) {
        buf.m[n] = m; buf.ch[n] = ch; buf.nt[n] = nt; buf.nf[n] = nf; buf.ns[n] = ns;
        buf.cnt[ch]++;
        if (ch > maxCh) maxCh = ch;
        n++;
      }
    }
    let sum = 0;
    for (let w = 0; w <= maxCh; w++) { const cc = buf.cnt[w]; buf.cnt[w] = sum; sum += cc; }
    for (let i = 0; i < n; i++) buf.ord[buf.cnt[buf.ch[i]]++] = i;
    for (let k = 0; k < n; k++) {
      const i = buf.ord[k];
      const m = buf.m[i];
      path.push(m);
      dfs1(buf.nt[i], buf.nf[i], buf.ns[i], depthLeft - 1, MOVE_FACE[m]);
      path.pop();
      if (aborted) return;
    }
  }

  const h0 = Math.max(
    distST[slice0 * 2187 + twist0],
    distSF[slice0 * 2048 + flip0],
  );
  for (let d1 = h0; d1 <= h0 + extraDepth && d1 <= bestLen - 5 && !aborted; d1++) {
    targetDepth = d1;
    dfs1(twist0, flip0, slice0, d1, -1);
    if (!aborted) drainEndpoints();
    else pending.length = 0;
  }
  if (process.argv.includes("--debug")) {
    console.error(`solve variant=${variant || 0} budget=${budget} nodes=${nodes} n1=${nodes1} n2=${nodes2} endpoints=${endpoints} aborted=${aborted} best=${bestLen}`);
  }
  return { sol: bestSol, nodes };
}

function verifiedSolution(st0, sol) {
  if (!sol) return false;
  const st = {
    cp: Int8Array.from(st0.cp), co: Int8Array.from(st0.co),
    ep: Int8Array.from(st0.ep), eo: Int8Array.from(st0.eo),
  };
  for (const m of sol) applyMove(st, m);
  return isSolved(st);
}

let spentNodes = 0;

function solveWithFallback(st0, budget, extraDepth, initBestLen, initSol, variant) {
  let b = budget;
  let bestLen = initBestLen;
  let bestSol = initSol || null;
  // Budget escalation only for a first solve that found nothing at all;
  // an improvement search that finds nothing better stops after one pass.
  const attempts = initBestLen >= 99 ? 4 : 1;
  for (let attempt = 0; attempt < attempts; attempt++) {
    const r = solveCube(st0, b, extraDepth, bestLen, bestSol, variant || 0);
    spentNodes += r.nodes;
    if (r.sol && verifiedSolution(st0, r.sol)) {
      if (!bestSol || r.sol.length < bestSol.length) { bestSol = r.sol; bestLen = r.sol.length; }
      if (bestSol) return bestSol;
    }
    b *= 8;
  }
  return bestSol;
}

// ---------- cube rotation (alternate phase-2 axes) ----------

// Rotating the whole cube puts a different axis in the phase-2 subgroup
// role, which often yields a shorter two-phase solution. A move on face f'
// of the rotated cube is the move on the original face f whose normal the
// rotation carries to f', with the same power.
const faceletIndex = new Map();
for (let face = 0; face < 6; face++) {
  for (let idx = 0; idx < 9; idx++) {
    faceletIndex.set(posKey(stickerPos(face, idx)) * 6 + face, idx);
  }
}
function rotateString(s, rotFace) {
  const out = new Array(54);
  for (let face = 0; face < 6; face++) {
    for (let idx = 0; idx < 9; idx++) {
      const rp = rotVec(stickerPos(face, idx), rotFace);
      const rn = rotVec(stickerNormal(face), rotFace);
      let face2 = -1;
      for (let f = 0; f < 6; f++) if (vecEq(stickerNormal(f), rn)) face2 = f;
      const idx2 = faceletIndex.get(posKey(rp) * 6 + face2);
      out[face2 * 9 + idx2] = s[face * 9 + idx];
    }
  }
  // Relabel colours so the centres match the fixed scheme again: the
  // colour whose centre now sits on face f is renamed to that face.
  const rename = {};
  for (let f = 0; f < 6; f++) rename[out[f * 9 + 4]] = FACES[f];
  return out.map((ch) => rename[ch]).join("");
}
function rotatedFaceMap(rotFace) {
  const map = new Array(6);
  for (let f = 0; f < 6; f++) {
    const rn = rotVec(stickerNormal(f), rotFace);
    for (let f2 = 0; f2 < 6; f2++) if (vecEq(stickerNormal(f2), rn)) map[f2] = f;
  }
  return map;
}
function solveOnAxis(text, st0, rotFace, budget, extraDepth, initBestLen) {
  const rst = parseCube(rotateString(text, rotFace));
  if (process.argv.includes("--debug")) console.error(`axis rotFace=${rotFace} parsed=${!!rst} initBest=${initBestLen}`);
  if (!rst) return null;
  const rsol = solveWithFallback(rst, budget, extraDepth, initBestLen, null, 0);
  if (!rsol) return null;
  const fmap = rotatedFaceMap(rotFace);
  const sol = rsol.map((m) => {
    const mv = MOVES[m];
    return fmap[mv.face] * 3 + (mv.power - 1);
  });
  return verifiedSolution(st0, sol) ? sol : null;
}

// ---------- inverse cube (extra search diversity) ----------

// The inverse cube has different phase-1 coordinates, so searching it
// enumerates a different endpoint set. Its solution, reversed with each
// move inverted, solves the original cube; the result is verified
// against the original state before it is accepted.
function inverseState(st0) {
  const cp = new Int8Array(8), co = new Int8Array(8);
  const ep = new Int8Array(12), eo = new Int8Array(12);
  for (let i = 0; i < 8; i++) {
    cp[st0.cp[i]] = i;
    co[st0.cp[i]] = (3 - st0.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[st0.ep[i]] = i;
    eo[st0.ep[i]] = st0.eo[i];
  }
  return { cp, co, ep, eo };
}

function solveInverse(st0, budget, extraDepth, initBestLen) {
  const inv = inverseState(st0);
  const isol = solveWithFallback(inv, budget, extraDepth, initBestLen, null, 0);
  if (!isol) return null;
  const sol = isol.slice().reverse().map((m) => {
    const mv = MOVES[m];
    const invPower = (4 - mv.power) % 4; // 1->3, 2->2, 3->1
    return mv.face * 3 + (invPower - 1);
  });
  return verifiedSolution(st0, sol) ? sol : null;
}

// ---------- main ----------

const IDS = ["i001", "i002", "i003", "i004", "i005", "i006", "i007", "i008", "i009", "i010"];

function main() {
  buildTables();
  const inRoot = process.env.MAKEFUN_INPUT_DIR ?? (existsSync("/input/i001/cube.txt") ? "/input" : (process.argv[2] || "input"));
  const outRoot = process.env.MAKEFUN_OUTPUT_DIR ?? (inRoot === "/input" ? "/output" : (process.argv[3] || "output"));

  const states = [];
  const texts = [];
  const sols = [];
  for (const id of IDS) {
    let text = "";
    try { text = readFileSync(join(inRoot, id, "cube.txt"), "utf8"); } catch { text = ""; }
    const clean = text.replace(/[^URFDLB]/g, "");
    texts.push(clean);
    const st = parseCube(clean);
    states.push(st);
    if (!st) { sols.push([0]); continue; }
    const sol = solveWithFallback(st, CONFIG.baseNodes, CONFIG.extraDepth, 99, null);
    sols.push(sol && sol.length > 0 ? sol : [0]);
  }

  if (CONFIG.improveNodes > 0) {
    // Deterministic global node cap: actual nodes spent across all rounds
    // sum to at most totalCap, so worst-case runtime stays bounded on
    // any set, while worst cubes are served first each round. Counting
    // actual base nodes (not the nominal grant) leaves the unused base
    // budget available for improvement rounds.
    let spent = spentNodes;
    const grant = (budget) => {
      if (spent >= CONFIG.totalCap) return 0;
      const g = Math.min(budget, CONFIG.totalCap - spent);
      spent += g;
      return g;
    };
    const worstFirst = (threshold) => IDS.map((_, i) => i)
      .filter((i) => states[i] && sols[i].length >= threshold)
      .sort((a, b) => sols[b].length - sols[a].length || a - b);
    const extra = CONFIG.extraDepth + CONFIG.improveExtra;
    const runVariant = (variant, budget, threshold) => {
      for (const i of worstFirst(threshold)) {
        const g = grant(budget);
        if (!g) return;
        const sol = solveWithFallback(states[i], g, extra, sols[i].length, sols[i], variant);
        if (sol && sol.length < sols[i].length) sols[i] = sol;
      }
    };
    const runAxis = (rotFace, budget, threshold) => {
      for (const i of worstFirst(threshold)) {
        const g = grant(budget);
        if (!g) return;
        const sol = solveOnAxis(texts[i], states[i], rotFace, g, extra, sols[i].length);
        if (sol && sol.length < sols[i].length) sols[i] = sol;
      }
    };
    const runInverse = (budget, threshold) => {
      for (const i of worstFirst(threshold)) {
        const g = grant(budget);
        if (!g) return;
        const sol = solveInverse(states[i], g, extra, sols[i].length);
        if (sol && sol.length < sols[i].length) sols[i] = sol;
      }
    };
    runAxis(1, CONFIG.improveNodes, 21);
    runAxis(2, CONFIG.improveNodes, 21);
    runAxis(1, CONFIG.deepNodes, CONFIG.improveThreshold);
    runAxis(2, CONFIG.deepNodes, CONFIG.improveThreshold);
    runInverse(CONFIG.deepNodes, CONFIG.improveThreshold);
    runVariant(2, CONFIG.deepNodes, CONFIG.improveThreshold);
    runVariant(1, CONFIG.deepNodes, CONFIG.improveThreshold);
    runAxis(1, CONFIG.deepNodes, 19);
    runAxis(2, CONFIG.deepNodes, 19);
    runInverse(CONFIG.deepNodes, 19);
  }

  // Final simplification pass: merging same-face neighbours can only
  // shorten a solution; keep the shorter form only when it still verifies.
  for (let i = 0; i < IDS.length; i++) {
    if (!states[i]) continue;
    const s = simplifyMoves(sols[i]);
    if (s.length < sols[i].length && verifiedSolution(states[i], s)) sols[i] = s;
  }

  for (let i = 0; i < IDS.length; i++) {
    const dir = join(outRoot, IDS[i]);
    mkdirSync(dir, { recursive: true });
    const text = sols[i].map((m) => MOVES[m].name).join(" ") + "\n";
    writeFileSync(join(dir, "solution.txt"), text);
  }
}

main();
