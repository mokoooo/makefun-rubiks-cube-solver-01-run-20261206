// solver.mjs — original Kociemba two-phase solver for the 3x3x3 cube.
// Written from scratch in this session. Node stdlib only, no clock, no
// randomness: the search is budgeted by node count only, so two runs are
// byte-identical.
//
// Structure: cubie model (corner/edge permutation + orientation) with all
// six face turns derived at startup from 3D geometry; coordinates twist /
// flip / UD-slice (phase 1) and corner perm / UD-edge perm / slice perm
// (phase 2); pruning tables generated at startup by BFS; search is an
// exact-depth phase-1 loop with phase 2 tried only at goal states at
// exactly that depth.

export const FACES = 'URFDLB';

// ---- facelet format (Kociemba order: faces U,R,F,D,L,B, 9 facelets each) ----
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
// Outward normal of each facelet, by face.
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

// ---- 3D geometry: cubie home positions ----
// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB,
// DR, DF, DL, DB, FR, FL, BL, BR. Axes: x R+, y U+, z F+.
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];
const posKey = (p) => p[0] + ',' + p[1] + ',' + p[2];
const CORNER_INDEX = new Map(CORNER_POS.map((p, i) => [posKey(p), i]));
const EDGE_INDEX = new Map(EDGE_POS.map((p, i) => [posKey(p), i]));

// A clockwise quarter turn as seen from outside the face is a -90 degree
// rotation about the outward axis (right-hand rule). The six faces:
//   U: axis +y, layer y=+1, (x,y,z)->(-z, y, x)
//   R: axis +x, layer x=+1, (x,y,z)->(x, z, -y)
//   F: axis +z, layer z=+1, (x,y,z)->(y, -x, z)
//   D: axis -y, layer y=-1, (x,y,z)->(z, y, -x)
//   L: axis -x, layer x=-1, (x,y,z)->(x, -z, y)
//   B: axis -z, layer z=-1, (x,y,z)->(-y, x, z)
const FACE_TURNS = [
  { axis: 1, layer: 1, rot: (x, y, z) => [-z, y, x] },
  { axis: 0, layer: 1, rot: (x, y, z) => [x, z, -y] },
  { axis: 2, layer: 1, rot: (x, y, z) => [y, -x, z] },
  { axis: 1, layer: -1, rot: (x, y, z) => [z, y, -x] },
  { axis: 0, layer: -1, rot: (x, y, z) => [x, -z, y] },
  { axis: 2, layer: -1, rot: (x, y, z) => [-y, x, z] },
];

// Colour of the sticker whose outward normal points along a unit axis.
function colorOfNormal(n) {
  if (n[0] === 1) return 'R';
  if (n[0] === -1) return 'L';
  if (n[1] === 1) return 'U';
  if (n[1] === -1) return 'D';
  if (n[2] === 1) return 'F';
  return 'B';
}

// Derive the six quarter-turn moves from geometry by tracking stickers.
// A move is { cp, co, ep, eo } in the multiply convention: applying move m
// to a cube c gives cp[to] = c.cp[m.cp[to]], co[to] = (c.co[m.cp[to]] +
// m.co[to]) % 3, and likewise for edges.
function deriveQuarterTurns() {
  const turns = [];
  for (const ft of FACE_TURNS) {
    // Sticker state: for each corner position, the cubie there and its
    // stickers [{color, n}]; same for edges. Start solved.
    const cStickers = CORNER_POS.map((p, i) => {
      const stickers = [];
      for (let a = 0; a < 3; a++) {
        const n = [0, 0, 0];
        n[a] = p[a];
        stickers.push({ color: colorOfNormal(n), n });
      }
      return { cubie: i, stickers };
    });
    const eStickers = EDGE_POS.map((p, i) => {
      const stickers = [];
      for (let a = 0; a < 3; a++) {
        if (p[a] === 0) continue;
        const n = [0, 0, 0];
        n[a] = p[a];
        stickers.push({ color: colorOfNormal(n), n: n.slice() });
      }
      return { cubie: i, stickers };
    });
    const rotPos = (p) => ft.rot(p[0], p[1], p[2]);
    const inLayer = (p) => p[ft.axis] === ft.layer;
    // Move corner sticker sets.
    const cNew = new Array(8);
    const eNew = new Array(12);
    for (let i = 0; i < 8; i++) {
      const p = CORNER_POS[i];
      if (!inLayer(p)) { cNew[i] = cStickers[i]; continue; }
      const np = rotPos(p);
      const to = CORNER_INDEX.get(posKey(np));
      cNew[to] = {
        cubie: cStickers[i].cubie,
        stickers: cStickers[i].stickers.map((s) => ({ color: s.color, n: rotPos(s.n) })),
      };
    }
    for (let i = 0; i < 12; i++) {
      const p = EDGE_POS[i];
      if (!inLayer(p)) { eNew[i] = eStickers[i]; continue; }
      const np = rotPos(p);
      const to = EDGE_INDEX.get(posKey(np));
      eNew[to] = {
        cubie: eStickers[i].cubie,
        stickers: eStickers[i].stickers.map((s) => ({ color: s.color, n: rotPos(s.n) })),
      };
    }
    // Read off cubie tables in the Kociemba orientation convention.
    const cp = new Array(8);
    const co = new Array(8);
    for (let to = 0; to < 8; to++) {
      cp[to] = cNew[to].cubie;
      // co[to]: index of the facelet (among CORNER_FACELET[to]) holding the
      // cubie's U/D-coloured sticker.
      let found = 0;
      for (let n = 0; n < 3; n++) {
        const fl = CORNER_FACELET[to][n];
        const normal = FACE_NORMAL[(fl / 9) | 0];
        const st = cNew[to].stickers.find(
          (s) => s.n[0] === normal[0] && s.n[1] === normal[1] && s.n[2] === normal[2]);
        if (st && (st.color === 'U' || st.color === 'D')) { found = n; break; }
      }
      co[to] = found;
    }
    const ep = new Array(12);
    const eo = new Array(12);
    for (let to = 0; to < 12; to++) {
      ep[to] = eNew[to].cubie;
      const primary = EDGE_COLOR[ep[to]][0];
      const fl0 = EDGE_FACELET[to][0];
      const normal = FACE_NORMAL[(fl0 / 9) | 0];
      const st = eNew[to].stickers.find(
        (s) => s.n[0] === normal[0] && s.n[1] === normal[1] && s.n[2] === normal[2]);
      eo[to] = st && st.color === primary ? 0 : 1;
    }
    turns.push({ cp, co, ep, eo });
  }
  return turns;
}

// Compose moves: apply a, then b (multiply convention above).
function composeMove(a, b) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 8; to++) {
    cp[to] = a.cp[b.cp[to]];
    co[to] = (a.co[b.cp[to]] + b.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    ep[to] = a.ep[b.ep[to]];
    eo[to] = (a.eo[b.ep[to]] + b.eo[to]) % 2;
  }
  return { cp, co, ep, eo };
}

const QUARTER = deriveQuarterTurns();
// The 18 moves: move m = face*3 + power, power 0 quarter, 1 half, 2 counter.
export const MOVES18 = [];
for (let face = 0; face < 6; face++) {
  const q = QUARTER[face];
  const h = composeMove(q, q);
  MOVES18.push(q, h, composeMove(h, q));
}

// ---- cubie <-> facelet string ----
export function parseCube(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex(
      (cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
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
    ep[i] = j;
    eo[i] = o;
  }
  const cube = { cp, co, ep, eo };
  if (renderCube(cube) !== s) return null;
  return cube;
}

export function renderCube(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) {
      out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
    }
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) {
      out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
    }
  }
  return out.join('');
}

export const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

export function applyMoves(cube, moves) {
  const c = { cp: cube.cp.slice(), co: cube.co.slice(), ep: cube.ep.slice(), eo: cube.eo.slice() };
  for (const m of moves) {
    const mv = MOVES18[m];
    const cp = new Array(8);
    const co = new Array(8);
    const ep = new Array(12);
    const eo = new Array(12);
    for (let to = 0; to < 8; to++) {
      cp[to] = c.cp[mv.cp[to]];
      co[to] = (c.co[mv.cp[to]] + mv.co[to]) % 3;
    }
    for (let to = 0; to < 12; to++) {
      ep[to] = c.ep[mv.ep[to]];
      eo[to] = (c.eo[mv.ep[to]] + mv.eo[to]) % 2;
    }
    c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  }
  return c;
}

// ---- coordinates ----
// twist: 3^7 = 2187 (co[0..6]; co[7] fixed by sum % 3 == 0)
// flip: 2^11 = 2048 (eo[0..10]; eo[11] fixed by sum % 2 == 0)
// slice: C(12,4) = 495 (combinadic rank of the positions of the 4 UD-slice
//   edges FR,FL,BL,BR, i.e. edge cubies 8..11). Goal = rank of {8,9,10,11}.
// corner perm: 8! = 40320 (Lehmer code of cp)
// UD-edge perm: 8! = 40320 (Lehmer code of ep[0..7]; only defined when the
//   slice edges sit in slice positions, i.e. in phase 2)
// slice perm: 4! = 24 (Lehmer code of ep[8..11] minus 8)
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
// C[n][k] for n <= 12, k <= 4.
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK[n] = [1];
  for (let k = 1; k <= 4; k++) {
    CNK[n][k] = n < k ? 0 : n === k ? 1 : CNK[n - 1][k - 1] + CNK[n - 1][k];
  }
}

function twistOf(co) {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
function flipOf(eo) {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}
function sliceRankOfPositions(pos) {
  // pos: ascending positions of the 4 slice edges.
  return CNK[pos[0]][1] + CNK[pos[1]][2] + CNK[pos[2]][3] + CNK[pos[3]][4];
}
export const GOAL_SLICE = sliceRankOfPositions([8, 9, 10, 11]); // 494
function sliceOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return sliceRankOfPositions(pos);
}
function lehmerRank(perm) {
  const n = perm.length;
  let r = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (perm[j] < perm[i]) smaller++;
    r += smaller * FACT[n - 1 - i];
  }
  return r;
}
function lehmerUnrank(r, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const perm = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const idx = (r / f) | 0;
    r -= idx * f;
    perm[i] = avail.splice(idx, 1)[0];
  }
  return perm;
}
function cornerOf(cp) { return lehmerRank(cp); }
function edgeOf(ep) { return lehmerRank(ep.slice(0, 8)); }
function slicePermOf(ep) { return lehmerRank(ep.slice(8, 12).map((v) => v - 8)); }

// Decode a slice rank into the ascending positions of the 4 slice edges.
function sliceUnrank(r) {
  const pos = new Array(4);
  for (let k = 4; k >= 1; k--) {
    let n = k - 1;
    while (CNK[n + 1][k] <= r) n++;
    pos[k - 1] = n;
    r -= CNK[n][k];
  }
  return pos;
}

// ---- coordinate move tables (built once at startup) ----
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_SLICE = 495;
const N_CORNER = 40320;
const N_EDGE = 40320;
const N_SPERM = 24;

const twistMove = new Uint16Array(18 * N_TWIST);
const flipMove = new Uint16Array(18 * N_FLIP);
const sliceMove = new Uint16Array(18 * N_SLICE);
const cornerMove = new Uint16Array(18 * N_CORNER);
// Phase-2 moves only (U,U2,U',D,D2,D',R2,L2,F2,B2); UD-edge and slice-perm
// coordinates are only defined in phase 2.
export const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const edgeMove2 = new Uint16Array(10 * N_EDGE);
const slicePermMove2 = new Uint16Array(10 * N_SPERM);

function buildMoveTables() {
  for (let m = 0; m < 18; m++) {
    const mv = MOVES18[m];
    for (let t = 0; t < N_TWIST; t++) {
      let x = t;
      const co = new Array(8);
      let s = 0;
      for (let i = 0; i < 7; i++) { co[i] = x % 3; s += co[i]; x = (x / 3) | 0; }
      co[7] = (3 - (s % 3)) % 3;
      let nt = 0;
      for (let i = 6; i >= 0; i--) nt = nt * 3 + ((co[mv.cp[i]] + mv.co[i]) % 3);
      twistMove[m * N_TWIST + t] = nt;
    }
    for (let f = 0; f < N_FLIP; f++) {
      let x = f;
      const eo = new Array(12);
      let s = 0;
      for (let i = 0; i < 11; i++) { eo[i] = x % 2; s += eo[i]; x = (x / 2) | 0; }
      eo[11] = s % 2;
      let nf = 0;
      for (let i = 10; i >= 0; i--) nf = nf * 2 + ((eo[mv.ep[i]] + mv.eo[i]) % 2);
      flipMove[m * N_FLIP + f] = nf;
    }
    for (let s = 0; s < N_SLICE; s++) {
      const pos = sliceUnrank(s);
      const has = new Array(12).fill(false);
      for (const p of pos) has[p] = true;
      const npos = [];
      for (let to = 0; to < 12; to++) if (has[mv.ep[to]]) npos.push(to);
      sliceMove[m * N_SLICE + s] = sliceRankOfPositions(npos);
    }
    for (let c = 0; c < N_CORNER; c++) {
      const cp = lehmerUnrank(c, 8);
      const ncp = new Array(8);
      for (let to = 0; to < 8; to++) ncp[to] = cp[mv.cp[to]];
      cornerMove[m * N_CORNER + c] = lehmerRank(ncp);
    }
  }
  for (let j = 0; j < 10; j++) {
    const mv = MOVES18[P2[j]];
    for (let e = 0; e < N_EDGE; e++) {
      const ep = lehmerUnrank(e, 8);
      const nep = new Array(8);
      for (let to = 0; to < 8; to++) nep[to] = ep[mv.ep[to]];
      edgeMove2[j * N_EDGE + e] = lehmerRank(nep);
    }
    for (let s = 0; s < N_SPERM; s++) {
      const sp = lehmerUnrank(s, 4);
      const nsp = new Array(4);
      for (let to = 0; to < 4; to++) nsp[to] = sp[mv.ep[8 + to] - 8];
      slicePermMove2[j * N_SPERM + s] = lehmerRank(nsp);
    }
  }
}

// ---- pruning tables (BFS from the goal, built once at startup) ----
function bfsCombined(sizeA, sizeB, moveA, moveB, nMoves, rootA, rootB) {
  const N = sizeA * sizeB;
  const table = new Int8Array(N).fill(-1);
  const q = new Int32Array(N);
  let qh = 0;
  let qt = 0;
  const root = rootA * sizeB + rootB;
  table[root] = 0;
  q[qt++] = root;
  while (qh < qt) {
    const idx = q[qh++];
    const d = table[idx];
    const a = (idx / sizeB) | 0;
    const b = idx % sizeB;
    for (let m = 0; m < nMoves; m++) {
      const a2 = moveA[m * sizeA + a];
      const b2 = moveB[m * sizeB + b];
      const idx2 = a2 * sizeB + b2;
      if (table[idx2] < 0) {
        table[idx2] = d + 1;
        q[qt++] = idx2;
      }
    }
  }
  return table;
}

buildMoveTables();
// Phase 1: slice+twist and slice+flip over all 18 moves.
const sliceTwist = bfsCombined(N_SLICE, N_TWIST, sliceMove, twistMove, 18, GOAL_SLICE, 0);
const sliceFlip = bfsCombined(N_SLICE, N_FLIP, sliceMove, flipMove, 18, GOAL_SLICE, 0);
// Phase 2: slice-perm+corner and slice-perm+edge over the 10 phase-2 moves.
// For the combined tables the first coordinate is the slice perm and the
// second is corner/edge; move tables are the phase-2 ones. Build compact
// corner move table for phase-2 moves first.
const cornerMove2 = new Uint16Array(10 * N_CORNER);
for (let j = 0; j < 10; j++) {
  cornerMove2.set(cornerMove.subarray(P2[j] * N_CORNER, (P2[j] + 1) * N_CORNER), j * N_CORNER);
}
const sliceCorner = bfsCombined(N_SPERM, N_CORNER, slicePermMove2, cornerMove2, 10, 0, 0);
const sliceEdge = bfsCombined(N_SPERM, N_EDGE, slicePermMove2, edgeMove2, 10, 0, 0);


// ---- whole-cube rotation (for multi-axis roots) ----
// R: (x, y, z) -> (z, x, y). A facelet at position p with sticker normal n
// moves to (R(p), R(n)); its colour relabels by R as well, so the solved
// cube is fixed. Rotating the facelet string this way conjugates the cube
// state, so a solution of the rotated cube maps back through R^-1.
function rotR(p) { return [p[2], p[0], p[1]]; }
const FACELET_GEOM = new Array(54); // [position, sticker normal] per facelet
for (let i = 0; i < 8; i++) {
  for (let n = 0; n < 3; n++) {
    const idx = CORNER_FACELET[i][n];
    FACELET_GEOM[idx] = [CORNER_POS[i], FACE_NORMAL[(idx / 9) | 0]];
  }
}
for (let i = 0; i < 12; i++) {
  for (let n = 0; n < 2; n++) {
    const idx = EDGE_FACELET[i][n];
    FACELET_GEOM[idx] = [EDGE_POS[i], FACE_NORMAL[(idx / 9) | 0]];
  }
}
for (let fc = 0; fc < 6; fc++) {
  const idx = 9 * fc + 4;
  FACELET_GEOM[idx] = [FACE_NORMAL[fc], FACE_NORMAL[fc]];
}
const FACELET_LOOKUP = new Map();
for (let i = 0; i < 54; i++) {
  FACELET_LOOKUP.set(posKey(FACELET_GEOM[i][0]) + '|' + posKey(FACELET_GEOM[i][1]), i);
}
const ROT_STICKER = new Array(54);
const ROT_COLOR = new Array(6);
for (let i = 0; i < 54; i++) {
  const g = FACELET_GEOM[i];
  ROT_STICKER[i] = FACELET_LOOKUP.get(posKey(rotR(g[0])) + '|' + posKey(rotR(g[1])));
}
for (let c = 0; c < 6; c++) {
  const rn = rotR(FACE_NORMAL[c]);
  ROT_COLOR[c] = FACE_NORMAL.findIndex(
    (n) => n[0] === rn[0] && n[1] === rn[1] && n[2] === rn[2]);
}
function rotateFacelets(s) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) {
    out[ROT_STICKER[i]] = FACES[ROT_COLOR[FACES.indexOf(s[i])]];
  }
  return out.join('');
}
// A move on face f in a frame rotated `axis` times by R is a move on face
// R^-axis(f) in the original frame (same power). MOVE_BACK[axis][face].
const MOVE_BACK = [
  [0, 1, 2, 3, 4, 5],
  [1, 2, 0, 4, 5, 3],
  [2, 0, 1, 5, 3, 4],
];
// Inverse of a cubie state (same multiply convention as the move tables).
function invertState(c) {
  const icp = new Array(8);
  const ico = new Array(8);
  const iep = new Array(12);
  const ieo = new Array(12);
  for (let i = 0; i < 8; i++) {
    icp[c.cp[i]] = i;
    ico[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    iep[c.ep[i]] = i;
    ieo[c.ep[i]] = c.eo[i];
  }
  return { cp: icp, co: ico, ep: iep, eo: ieo };
}
// Map a solution found in a root's frame back to the original cube: undo
// the inversion first (reverse order, invert each move), then un-rotate.
function toOriginalMoves(moves, root) {
  let m = moves;
  if (root.inverted) {
    const r = new Array(m.length);
    for (let i = 0; i < m.length; i++) {
      const mv = m[m.length - 1 - i];
      r[i] = ((mv / 3) | 0) * 3 + (2 - (mv % 3));
    }
    m = r;
  }
  const mb = MOVE_BACK[root.axis];
  return m.map((mv) => mb[(mv / 3) | 0] * 3 + (mv % 3));
}

// ---- search ----
// Node budget per cube (node count only — never the clock). One budget is
// shared across all roots of the cube, so the wall stays bounded while the
// search visits every axis in both directions.
export const NODE_BUDGET = 30_000_000;
// Opposite faces: U<->D, R<->L, F<->B.
const OPP = [3, 4, 5, 0, 1, 2];
// Phase-2 move faces, in P2 order.
const P2_FACE = P2.map((m) => (m / 3) | 0);

let nodes = 0;
let abort = false;
let found2 = false;
// Phase-1 DFS state (coordinates of the cube after path1 so far).
let tw = 0;
let fl = 0;
let sl = 0;
let cn = 0;
// Phase-2 DFS state.
let ed = 0;
let sp = 0;
// Best solution found so far, in ORIGINAL-cube move numbers; its length is
// the shared bound every root searches against, so an improvement lowers the
// target for every later candidate immediately.
let bestMoves = null;
let bestLen = Infinity;
const path1 = new Int8Array(24);
const path2 = new Int8Array(24);
let initEp = null;
// The root whose frame the current DFS runs in (for mapping solutions back).
let curRoot = null;

function dfs2(depth, maxDepth, prevFace) {
  if (found2 || abort) return;
  nodes++;
  if (nodes > NODE_BUDGET) { abort = true; return; }
  const h = Math.max(sliceCorner[sp * N_CORNER + cn], sliceEdge[sp * N_EDGE + ed]);
  if (depth + h > maxDepth) return;
  if (depth === maxDepth) {
    if (cn === 0 && ed === 0 && sp === 0) found2 = true;
    return;
  }
  for (let j = 0; j < 10; j++) {
    const face = P2_FACE[j];
    if (face === prevFace) continue;
    if (prevFace >= 0 && face === OPP[prevFace] && face < prevFace) continue;
    const ocn = cn;
    const oed = ed;
    const osp = sp;
    cn = cornerMove2[j * N_CORNER + cn];
    ed = edgeMove2[j * N_EDGE + ed];
    sp = slicePermMove2[j * N_SPERM + sp];
    path2[depth] = P2[j];
    dfs2(depth + 1, maxDepth, face);
    cn = ocn; ed = oed; sp = osp;
    if (found2 || abort) return;
  }
}

// Try phase 2 from a phase-1 goal state reached in d1 moves. The edge
// coordinates are recomputed by replaying path1 from the root's initial cube
// (goal states are rare, so replay is cheaper than tracking the full edge
// permutation per node).
function tryPhase2(d1) {
  // Replay the phase-1 path to get the edge permutation at this state.
  let ep = initEp.slice();
  for (let i = 0; i < d1; i++) {
    const mv = MOVES18[path1[i]];
    const nep = new Array(12);
    for (let to = 0; to < 12; to++) nep[to] = ep[mv.ep[to]];
    ep = nep;
  }
  const e0 = edgeOf(ep);
  const s0 = slicePermOf(ep);
  const h2 = Math.max(sliceCorner[s0 * N_CORNER + cn], sliceEdge[s0 * N_EDGE + e0]);
  if (d1 + h2 >= bestLen) return;
  const maxD2 = Math.min(bestLen - 1 - d1, 18);
  if (maxD2 < h2) return;
  // Save phase-1 corner coordinate; phase-2 DFS owns cn/ed/sp.
  const savedCn = cn;
  for (let d2 = h2; d2 <= maxD2 && !abort; d2++) {
    cn = savedCn;
    ed = e0;
    sp = s0;
    found2 = false;
    dfs2(0, d2, -1);
    if (found2) {
      // Copy the paths out and map them back to the original cube's frame.
      bestMoves = toOriginalMoves(
        Array.from(path1.slice(0, d1)).concat(Array.from(path2.slice(0, d2))), curRoot);
      bestLen = bestMoves.length;
      break;
    }
  }
  cn = savedCn;
}

function dfs1(depth, maxDepth, prevFace) {
  if (abort) return;
  nodes++;
  if (nodes > NODE_BUDGET) { abort = true; return; }
  const h = Math.max(sliceTwist[sl * N_TWIST + tw], sliceFlip[sl * N_FLIP + fl]);
  if (depth + h > maxDepth) return;
  if (depth === maxDepth) {
    if (tw === 0 && fl === 0 && sl === GOAL_SLICE) tryPhase2(depth);
    return;
  }
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if (prevFace >= 0 && face === OPP[prevFace] && face < prevFace) continue;
    const otw = tw;
    const ofl = fl;
    const osl = sl;
    const ocn = cn;
    tw = twistMove[m * N_TWIST + tw];
    fl = flipMove[m * N_FLIP + fl];
    sl = sliceMove[m * N_SLICE + sl];
    cn = cornerMove[m * N_CORNER + cn];
    path1[depth] = m;
    dfs1(depth + 1, maxDepth, face);
    tw = otw; fl = ofl; sl = osl; cn = ocn;
    if (abort) return;
  }
}

// Solve one cube (54-letter facelet string). Returns an array of move
// numbers, or null when no solution was found inside the node budget.
// The search visits phase 1 on all three cube axes (proper rotations of the
// two-phase subgroup) in both directions (the cube and its inverse), sharing
// one decreasing total-length bound across all roots. Phase-1 depths are
// visited level by level across roots, cheapest root first, so every root
// gets a chance at short depths before any root goes deep.
export function solveCube(facelets) {
  const base = parseCube(facelets);
  if (base === null) return null;
  const roots = [];
  let rotated = facelets;
  for (let axis = 0; axis < 3; axis++) {
    const state = parseCube(rotated);
    if (state === null) return null;
    for (const inverted of [false, true]) {
      const st = inverted ? invertState(state) : state;
      roots.push({
        axis,
        inverted,
        tw: twistOf(st.co),
        fl: flipOf(st.eo),
        sl: sliceOf(st.ep),
        cn: cornerOf(st.cp),
        ep: st.ep.slice(),
        h1: 0,
      });
    }
    rotated = rotateFacelets(rotated);
  }
  for (const r of roots) {
    r.h1 = Math.max(sliceTwist[r.sl * N_TWIST + r.tw], sliceFlip[r.sl * N_FLIP + r.fl]);
  }
  roots.sort((a, b) => a.h1 - b.h1);
  nodes = 0;
  abort = false;
  bestMoves = null;
  bestLen = Infinity;
  const minH1 = roots[0].h1;
  for (let d1 = minH1; d1 <= 16 && !abort; d1++) {
    if (d1 >= bestLen) break;
    for (const root of roots) {
      if (root.h1 > d1) continue;
      if (d1 >= bestLen) break;
      tw = root.tw;
      fl = root.fl;
      sl = root.sl;
      cn = root.cn;
      initEp = root.ep;
      curRoot = root;
      dfs1(0, d1, -1);
      if (abort) break;
    }
  }
  return bestMoves;
}

export function lastNodeCount() { return nodes; }

// Test hooks (not used by main.ts).
export const __test = {
  MOVES18, GOAL_SLICE, twistOf, flipOf, sliceOf, cornerOf, edgeOf, slicePermOf,
  sliceTwist, sliceFlip, sliceCorner, sliceEdge,
  twistMove, flipMove, sliceMove, cornerMove, edgeMove2, slicePermMove2,
};
