// make.fun's two-phase solver for rubiks-cube-solver-01: Herbert Kociemba's algorithm as cubejs 1.3.2 implements it
// (src/solve.coffee: its coordinates, move tables, pruning tables and move restrictions; MIT, "Copyright (c)
// 2013-2017 Petri Lehtinen <petri@digip.org>", "Copyright (c) 2018 Ludovic Fernandez"), ported to an ES module on
// typed arrays, with one change of driver: solve() keeps searching after its first solution for shorter ones, as
// Kociemba's own Cube Explorer does, until a node budget is spent. Deterministic: it counts nodes, never the clock.
//
//   initTables()                                     builds the tables once
//   solve(cube, {nodes, beat})                       {moves, nodes}: the shortest solution found within `nodes` search
//                                                    nodes and strictly shorter than `beat` (moves null when none)
// This entry's changes from the house baseline: a joint flip+twist phase-1 pruning table, queue-BFS table
// construction, and a leaner search that pre-prunes children by their phase-1 distance (dead children never
// consume the node budget), replays the phase-1 path at a leaf instead of carrying phase-2 coordinates down
// every node, and is driven over all 12 axis/inverse views of the cube from main.ts.

import { BASIC, Cube } from './cube.mjs';

// ---------------------------------------------------------------- coordinates (cubejs's Include)

const Cnk = (n, k) => {
  if (n < k) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) {
    s *= i;
    s /= j;
  }
  return s;
};
const factorial = (n) => {
  let r = 1;
  for (let i = 2; i <= n; i++) r *= i;
  return r;
};
const rotateLeft = (a, l, r) => {
  const t = a[l];
  for (let i = l; i < r; i++) a[i] = a[i + 1];
  a[r] = t;
};
const rotateRight = (a, l, r) => {
  const t = a[r];
  for (let i = r; i > l; i--) a[i] = a[i - 1];
  a[l] = t;
};

/** cubejs's permutationIndex: {get(cube), set(cube, index)} for the cubies start..end of the corners or the edges. */
function permutationIndex(corners, start, end, fromEnd = false) {
  const maxOur = end - start;
  const maxB = factorial(maxOur + 1);
  const maxAll = corners ? 7 : 11;
  const name = corners ? 'cp' : 'ep';
  const our = new Array(maxOur + 1).fill(0);
  return {
    set(cube, index) {
      for (let i = 0; i <= maxOur; i++) our[i] = i + start;
      let b = index % maxB;
      let a = (index / maxB) | 0;
      const perm = cube[name];
      for (let i = 0; i <= maxAll; i++) perm[i] = -1;
      for (let j = 1; j <= maxOur; j++) {
        let k = b % (j + 1);
        b = (b / (j + 1)) | 0;
        while (k > 0) {
          rotateRight(our, 0, j);
          k--;
        }
      }
      let x = maxOur;
      if (fromEnd) {
        for (let j = 0; j <= maxAll; j++) {
          const c = Cnk(maxAll - j, x + 1);
          if (a - c >= 0) {
            perm[j] = our[maxOur - x];
            a -= c;
            x--;
          }
        }
      } else {
        for (let j = maxAll; j >= 0; j--) {
          const c = Cnk(j, x + 1);
          if (a - c >= 0) {
            perm[j] = our[x];
            a -= c;
            x--;
          }
        }
      }
      return cube;
    },
    get(cube) {
      const perm = cube[name];
      for (let i = 0; i <= maxOur; i++) our[i] = -1;
      let a = 0;
      let b = 0;
      let x = 0;
      if (fromEnd) {
        for (let j = maxAll; j >= 0; j--) {
          if (start <= perm[j] && perm[j] <= end) {
            a += Cnk(maxAll - j, x + 1);
            our[maxOur - x] = perm[j];
            x++;
          }
        }
      } else {
        for (let j = 0; j <= maxAll; j++) {
          if (start <= perm[j] && perm[j] <= end) {
            a += Cnk(j, x + 1);
            our[x] = perm[j];
            x++;
          }
        }
      }
      for (let j = maxOur; j >= 0; j--) {
        let k = 0;
        while (our[j] !== start + j) {
          rotateLeft(our, 0, j);
          k++;
        }
        b = (j + 1) * b + k;
      }
      return a * maxB + b;
    },
  };
}

const COORD = {
  twist: {
    set(cube, twist) {
      let parity = 0;
      for (let i = 6; i >= 0; i--) {
        const ori = twist % 3;
        twist = (twist / 3) | 0;
        cube.co[i] = ori;
        parity += ori;
      }
      cube.co[7] = (3 - (parity % 3)) % 3;
      return cube;
    },
    get(cube) {
      let v = 0;
      for (let i = 0; i <= 6; i++) v = 3 * v + cube.co[i];
      return v;
    },
  },
  flip: {
    set(cube, flip) {
      let parity = 0;
      for (let i = 10; i >= 0; i--) {
        const ori = flip % 2;
        flip = (flip / 2) | 0;
        cube.eo[i] = ori;
        parity += ori;
      }
      cube.eo[11] = (2 - (parity % 2)) % 2;
      return cube;
    },
    get(cube) {
      let v = 0;
      for (let i = 0; i <= 10; i++) v = 2 * v + cube.eo[i];
      return v;
    },
  },
  URFtoDLF: permutationIndex(true, 0, 5),
  URtoUL: permutationIndex(false, 0, 2),
  UBtoDF: permutationIndex(false, 3, 5),
  URtoDF: permutationIndex(false, 0, 5),
  FRtoBR: permutationIndex(false, 8, 11, true),
};

const cornerParity = (cube) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (cube.cp[j] > cube.cp[i]) s++;
  return s % 2;
};

// ---------------------------------------------------------------- tables (cubejs's moveTables and pruningTables)

const N_TWIST = 2187;
const N_FLIP = 2048;
const N_FRtoBR = 11880;
const N_SLICE1 = 495;
const N_SLICE2 = 24;
const N_URFtoDLF = 20160;
const N_URtoDF = 20160;
const N_URtoUL = 1320;
const N_UBtoDF = 1320;
const N_PARITY = 2;

const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];

/** Phase 2's moves: U, U2, U', R2, F2, D, D2, D', L2, B2. */
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

/** The moves allowed after a move of face f (no face twice running, opposite faces only in the order U D, R L, F B). */
const NEXT1 = Array.from({ length: 7 }, (_, last) => {
  const out = [];
  for (let face = 0; face < 6; face++) if (last === 6 || (face !== last && face !== last - 3)) for (let p = 0; p < 3; p++) out.push(face * 3 + p);
  return Int8Array.from(out);
});
const NEXT2 = Array.from({ length: 7 }, (_, last) => Int8Array.from(MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3))));

const T = {};

function moveTable(corners, coord, size) {
  const table = new Int32Array(size * 18);
  const cube = new Cube();
  const apply = corners ? 'cornerMultiply' : 'edgeMultiply';
  for (let i = 0; i < size; i++) {
    COORD[coord].set(cube, i);
    for (let j = 0; j < 6; j++) {
      for (let k = 0; k < 3; k++) {
        cube[apply](BASIC[j]);
        table[i * 18 + j * 3 + k] = COORD[coord].get(cube);
      }
      cube[apply](BASIC[j]);
    }
  }
  return table;
}

/** Builds every table once. Pruning tables are queue BFS with the transition inlined per table. */
export function initTables() {
  if (T.ready) return;
  T.twist = moveTable(true, 'twist', N_TWIST);
  T.flip = moveTable(false, 'flip', N_FLIP);
  T.FRtoBR = moveTable(false, 'FRtoBR', N_FRtoBR);
  T.URFtoDLF = moveTable(true, 'URFtoDLF', N_URFtoDLF);
  T.URtoDF = moveTable(false, 'URtoDF', N_URtoDF);
  T.URtoUL = moveTable(false, 'URtoUL', N_URtoUL);
  T.UBtoDF = moveTable(false, 'UBtoDF', N_UBtoDF);
  // Slice-only move table, so neither BFS nor phase 1 divides FRtoBR by 24 per step.
  T.sliceMove = new Uint16Array(N_SLICE1 * 18);
  for (let sl = 0; sl < N_SLICE1; sl++)
    for (let m = 0; m < 18; m++) T.sliceMove[sl * 18 + m] = (T.FRtoBR[sl * 432 + m] / 24) | 0;
  // Merge URtoUL (edges UR,UF,UL) and UBtoDF (UB,DR,DF) coordinates into URtoDF; -1 where they overlap.
  // Representative edge arrays are decoded once per coordinate value, then combined and re-encoded directly.
  T.merge = new Int32Array(336 * 336);
  {
    const decode = (coord) => {
      const reps = [];
      const cube = new Cube();
      for (let v = 0; v < 336; v++) {
        COORD[coord].set(cube, v);
        reps.push(cube.ep.slice(0, 8));
      }
      return reps;
    };
    const repsA = decode('URtoUL');
    const repsB = decode('UBtoDF');
    const cnk = [];
    for (let n = 0; n < 12; n++) {
      cnk.push([]);
      for (let k = 0; k < 7; k++) cnk[n].push(Cnk(n, k));
    }
    const ep = new Int8Array(12);
    const our = new Int8Array(6);
    for (let x = 0; x < 336; x++) {
      const a = repsA[x];
      for (let y = 0; y < 336; y++) {
        const b = repsB[y];
        let ok = true;
        for (let i = 0; i < 8; i++) {
          if (a[i] !== -1 && b[i] !== -1) { ok = false; break; }
          ep[i] = a[i] !== -1 ? a[i] : b[i];
        }
        if (!ok) {
          T.merge[x * 336 + y] = -1;
          continue;
        }
        for (let i = 8; i < 12; i++) ep[i] = -1;
        // URtoDF encode (permutationIndex(false, 0, 5).get, inlined)
        let av = 0, cnt = 0;
        for (let j = 0; j < 12; j++) {
          if (ep[j] >= 0 && ep[j] <= 5) {
            av += cnk[j][cnt + 1];
            our[cnt] = ep[j];
            cnt++;
          }
        }
        let bv = 0;
        for (let j = 5; j >= 0; j--) {
          let k = 0;
          while (our[j] !== j) {
            const t = our[0];
            for (let i = 0; i < j; i++) our[i] = our[i + 1];
            our[j] = t;
            k++;
          }
          bv = (j + 1) * bv + k;
        }
        T.merge[x * 336 + y] = av * 720 + bv;
      }
    }
  }
  // Phase-1 pruning: (twist, slice) and (flip, slice) distances to the subgroup.
  const bfsPairSlice = (move, nCoord) => {
    const size = nCoord * N_SLICE1;
    const table = new Uint8Array(size).fill(255);
    table[0] = 0;
    const queue = new Int32Array(size);
    let qh = 0, qt = 0;
    queue[qt++] = 0;
    const sliceMove = T.sliceMove;
    while (qh < qt) {
      const i = queue[qh++];
      const coord = (i / N_SLICE1) | 0, slice = i % N_SLICE1;
      const d = table[i] + 1;
      const cb = coord * 18, sb = slice * 18;
      for (let m = 0; m < 18; m++) {
        const j = move[cb + m] * N_SLICE1 + sliceMove[sb + m];
        if (table[j] === 255) {
          table[j] = d;
          queue[qt++] = j;
        }
      }
    }
    return table;
  };
  T.sliceTwist = bfsPairSlice(T.twist, N_TWIST);
  T.sliceFlip = bfsPairSlice(T.flip, N_FLIP);
  // Phase-2 pruning: (permutation coordinate, slice permutation, corner parity) under phase-2 moves.
  const bfsPhase2 = (move) => {
    const size = 20160 * N_SLICE2 * N_PARITY;
    const table = new Uint8Array(size).fill(255);
    table[0] = 0;
    const queue = new Int32Array(size);
    let qh = 0, qt = 0;
    queue[qt++] = 0;
    const frMove = T.FRtoBR;
    while (qh < qt) {
      const i = queue[qh++];
      const parity = i & 1;
      const tmp = i >> 1;
      const slice = tmp % N_SLICE2;
      const coord = (tmp / N_SLICE2) | 0;
      const d = table[i] + 1;
      const cb = coord * 18, sb = slice * 18;
      for (let k = 0; k < MOVES2.length; k++) {
        const m = MOVES2[k];
        const j = (move[cb + m] * N_SLICE2 + frMove[sb + m]) * 2 + PARITY_MOVE[parity][m];
        if (table[j] === 255) {
          table[j] = d;
          queue[qt++] = j;
        }
      }
    }
    return table;
  };
  T.sliceURFtoDLFParity = bfsPhase2(T.URFtoDLF);
  T.sliceURtoDFParity = bfsPhase2(T.URtoDF);
  // Combined flip+twist distance (phase 1): max of the pairwise tables is a weaker bound than this joint one.
  {
    const NT = N_TWIST, size = N_FLIP * NT;
    const table = new Uint8Array(size).fill(255);
    table[0] = 0;
    const queue = new Int32Array(size);
    let qh = 0, qt = 0;
    queue[qt++] = 0;
    while (qh < qt) {
      const i = queue[qh++];
      const flip = (i / NT) | 0, twist = i % NT;
      const d = table[i] + 1;
      const fb = flip * 18, tb = twist * 18;
      for (let m = 0; m < 18; m++) {
        const j = T.flip[fb + m] * NT + T.twist[tb + m];
        if (table[j] === 255) {
          table[j] = d;
          queue[qt++] = j;
        }
      }
    }
    T.flipTwist = table;
  }
  T.ready = true;
}

// ---------------------------------------------------------------- the search
const PARITY_FLAT = Int8Array.from([...PARITY_MOVE[0], ...PARITY_MOVE[1]]);
const FACE_OF = Int8Array.from({ length: 18 }, (_, m) => (m / 3) | 0);

/** Phase-1 distance lower bound of a (flip, twist, slice) coordinate: max of the three pairwise tables. */
export function dist1Of(flip, twist, slice) {
  initTables();
  const a = T.sliceFlip[495 * flip + slice];
  const b = T.sliceTwist[495 * twist + slice];
  const c = T.flipTwist[flip * 2187 + twist];
  return Math.max(a, b, c);
}

/** The coordinates solve() reads from a cube, plus its phase-1 distance bound (for budget allocation). */
export function coordsOf(cube) {
  initTables();
  const frtobr = COORD.FRtoBR.get(cube);
  const flip = COORD.flip.get(cube);
  const twist = COORD.twist.get(cube);
  const slice = (frtobr / 24) | 0;
  return {
    flip, twist, frtobr, slice,
    parity: cornerParity(cube),
    urftodlf: COORD.URFtoDLF.get(cube),
    urtoul: COORD.URtoUL.get(cube),
    ubtodf: COORD.UBtoDF.get(cube),
    dist1: dist1Of(flip, twist, slice),
  };
}

/**
 * Two-phase search: phase 1 by iterative deepening on its exact depth to the subgroup <U, D, R2, F2, L2, B2>,
 * then for each phase-1 leaf the shortest phase 2 inside the moves left to beat the incumbent. Children whose
 * phase-1 distance bound exceeds the depth left are pruned before they consume budget, so `nodes` counts only
 * expanding nodes. Deterministic: it counts nodes, never the clock.
 */
export function solve(cube, { nodes = Infinity, beat = 23 } = {}) {
  initTables();
  const tFlip = T.flip, tTwist = T.twist, tFR = T.FRtoBR, tSM = T.sliceMove;
  const tSF = T.sliceFlip, tST = T.sliceTwist, tFT = T.flipTwist;
  const tURF = T.URFtoDLF, tURDF = T.URtoDF, tURUL = T.URtoUL, tUBDF = T.UBtoDF, tMerge = T.merge;
  const tP2a = T.sliceURtoDFParity, tP2b = T.sliceURFtoDLFParity;
  const c0 = coordsOf(cube);
  const path = new Int8Array(64);
  let best = null;
  let bestLen = beat;
  let spent = 0;
  let stop = false;

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodes) { stop = true; return false; }
    if (togo === 0) {
      const x = tP2a[(24 * urtodf + frtobr) * 2 + parity];
      const y = tP2b[(24 * urftodlf + frtobr) * 2 + parity];
      return x === 0 && y === 0;
    }
    const next = NEXT2[last];
    const aBase = urtodf * 18, bBase = urftodlf * 18, fBase = frtobr * 18, pBase = parity * 18;
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      const nudf = tURDF[aBase + m], nurf = tURF[bBase + m], nfr = tFR[fBase + m], np = PARITY_FLAT[pBase + m];
      const x = tP2a[(24 * nudf + nfr) * 2 + np];
      const y = tP2b[(24 * nurf + nfr) * 2 + np];
      if ((x > y ? x : y) > togo - 1) continue;
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, nudf, nurf, nfr, np, FACE_OF[m])) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urftodlf = c0.urftodlf, frtobr = c0.frtobr, parity = c0.parity, urtoul = c0.urtoul, ubtodf = c0.ubtodf;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = tURF[urftodlf * 18 + m];
      frtobr = tFR[frtobr * 18 + m];
      parity = PARITY_FLAT[parity * 18 + m];
      urtoul = tURUL[urtoul * 18 + m];
      ubtodf = tUBDF[ubtodf * 18 + m];
    }
    const urtodf = tMerge[urtoul * 336 + ubtodf];
    if (urtodf < 0) return;
    const last = d1 === 0 ? 6 : FACE_OF[path[d1 - 1]];
    const x = tP2a[(24 * urtodf + frtobr) * 2 + parity];
    const y = tP2b[(24 * urftodlf + frtobr) * 2 + parity];
    const d2min = x > y ? x : y;
    if (d1 + d2min >= bestLen) return;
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
    if (++spent > nodes) { stop = true; return; }
    if (togo === 0) {
      // The pre-prune below guarantees dist1 === 0 here; a phase-1 path ending in a phase-2 move is the
      // shorter path to the same leaf with that move counted in phase 2, so it is skipped.
      if (depth === 0 || !IN_MOVES2[path[depth - 1]]) startPhase2(depth);
      return;
    }
    if (depth + togo >= bestLen) return;
    const next = NEXT1[last];
    const flipBase = flip * 18, twistBase = twist * 18, sliceBase = slice * 18;
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      const nf = tFlip[flipBase + m], nt = tTwist[twistBase + m], ns = tSM[sliceBase + m];
      let d1c = tSF[495 * nf + ns];
      const b = tST[495 * nt + ns];
      if (b > d1c) d1c = b;
      const c = tFT[nf * 2187 + nt];
      if (c > d1c) d1c = c;
      if (d1c > togo - 1) continue;
      path[depth] = m;
      phase1(depth + 1, togo - 1, nf, nt, ns, FACE_OF[m]);
      if (stop) return;
    }
  }

  for (let d1 = c0.dist1; d1 < bestLen && d1 <= 16 && !stop; d1++)
    phase1(0, d1, c0.flip, c0.twist, c0.slice, 6);
  return { moves: best, nodes: Math.min(spent, nodes) };
}
