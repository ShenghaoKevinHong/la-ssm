/* SSM_Builder lite: the computations, in plain JavaScript (runs in a Web Worker; also loaded by the Node check).
 *
 * Rotation-and-stretch model (log stretch) as in SSM_Builder's ssm_core.RSModel:
 *   per triangle  f = base + sum_q z_q mode_q            (9 numbers: rotation vector, log stretch as sym6)
 *                 F = Rm exp(rotvec) * expm(stretch)
 *   nodes         L x = b(F)   (cotangent Laplacian of the mean shape), solved by conjugate gradients with a
 *                 two-level preconditioner (Jacobi + one value per surface patch); shifted to the mean shape's centre.
 * Linear PCA model (ssm_core.LinearModel, optional): nodes = mean + sum_q z_q mode_q, no solve.
 * Wall thickness: joint model of ssm_joint ("Recommended" coupling): b_t = C^T z (+ Hc eps), log thickness modes.
 * Properties: ssm_props.Properties.measure and Control.solve, the same steps and limits.
 */
(function (G) {
  "use strict";
  const R2 = Math.SQRT1_2;

  function make(meta, mesh, tri, thick) {
    const N = meta.N, T = meta.T, K = meta.K;
    const M = { meta, N, T, K, modes: new Array(K).fill(null), tris: mesh.tris, ref: mesh.ref, region: mesh.region, patch: mesh.patch };
    // per-triangle constants
    const Rm = new Float64Array(9 * T), base = new Float64Array(9 * T), q = tri.quat, b = tri.base, bs = meta.base_scale;
    for (let t = 0; t < T; t++) {
      let x = q[4 * t] / 32767, y = q[4 * t + 1] / 32767, z = q[4 * t + 2] / 32767, w = q[4 * t + 3] / 32767;
      const n = Math.hypot(x, y, z, w); x /= n; y /= n; z /= n; w /= n;
      const o = 9 * t;
      Rm[o] = 1 - 2 * (y * y + z * z); Rm[o + 1] = 2 * (x * y - z * w); Rm[o + 2] = 2 * (x * z + y * w);
      Rm[o + 3] = 2 * (x * y + z * w); Rm[o + 4] = 1 - 2 * (x * x + z * z); Rm[o + 5] = 2 * (y * z - x * w);
      Rm[o + 6] = 2 * (x * z - y * w); Rm[o + 7] = 2 * (y * z + x * w); Rm[o + 8] = 1 - 2 * (x * x + y * y);
      for (let c = 0; c < 9; c++) base[o + c] = b[o + c] * bs[c];
    }
    M.Rm = Rm; M.base = base;
    // edges of the right-hand side and the cotangent Laplacian (ssm_core.RSModel.__init__)
    const P = mesh.ref, tr = mesh.tris;
    const ea = new Int32Array(3 * T), eb = new Int32Array(3 * T), ew = new Float64Array(3 * T), ev = new Float64Array(9 * T);
    for (let t = 0; t < T; t++) {
      const i = tr[3 * t], j = tr[3 * t + 1], k = tr[3 * t + 2], sets = [[i, j, k], [j, k, i], [k, i, j]];
      for (let s = 0; s < 3; s++) {
        const [a, bb, c] = sets[s], e = 3 * t + s;
        const ux = P[3 * a] - P[3 * c], uy = P[3 * a + 1] - P[3 * c + 1], uz = P[3 * a + 2] - P[3 * c + 2];
        const vx = P[3 * bb] - P[3 * c], vy = P[3 * bb + 1] - P[3 * c + 1], vz = P[3 * bb + 2] - P[3 * c + 2];
        const cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
        ea[e] = a; eb[e] = bb; ew[e] = 0.5 * (ux * vx + uy * vy + uz * vz) / Math.max(Math.hypot(cx, cy, cz), 1e-12);
        ev[3 * e] = P[3 * a] - P[3 * bb]; ev[3 * e + 1] = P[3 * a + 1] - P[3 * bb + 1]; ev[3 * e + 2] = P[3 * a + 2] - P[3 * bb + 2];
      }
    }
    M.ea = ea; M.eb = eb; M.ew = ew; M.ev = ev;
    buildL(M); buildCoarse(M);
    let mx = 0, my = 0, mz = 0;
    for (let i = 0; i < N; i++) { mx += P[3 * i]; my += P[3 * i + 1]; mz += P[3 * i + 2]; }
    M.refMean = [mx / N, my / N, mz / N];
    // thickness
    M.tmean = thick.mean; M.t8 = thick.modes; M.tscale = meta.thickness.scale; M.kt = meta.thickness.kt;
    // properties
    setupProps(M);
    M.lastX = Float64Array.from(P);                 // first solve starts from the mean shape
    for (let i = 0; i < 3 * N; i++) M.lastX[i] -= M.refMean[i % 3];
    setModel(M, "rs_log");
    return M;
  }

  function addMode(M, q, data) { M.modes[q] = data; }

  /* Linear PCA model (ssm_core.LinearModel): node displacement per +1 sd, int16 (K, N, 3) with one scale per mode. */
  function addLinear(M, data) { M.lin = data; }

  /* Which model builds the shapes: "rs_log" (default) or "linear". Property slopes and thickness coupling follow the model. */
  function setModel(M, key) {
    const ms = M.meta.models;
    if (key === "linear" && !M.lin) throw new Error("the linear model is not loaded yet");
    M.kind = key; M.cur = ms ? ms[key] : { J: M.meta.props.J, C: M.meta.thickness.C, Hc: M.meta.thickness.Hc };
  }

  function sampleLinear(M, z) {
    const t0 = now(), N = M.N, P = Float32Array.from(M.ref), sc = M.cur.mode_scale, L = M.lin, n3 = 3 * N;
    for (let q = 0; q < M.K; q++) {
      const s = (z[q] || 0) * sc[q], o = q * n3; if (!s) continue;
      for (let i = 0; i < n3; i++) P[i] += s * L[o + i];
    }
    return { P, its: 0, ms: now() - t0 };
  }

  function buildL(M) {
    const N = M.N, E = M.ea.length, cnt = new Int32Array(N + 1);
    for (let e = 0; e < E; e++) { cnt[M.ea[e] + 1] += 2; cnt[M.eb[e] + 1] += 2; }
    for (let i = 0; i < N; i++) cnt[i + 1] += cnt[i];
    const col = new Int32Array(cnt[N]), val = new Float64Array(cnt[N]), pos = cnt.slice(0, N);
    for (let e = 0; e < E; e++) {
      const a = M.ea[e], b = M.eb[e], w = M.ew[e];
      col[pos[a]] = a; val[pos[a]++] = w; col[pos[a]] = b; val[pos[a]++] = -w;
      col[pos[b]] = b; val[pos[b]++] = w; col[pos[b]] = a; val[pos[b]++] = -w;
    }
    // merge duplicates per row
    const rp = new Int32Array(N + 1), c2 = [], v2 = [];
    const diag = new Float64Array(N);
    let nnz = 0; const cc = new Int32Array(64), vv = new Float64Array(64);
    const rowCol = [], rowVal = [];
    for (let i = 0; i < N; i++) {
      const s = cnt[i], e = cnt[i + 1], m = new Map();
      for (let k = s; k < e; k++) m.set(col[k], (m.get(col[k]) || 0) + val[k]);
      const keys = Array.from(m.keys()).sort((x, y) => x - y);
      for (const k of keys) { rowCol.push(k); rowVal.push(m.get(k)); if (k === i) diag[i] = m.get(k); }
      nnz += keys.length; rp[i + 1] = nnz;
    }
    M.Lp = rp; M.Lc = Int32Array.from(rowCol); M.Lv = Float64Array.from(rowVal); M.diag = diag;
  }

  function buildCoarse(M) {
    const N = M.N, p = M.patch, c = M.meta.patches, Gm = new Float64Array(c * c);
    for (let i = 0; i < N; i++) for (let k = M.Lp[i]; k < M.Lp[i + 1]; k++) Gm[p[i] * c + p[M.Lc[k]]] += M.Lv[k];
    let tr = 0; for (let a = 0; a < c; a++) tr += Gm[a * c + a];
    for (let a = 0; a < c; a++) Gm[a * c + a] += 1e-8 * tr / c;
    // Cholesky (lower, in place)
    for (let j = 0; j < c; j++) {
      let s = Gm[j * c + j];
      for (let k = 0; k < j; k++) s -= Gm[j * c + k] * Gm[j * c + k];
      const d = Math.sqrt(Math.max(s, 1e-300)); Gm[j * c + j] = d;
      for (let i = j + 1; i < c; i++) {
        let t = Gm[i * c + j];
        for (let k = 0; k < j; k++) t -= Gm[i * c + k] * Gm[j * c + k];
        Gm[i * c + j] = t / d;
      }
    }
    M.Gc = Gm; M.nc = c;
  }

  function spmv3(M, x, y) {
    const N = M.N, rp = M.Lp, cl = M.Lc, v = M.Lv;
    for (let i = 0; i < N; i++) {
      let s0 = 0, s1 = 0, s2 = 0;
      for (let k = rp[i], e = rp[i + 1]; k < e; k++) { const j = 3 * cl[k], w = v[k]; s0 += w * x[j]; s1 += w * x[j + 1]; s2 += w * x[j + 2]; }
      y[3 * i] = s0; y[3 * i + 1] = s1; y[3 * i + 2] = s2;
    }
  }

  function precond(M, r, z, rc) {
    const N = M.N, p = M.patch, c = M.nc, Gm = M.Gc, d = M.diag;
    rc.fill(0);
    for (let i = 0; i < N; i++) { const o = 3 * p[i]; rc[o] += r[3 * i]; rc[o + 1] += r[3 * i + 1]; rc[o + 2] += r[3 * i + 2]; }
    for (let col = 0; col < 3; col++) {          // G y = rc, column col
      for (let i = 0; i < c; i++) { let s = rc[3 * i + col]; for (let k = 0; k < i; k++) s -= Gm[i * c + k] * rc[3 * k + col]; rc[3 * i + col] = s / Gm[i * c + i]; }
      for (let i = c - 1; i >= 0; i--) { let s = rc[3 * i + col]; for (let k = i + 1; k < c; k++) s -= Gm[k * c + i] * rc[3 * k + col]; rc[3 * i + col] = s / Gm[i * c + i]; }
    }
    for (let i = 0; i < N; i++) {
      const o = 3 * p[i], w = 1 / d[i];
      z[3 * i] = r[3 * i] * w + rc[o]; z[3 * i + 1] = r[3 * i + 1] * w + rc[o + 1]; z[3 * i + 2] = r[3 * i + 2] * w + rc[o + 2];
    }
  }

  function pcg(M, b, x, tol, maxit) {
    const n = 3 * M.N, r = new Float64Array(n), z = new Float64Array(n), p = new Float64Array(n), Ap = new Float64Array(n), rc = new Float64Array(3 * M.nc);
    const mb = [0, 0, 0];
    for (let i = 0; i < n; i += 3) { mb[0] += b[i]; mb[1] += b[i + 1]; mb[2] += b[i + 2]; }
    for (let c = 0; c < 3; c++) mb[c] /= M.N;
    for (let i = 0; i < n; i += 3) { b[i] -= mb[0]; b[i + 1] -= mb[1]; b[i + 2] -= mb[2]; }
    const nb = [0, 0, 0];
    for (let i = 0; i < n; i++) nb[i % 3] += b[i] * b[i];
    for (let c = 0; c < 3; c++) nb[c] = Math.sqrt(nb[c]) || 1;
    spmv3(M, x, Ap);
    for (let i = 0; i < n; i++) r[i] = b[i] - Ap[i];
    precond(M, r, z, rc); p.set(z);
    let rz = dot3(r, z), it = 0;
    for (; it < maxit; it++) {
      const rn = dot3(r, r);
      if (Math.max(Math.sqrt(rn[0]) / nb[0], Math.sqrt(rn[1]) / nb[1], Math.sqrt(rn[2]) / nb[2]) < tol) break;
      spmv3(M, p, Ap);
      const pAp = dot3(p, Ap), al = [rz[0] / pAp[0], rz[1] / pAp[1], rz[2] / pAp[2]];
      for (let i = 0; i < n; i += 3) {
        x[i] += al[0] * p[i]; x[i + 1] += al[1] * p[i + 1]; x[i + 2] += al[2] * p[i + 2];
        r[i] -= al[0] * Ap[i]; r[i + 1] -= al[1] * Ap[i + 1]; r[i + 2] -= al[2] * Ap[i + 2];
      }
      precond(M, r, z, rc);
      const rzn = dot3(r, z), be = [rzn[0] / rz[0], rzn[1] / rz[1], rzn[2] / rz[2]];
      for (let i = 0; i < n; i += 3) { p[i] = z[i] + be[0] * p[i]; p[i + 1] = z[i + 1] + be[1] * p[i + 1]; p[i + 2] = z[i + 2] + be[2] * p[i + 2]; }
      rz = rzn;
    }
    return it;
  }

  function dot3(a, b) {
    let s0 = 0, s1 = 0, s2 = 0;
    for (let i = 0; i < a.length; i += 3) { s0 += a[i] * b[i]; s1 += a[i + 1] * b[i + 1]; s2 += a[i + 2] * b[i + 2]; }
    return [s0, s1, s2];
  }

  // symmetric 3x3 eigen decomposition (cyclic Jacobi); A = [a00,a01,a02,a11,a12,a22] -> exp(A) written to out (9, row major)
  function expSym(a00, a01, a02, a11, a12, a22, out) {
    const A = [a00, a01, a02, a01, a11, a12, a02, a12, a22], V = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    for (let sweep = 0; sweep < 12; sweep++) {
      const off = A[1] * A[1] + A[2] * A[2] + A[5] * A[5];
      if (off < 1e-30) break;
      for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
        const apq = A[3 * p + q];
        if (Math.abs(apq) < 1e-300) continue;
        const app = A[3 * p + p], aqq = A[3 * q + q], th = (aqq - app) / (2 * apq);
        const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1)), c = 1 / Math.sqrt(t * t + 1), s = t * c;
        for (let k = 0; k < 3; k++) {                       // A = J^T A J
          const akp = A[3 * k + p], akq = A[3 * k + q];
          A[3 * k + p] = c * akp - s * akq; A[3 * k + q] = s * akp + c * akq;
        }
        for (let k = 0; k < 3; k++) {
          const apk = A[3 * p + k], aqk = A[3 * q + k];
          A[3 * p + k] = c * apk - s * aqk; A[3 * q + k] = s * apk + c * aqk;
        }
        for (let k = 0; k < 3; k++) {
          const vkp = V[3 * k + p], vkq = V[3 * k + q];
          V[3 * k + p] = c * vkp - s * vkq; V[3 * k + q] = s * vkp + c * vkq;
        }
      }
    }
    const e0 = Math.exp(A[0]), e1 = Math.exp(A[4]), e2 = Math.exp(A[8]);
    for (let i = 0; i < 3; i++) for (let j = i; j < 3; j++) {
      const v = V[3 * i] * e0 * V[3 * j] + V[3 * i + 1] * e1 * V[3 * j + 1] + V[3 * i + 2] * e2 * V[3 * j + 2];
      out[3 * i + j] = v; out[3 * j + i] = v;
    }
  }

  function gradients(M, z) {
    const T = M.T, f = Float64Array.from(M.base), ms = M.meta.mode_scale;
    for (let q = 0; q < M.K; q++) {
      const zq = z[q] || 0; if (!zq) continue;
      const m8 = M.modes[q]; if (!m8) throw new Error("mode " + (q + 1) + " is not loaded yet");
      const s = ms[q].map(v => v * zq);
      for (let t = 0, o = 0; t < T; t++, o += 9) for (let c = 0; c < 9; c++) f[o + c] += s[c] * m8[o + c];
    }
    const F = new Float64Array(9 * T), E = new Float64Array(9), Sx = new Float64Array(9), Rm = M.Rm;
    for (let t = 0, o = 0; t < T; t++, o += 9) {
      const rx = f[o], ry = f[o + 1], rz = f[o + 2], th = Math.hypot(rx, ry, rz);
      let a, b;
      if (th < 1e-8) { a = 1 - th * th / 6; b = 0.5 - th * th / 24; } else { a = Math.sin(th) / th; b = (1 - Math.cos(th)) / (th * th); }
      // Rodrigues: E = I + a K + b K^2
      E[0] = 1 - b * (ry * ry + rz * rz); E[1] = -a * rz + b * rx * ry; E[2] = a * ry + b * rx * rz;
      E[3] = a * rz + b * rx * ry; E[4] = 1 - b * (rx * rx + rz * rz); E[5] = -a * rx + b * ry * rz;
      E[6] = -a * ry + b * rx * rz; E[7] = a * rx + b * ry * rz; E[8] = 1 - b * (rx * rx + ry * ry);
      expSym(f[o + 3], f[o + 6] * R2, f[o + 7] * R2, f[o + 4], f[o + 8] * R2, f[o + 5], Sx);
      // R = Rm E ; F = R Sx
      for (let i = 0; i < 3; i++) {
        const r0 = Rm[o + 3 * i] * E[0] + Rm[o + 3 * i + 1] * E[3] + Rm[o + 3 * i + 2] * E[6];
        const r1 = Rm[o + 3 * i] * E[1] + Rm[o + 3 * i + 1] * E[4] + Rm[o + 3 * i + 2] * E[7];
        const r2 = Rm[o + 3 * i] * E[2] + Rm[o + 3 * i + 1] * E[5] + Rm[o + 3 * i + 2] * E[8];
        F[o + 3 * i] = r0 * Sx[0] + r1 * Sx[3] + r2 * Sx[6];
        F[o + 3 * i + 1] = r0 * Sx[1] + r1 * Sx[4] + r2 * Sx[7];
        F[o + 3 * i + 2] = r0 * Sx[2] + r1 * Sx[5] + r2 * Sx[8];
      }
    }
    return F;
  }

  function rhs(M, F) {
    const b = new Float64Array(3 * M.N), E = M.ea.length;
    for (let e = 0; e < E; e++) {
      const o = 9 * ((e / 3) | 0), w = M.ew[e], x = M.ev[3 * e], y = M.ev[3 * e + 1], z = M.ev[3 * e + 2];
      const g0 = w * (F[o] * x + F[o + 1] * y + F[o + 2] * z), g1 = w * (F[o + 3] * x + F[o + 4] * y + F[o + 5] * z), g2 = w * (F[o + 6] * x + F[o + 7] * y + F[o + 8] * z);
      const a = 3 * M.ea[e], c = 3 * M.eb[e];
      b[a] += g0; b[a + 1] += g1; b[a + 2] += g2; b[c] -= g0; b[c + 1] -= g1; b[c + 2] -= g2;
    }
    return b;
  }

  /* The nodes of the shape with coefficients z (sd per mode). Warm start from the last shape. */
  function sample(M, z, tol) {
    if (M.kind === "linear") return sampleLinear(M, z);
    const t0 = now();
    const F = gradients(M, z), b = rhs(M, F), N = M.N;
    const x = M.lastX ? Float64Array.from(M.lastX) : new Float64Array(3 * N);
    const its = pcg(M, b, x, tol || 3e-4, 3000);
    M.lastX = Float64Array.from(x);
    const m = [0, 0, 0];
    for (let i = 0; i < 3 * N; i += 3) { m[0] += x[i]; m[1] += x[i + 1]; m[2] += x[i + 2]; }
    const P = new Float32Array(3 * N);
    for (let i = 0; i < 3 * N; i += 3) for (let c = 0; c < 3; c++) P[i + c] = x[i + c] - m[c] / N + M.refMean[c];
    return { P, its, ms: now() - t0 };
  }

  function now() { return (typeof performance !== "undefined" ? performance : Date).now(); }

  /* Wall thickness for shape coefficients z: the model's expected map, or the random draw with eps (ssm_thick.expected / random). */
  function thickness(M, z, eps, expected) {
    const th = M.cur, kt = M.kt, K = M.K, bt = new Float64Array(kt), bound = M.meta.bound;
    for (let j = 0; j < kt; j++) { let s = 0; for (let q = 0; q < K; q++) s += th.C[q][j] * (z[q] || 0); bt[j] = s; }
    if (!expected) {
      for (let j = 0; j < kt; j++) { let s = 0; for (let l = 0; l < kt; l++) s += th.Hc[j][l] * eps[l]; bt[j] = Math.min(bound, Math.max(-bound, bt[j] + s)); }
    }
    const N = M.N, L = Float64Array.from(M.tmean), t = new Float32Array(N);
    for (let j = 0; j < kt; j++) {
      const s = bt[j] * M.tscale[j], o = j * N, m8 = M.t8;
      if (s) for (let i = 0; i < N; i++) L[i] += s * m8[o + i];
    }
    for (let i = 0; i < N; i++) t[i] = Math.exp(L[i]);
    return t;
  }

  // ------------------------------------------------------------------ properties (ssm_props)
  function setupProps(M) {
    const pr = M.meta.props, laa = pr.laa, loc = new Map();
    laa.forEach((g, i) => loc.set(g, i));
    const n = laa.length, adj = Array.from({ length: n }, () => []);
    const eg = pr.el.map(([a, b]) => [loc.get(a), loc.get(b), a, b]);
    eg.forEach(([i, j], k) => { adj[i].push([j, k]); adj[j].push([i, k]); });
    M.pr = { laa, n, adj, eg, ost: pr.ost, mv: pr.mv, vein: pr.vein, FX: pr.frame[0], FY: pr.frame[1], FZ: pr.frame[2],
             periodic: pr.periodic, tol: pr.tol, names: pr.names };
  }

  function dijkstraMulti(n, adj, w, src) {
    const d = new Float64Array(n).fill(Infinity), heap = [];
    const push = (v, k) => { heap.push([k, v]); let i = heap.length - 1; while (i > 0) { const p = (i - 1) >> 1; if (heap[p][0] <= heap[i][0]) break; [heap[p], heap[i]] = [heap[i], heap[p]]; i = p; } };
    const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let i = 0; for (;;) { const l = 2 * i + 1, r = l + 1; let m = i; if (l < heap.length && heap[l][0] < heap[m][0]) m = l; if (r < heap.length && heap[r][0] < heap[m][0]) m = r; if (m === i) break; [heap[m], heap[i]] = [heap[i], heap[m]]; i = m; } } return top; };
    for (const s of src) { d[s] = 0; push(s, 0); }
    while (heap.length) {
      const [k, v] = pop(); if (k > d[v]) continue;
      for (const [u, e] of adj[v]) { const nk = k + w[e]; if (nk < d[u]) { d[u] = nk; push(u, nk); } }
    }
    return d;
  }

  const DEG = 180 / Math.PI, clip1 = v => Math.max(-1, Math.min(1, v));

  function measure(M, P) {
    const pr = M.pr, n = pr.n, w = new Float64Array(pr.eg.length);
    pr.eg.forEach(([, , a, b], k) => { w[k] = Math.hypot(P[3 * a] - P[3 * b], P[3 * a + 1] - P[3 * b + 1], P[3 * a + 2] - P[3 * b + 2]); });
    const d = dijkstraMulti(n, pr.adj, w, pr.ost);
    let L = 0; for (let i = 0; i < n; i++) { if (!isFinite(d[i])) d[i] = 0; if (d[i] > L) L = d[i]; }
    const X = i => [P[3 * pr.laa[i]], P[3 * pr.laa[i] + 1], P[3 * pr.laa[i] + 2]];
    const c0 = [0, 0, 0]; pr.ost.forEach(i => { const x = X(i); for (let c = 0; c < 3; c++) c0[c] += x[c] / pr.ost.length; });
    let D = 0; pr.ost.forEach(i => { const x = X(i); D += Math.hypot(x[0] - c0[0], x[1] - c0[1], x[2] - c0[2]); }); D = 2 * D / pr.ost.length;
    const cen = (a, b) => { const s = [0, 0, 0]; let k = 0; for (let i = 0; i < n; i++) if (d[i] >= a * L && d[i] <= b * L) { const x = X(i); s[0] += x[0]; s[1] += x[1]; s[2] += x[2]; k++; } return k ? s.map(v => v / k) : c0.slice(); };
    const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]], dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2], nrm = a => Math.hypot(a[0], a[1], a[2]);
    const a1 = sub(cen(0.30, 0.40), c0), a2 = sub(cen(0.85, 1.0), cen(0.50, 0.60));
    const bend = Math.acos(clip1(dot(a1, a2) / (nrm(a1) * nrm(a2) + 1e-12))) * DEG;
    const f = [L, D, L / Math.max(D, 1e-9), bend], ax = {};
    const mean = ids => { const s = [0, 0, 0]; ids.forEach(i => { s[0] += P[3 * i]; s[1] += P[3 * i + 1]; s[2] += P[3 * i + 2]; }); return s.map(v => v / ids.length); };
    for (const name of ["RSPV", "RIPV", "LSPV", "LIPV"]) {
      const [ring, rim] = pr.vein[name]; let a = sub(mean(rim), mean(ring)); const l = Math.max(nrm(a), 1e-12); a = a.map(v => v / l); ax[name] = a;
      const lat = name[0] === "L" ? dot(a, pr.FX) : -dot(a, pr.FX);
      f.push(Math.asin(clip1(dot(a, pr.FZ))) * DEG, Math.atan2(dot(a, pr.FY), lat) * DEG);
    }
    for (const [p, q] of [["RSPV", "RIPV"], ["LSPV", "LIPV"]]) f.push(Math.acos(clip1(dot(ax[p], ax[q]))) * DEG);
    return f;
  }

  function pdiff(M, a, b, idx) {
    return a.map((v, i) => { const d = v - b[i], per = M.pr.periodic[idx ? idx[i] : i]; return per ? (((d + 180) % 360) + 360) % 360 - 180 : d; });
  }

  // min |A z - b|^2 with lo <= z <= hi, through H = A^T A, g = A^T b (projected Newton on the free variables)
  function boxLS(H, g, k, lo, hi, z0) {
    let z = z0.map(v => Math.min(hi, Math.max(lo, v)));
    const obj = z => { let s = 0; for (let i = 0; i < k; i++) { let h = 0; for (let j = 0; j < k; j++) h += H[i][j] * z[j]; s += 0.5 * z[i] * h - g[i] * z[i]; } return s; };
    for (let it = 0; it < 200; it++) {
      const gr = []; for (let i = 0; i < k; i++) { let h = -g[i]; for (let j = 0; j < k; j++) h += H[i][j] * z[j]; gr.push(h); }
      const free = []; for (let i = 0; i < k; i++) if (!((z[i] <= lo + 1e-12 && gr[i] > 0) || (z[i] >= hi - 1e-12 && gr[i] < 0))) free.push(i);
      if (!free.length) break;
      const m = free.length, A = free.map(i => free.map(j => H[i][j])), r = free.map(i => -gr[i]);
      const dz = solveDense(A, r, m);
      let step = 1, f0 = obj(z), zn;
      for (let ls = 0; ls < 30; ls++) {
        zn = z.slice(); free.forEach((i, a) => { zn[i] = Math.min(hi, Math.max(lo, z[i] + step * dz[a])); });
        if (obj(zn) <= f0 + 1e-15) break; step /= 2;
      }
      let ch = 0; for (let i = 0; i < k; i++) ch = Math.max(ch, Math.abs(zn[i] - z[i]));
      z = zn; if (ch < 1e-12) break;
    }
    return z;
  }

  function solveDense(A, b, n) {
    A = A.map(r => r.slice()); b = b.slice();
    for (let c = 0; c < n; c++) {
      let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r;
      [A[c], A[p]] = [A[p], A[c]]; [b[c], b[p]] = [b[p], b[c]];
      const d = A[c][c] || 1e-300;
      for (let r = c + 1; r < n; r++) { const f = A[r][c] / d; if (!f) continue; for (let k = c; k < n; k++) A[r][k] -= f * A[c][k]; b[r] -= f * b[c]; }
    }
    const x = new Array(n).fill(0);
    for (let r = n - 1; r >= 0; r--) { let s = b[r]; for (let k = r + 1; k < n; k++) s -= A[r][k] * x[k]; x[r] = s / (A[r][r] || 1e-300); }
    return x;
  }

  /* ssm_props.Control.solve: coefficients as close as possible to z_random whose shape has the wanted properties. */
  function solveProps(M, targets, zRandom, onRound) {
    const pr = M.meta.props, k = M.K, bound = M.meta.bound, maxRounds = pr.max_rounds, maxStep = 1.5, weight = 100;
    const idx = Object.keys(targets).map(Number).sort((a, b) => a - b), t = idx.map(i => targets[i]), tol = idx.map(i => pr.tol[i]);
    const zr = zRandom.slice(0, k); let z = zr.slice(); const J = idx.map(i => M.cur.J[i].slice());
    let best = null, fPrev = null, dz = null, stall = 0, rnd = 0;
    for (rnd = 0; rnd <= maxRounds; rnd++) {
      const s = sample(M, z); const f = measure(M, s.P);
      const fi = idx.map(i => f[i]), r = pdiff(M, t, fi, idx); const err = Math.max(...r.map((v, a) => Math.abs(v / tol[a])));
      if (onRound) onRound(rnd, err, s);
      if (best === null || err < best.err - 1e-9) { best = { err, z: z.slice(), P: s.P, f, rnd }; stall = 0; } else stall++;
      if (err <= 1 || rnd === maxRounds || stall >= 4) break;
      if (dz && dz.reduce((a, v) => a + v * v, 0) > 1e-10) {          // Broyden update of the slopes
        const dd = dz.reduce((a, v) => a + v * v, 0), df = pdiff(M, fi, fPrev, idx);
        for (let a = 0; a < idx.length; a++) { let jd = 0; for (let q = 0; q < k; q++) jd += J[a][q] * dz[q]; const u = (df[a] - jd) / dd; for (let q = 0; q < k; q++) J[a][q] += u * dz[q]; }
      }
      // A = [weight J / tol ; I], b = [weight (r + J z) / tol ; zr]
      const H = Array.from({ length: k }, () => new Array(k).fill(0)), g = new Array(k).fill(0);
      for (let a = 0; a < idx.length; a++) {
        const row = J[a].map(v => weight * v / tol[a]); let jz = 0; for (let q = 0; q < k; q++) jz += J[a][q] * z[q];
        const ba = weight * (r[a] + jz) / tol[a];
        for (let i = 0; i < k; i++) { g[i] += row[i] * ba; for (let j = 0; j < k; j++) H[i][j] += row[i] * row[j]; }
      }
      for (let i = 0; i < k; i++) { H[i][i] += 1; g[i] += zr[i]; }
      const zn = boxLS(H, g, k, -bound, bound, z);
      dz = zn.map((v, i) => v - z[i]); const mx = Math.max(...dz.map(Math.abs)); const sc = maxStep / Math.max(maxStep, mx);
      dz = dz.map(v => v * sc); fPrev = fi; z = z.map((v, i) => v + dz[i]);
    }
    const got = idx.map(i => best.f[i]);
    return { z: best.z, P: best.P, f: best.f, got, wanted: t, index: idx, miss: pdiff(M, got, t, idx), met: best.err <= 1, rounds: best.rnd };
  }

  // ------------------------------------------------------------------ size and shape checks (ssm_core.Checker features, ssm_core.Quality)
  // Not here: the fold check and the cutting-triangle test of the desktop. Limits from meta.check (build_lite_check.py).
  function setupCheck(M) {
    const c = M.meta.check, T = M.T, N = M.N, tr = M.tris, rg = M.region;
    const cell = new Uint8Array(T);                 // ssm_core.cell_labels: the region when all three nodes share it, else body
    for (let t = 0; t < T; t++) { const a = rg[tr[3 * t]]; cell[t] = (a === rg[tr[3 * t + 1]] && a === rg[tr[3 * t + 2]]) ? a : 0; }
    const map = new Map(), p1 = [], p2 = [];        // pairs of triangles sharing an edge
    for (let t = 0; t < T; t++) for (let s = 0; s < 3; s++) {
      const i = tr[3 * t + s], j = tr[3 * t + (s + 1) % 3], key = Math.min(i, j) * N + Math.max(i, j), o = map.get(key);
      if (o === undefined) map.set(key, t); else { p1.push(o); p2.push(t); }
    }
    const area0 = triAreas(M.ref, tr, T), bandNodes = {};
    for (const r of c.bands) { const a = []; for (let i = 0; i < N; i++) if (rg[i] === r) a.push(i); bandNodes[r] = a; }
    M.chk = { c, cell, t1: Int32Array.from(p1), t2: Int32Array.from(p2), area0, bandNodes };
  }
  function triAreas(P, tr, T) {
    const a = new Float64Array(T);
    for (let t = 0; t < T; t++) {
      const i = 3 * tr[3 * t], j = 3 * tr[3 * t + 1], k = 3 * tr[3 * t + 2];
      const ux = P[j] - P[i], uy = P[j + 1] - P[i + 1], uz = P[j + 2] - P[i + 2], vx = P[k] - P[i], vy = P[k + 1] - P[i + 1], vz = P[k + 2] - P[i + 2];
      a[t] = 0.5 * Math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx);
    }
    return a;
  }
  function eig3(A) {                                  // eigenvalues of a symmetric 3x3 (Jacobi), ascending
    const a = A.slice();
    for (let sweep = 0; sweep < 50; sweep++) {
      const off = a[1] * a[1] + a[2] * a[2] + a[5] * a[5]; if (off < 1e-30) break;
      for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
        const pq = 3 * p + q; if (Math.abs(a[pq]) < 1e-300) continue;
        const th = (a[4 * q] - a[4 * p]) / (2 * a[pq]), t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1)), cs = 1 / Math.sqrt(t * t + 1), sn = t * cs;
        for (let k = 0; k < 3; k++) {                 // A <- J^T A J
          const akp = a[3 * k + p], akq = a[3 * k + q]; a[3 * k + p] = cs * akp - sn * akq; a[3 * k + q] = sn * akp + cs * akq;
        }
        for (let k = 0; k < 3; k++) {
          const apk = a[3 * p + k], aqk = a[3 * q + k]; a[3 * p + k] = cs * apk - sn * aqk; a[3 * q + k] = sn * apk + cs * aqk;
        }
      }
    }
    return [a[0], a[4], a[8]].sort((x, y) => x - y);
  }
  function aspect(P, idx) {                           // Quality.aspect: sqrt(second / largest eigenvalue of the covariance)
    let mx = 0, my = 0, mz = 0; const n = idx.length;
    for (const i of idx) { mx += P[3 * i]; my += P[3 * i + 1]; mz += P[3 * i + 2]; }
    mx /= n; my /= n; mz /= n;
    let xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
    for (const i of idx) {
      const x = P[3 * i] - mx, y = P[3 * i + 1] - my, z = P[3 * i + 2] - mz;
      xx += x * x; xy += x * y; xz += x * z; yy += y * y; yz += y * z; zz += z * z;
    }
    const w = eig3([xx, xy, xz, xy, yy, yz, xz, yz, zz]);
    return Math.sqrt(Math.max(w[1], 0) / w[2]);
  }
  function nearest(P, Q, S) {                         // distance from every node of Q to the nearest node of S
    const d = new Float64Array(Q.length);
    for (let a = 0; a < Q.length; a++) {
      const i = 3 * Q[a], x = P[i], y = P[i + 1], z = P[i + 2]; let best = Infinity;
      for (let b = 0; b < S.length; b++) {
        const j = 3 * S[b], dx = P[j] - x, dy = P[j + 1] - y, dz = P[j + 2] - z, e = dx * dx + dy * dy + dz * dz; if (e < best) best = e;
      }
      d[a] = Math.sqrt(best);
    }
    return d;
  }
  function check(M, P) {
    if (!M.meta.check) return null;
    if (!M.chk) setupCheck(M);
    const t0 = now(), K = M.chk, c = K.c, tr = M.tris, T = M.T;
    // size features (Checker.features): area per region, then the length of every ring and rim
    const ar = triAreas(P, tr, T), f = [0, 0, 0, 0, 0, 0];
    for (let t = 0; t < T; t++) f[K.cell[t]] += ar[t];
    for (const e of c.feat_edges) {
      let s = 0; for (let k = 0; k < e.length; k += 2) { const i = 3 * e[k], j = 3 * e[k + 1]; s += Math.hypot(P[i] - P[j], P[i + 1] - P[j + 1], P[i + 2] - P[j + 2]); }
      f.push(s);
    }
    const sizeOut = [];
    f.forEach((x, i) => { if (x < c.lo[i] || x > c.hi[i]) sizeOut.push(i); });
    // shape quality (Quality.metrics)
    const nrm = new Float64Array(3 * T);
    for (let t = 0; t < T; t++) {
      const i = 3 * tr[3 * t], j = 3 * tr[3 * t + 1], k = 3 * tr[3 * t + 2];
      const ux = P[j] - P[i], uy = P[j + 1] - P[i + 1], uz = P[j + 2] - P[i + 2], vx = P[k] - P[i], vy = P[k + 1] - P[i + 1], vz = P[k + 2] - P[i + 2];
      const s = 2 * ar[t] + 1e-12;
      nrm[3 * t] = (uy * vz - uz * vy) / s; nrm[3 * t + 1] = (uz * vx - ux * vz) / s; nrm[3 * t + 2] = (ux * vy - uy * vx) / s;
    }
    let sharp = 0;
    for (let p = 0; p < K.t1.length; p++) {
      const a = 3 * K.t1[p], b = 3 * K.t2[p];
      if (nrm[a] * nrm[b] + nrm[a + 1] * nrm[b + 1] + nrm[a + 2] * nrm[b + 2] < 0.5) sharp++;
    }
    let sliver = 0, shrunk = 0; const sin10 = Math.sin(10 * Math.PI / 180);
    for (let t = 0; t < T; t++) {
      const i = 3 * tr[3 * t], j = 3 * tr[3 * t + 1], k = 3 * tr[3 * t + 2];
      const la = Math.hypot(P[j] - P[k], P[j + 1] - P[k + 1], P[j + 2] - P[k + 2]), lb = Math.hypot(P[k] - P[i], P[k + 1] - P[i + 1], P[k + 2] - P[i + 2]),
        lc = Math.hypot(P[i] - P[j], P[i + 1] - P[j + 1], P[i + 2] - P[j + 2]);
      const lmax = Math.max(la, lb, lc), lmid = la + lb + lc - lmax - Math.min(la, lb, lc), prod = lmax * lmid;   // the two longest edges
      if (2 * ar[t] / (prod + 1e-12) < sin10) sliver++;
      if (ar[t] < 0.1 * K.area0[t]) shrunk++;
    }
    const m = [100 * sharp / K.t1.length, 100 * sliver / T, 100 * shrunk / T];
    for (const [, idx] of c.loops) m.push(aspect(P, idx));
    for (const r of c.bands) {
      const name = c.region_names[r], Q = K.bandNodes[r], d0 = nearest(P, Q, c.rings["ring_" + name]), d1 = nearest(P, Q, c.rims["rim_" + name]);
      let worst = 1.0;
      for (const [lo, hi] of [[0.2, 0.4], [0.4, 0.6], [0.6, 0.8]]) {
        const S = []; for (let a = 0; a < Q.length; a++) { const u = d0[a] / (d0[a] + d1[a] + 1e-9); if (u >= lo && u <= hi) S.push(Q[a]); }
        if (S.length > 20) worst = Math.min(worst, aspect(P, S));
      }
      m.push(worst);
    }
    const shapeOut = [];
    m.forEach((x, i) => { if (i < 3 ? x > c.q_hi[i] : x < c.q_lo[i - 3]) shapeOut.push(i); });
    return { pass: !sizeOut.length && !shapeOut.length, features: f, metrics: m,
             sizeOut: sizeOut.map(i => c.feat_names[i]), shapeOut: shapeOut.map(i => c.q_names[i]), ms: now() - t0 };
  }

  G.LiteCore = { make, addMode, addLinear, setModel, sample, thickness, measure, solveProps, gradients, check };
})(typeof self !== "undefined" ? self : globalThis);
