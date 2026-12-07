/* SSM_Builder lite: loads the model data and builds shapes, off the page's main thread. */
importScripts("lite_core.js?v=20261207b");
const DATA = "data/";
let M = null, meta = null;

async function bin(name) {
  const r = await fetch(DATA + name);
  if (!r.ok) throw new Error(name + ": HTTP " + r.status);
  const u = new Uint8Array(await r.arrayBuffer());
  if (u[0] === 0x1f && u[1] === 0x8b) {           // gzip file (served as is); a browser that already unpacked it skips this
    return await new Response(new Blob([u]).stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
  }
  return u.buffer;
}
const v = (T, buf, off, n) => new T(buf.slice(off, off + n * T.BYTES_PER_ELEMENT));
const post = (msg, transfer) => self.postMessage(msg, transfer || []);

function shapeMsg(type, id, P, t, extra) {
  const f = LiteCore.measure(M, P), chk = LiteCore.check(M, P);     // size and shape check (no fold check on the phone)
  return Object.assign({ type, id, P, t, f, chk }, extra || {});
}

async function init() {
  meta = await (await fetch(DATA + "meta.json")).json();
  post({ type: "meta", meta });
  const N = meta.N, T = meta.T;
  post({ type: "progress", what: "mesh", done: 0 });
  const mb = await bin("mesh.bin.gz"); let o = 6 * T;
  const mesh = { tris: v(Uint16Array, mb, 0, 3 * T), ref: v(Float32Array, mb, o, 3 * N) }; o += 12 * N;
  mesh.region = v(Uint8Array, mb, o, N); o += N; mesh.patch = v(Uint16Array, mb, o, N);
  post({ type: "mesh", tris: mesh.tris.slice(), ref: mesh.ref.slice(), region: mesh.region.slice() });
  post({ type: "progress", what: "model", done: 1 });
  const tb = await bin("tri.bin.gz");
  const tri = { quat: v(Int16Array, tb, 0, 4 * T), base: v(Int16Array, tb, 8 * T, 9 * T) };
  post({ type: "progress", what: "thickness", done: 2 });
  const th = await bin("thick.bin.gz");
  const thick = { mean: v(Float32Array, th, 0, N), modes: v(Int8Array, th, 4 * N, meta.thickness.kt * N) };
  M = LiteCore.make(meta, mesh, tri, thick);
  const z0 = new Array(meta.K).fill(0), s = LiteCore.sample(M, z0), t = LiteCore.thickness(M, z0, null, true);
  post(shapeMsg("shape", 0, s.P, t, { its: s.its, ms: s.ms, kind: "mean" }), [s.P.buffer, t.buffer]);
  post({ type: "ready" });
  for (let q = 0; q < meta.K; q++) {
    post({ type: "progress", what: "mode " + (q + 1), done: 3 + q });
    LiteCore.addMode(M, q, v(Int8Array, await bin("mode" + String(q + 1).padStart(2, "0") + ".bin.gz"), 0, 9 * T));
    post({ type: "mode", q });
  }
  post({ type: "progress", what: "done", done: 3 + meta.K });
}

self.onmessage = async (ev) => {
  const m = ev.data;
  try {
    if (m.cmd === "init") await init();
    else if (m.cmd === "model") {                   // switch the shape model, loading the linear modes the first time
      if (m.key === "linear" && !M.lin) {
        LiteCore.addLinear(M, v(Int16Array, await bin(meta.models.linear.file), 0, 3 * meta.K * meta.N));
      }
      LiteCore.setModel(M, m.key);
      const s = LiteCore.sample(M, m.z), t = LiteCore.thickness(M, m.z, m.eps, m.expected);
      post(shapeMsg("shape", m.id, s.P, t, { its: s.its, ms: s.ms, kind: m.kind, z: m.z, model: m.key }), [s.P.buffer, t.buffer]);
    } else if (m.cmd === "sample") {
      const s = LiteCore.sample(M, m.z), t = LiteCore.thickness(M, m.z, m.eps, m.expected);
      post(shapeMsg("shape", m.id, s.P, t, { its: s.its, ms: s.ms, kind: m.kind, z: m.z }), [s.P.buffer, t.buffer]);
    } else if (m.cmd === "props") {
      const t0 = performance.now();
      const o = LiteCore.solveProps(M, m.targets, m.zRandom, (rnd, err) => post({ type: "round", id: m.id, rnd, err }));
      const t = LiteCore.thickness(M, o.z, m.eps, m.expected), P = o.P;
      post(shapeMsg("shape", m.id, P, t, { kind: "props", z: o.z, ms: performance.now() - t0,
        solve: { met: o.met, rounds: o.rounds, index: o.index, wanted: o.wanted, got: o.got } }), [P.buffer, t.buffer]);
    } else if (m.cmd === "case") {
      const b = await bin("case_" + m.cid + ".bin.gz"), N = meta.N, off = v(Int16Array, b, 0, 3 * N), lt = v(Uint8Array, b, 6 * N, N);
      const P = new Float32Array(3 * N), t = new Float32Array(N), [a, c] = meta.logt;
      for (let i = 0; i < 3 * N; i++) P[i] = M.ref[i] + off[i] * meta.pos_scale;
      for (let i = 0; i < N; i++) t[i] = Math.exp(a + (lt[i] / 255) * (c - a));
      post(shapeMsg("shape", m.id, P, t, { kind: "case", cid: m.cid }), [P.buffer, t.buffer]);
    }
  } catch (e) {
    post({ type: "error", id: m.id, message: String((e && e.message) || e) });
  }
};
