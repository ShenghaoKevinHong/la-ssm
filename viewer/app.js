/* SSM_Builder lite: the page. The model and the shapes are computed in worker.js (lite_core.js). */
import * as THREE from "three";

const $ = (id) => document.getElementById(id);
const st = { meta: null, N: 0, z: [], eps: [], expected: false, sampler: 0, color: "thickness", edges: false, step: 3, modes: 0,
             busy: false, pending: null, reqId: 0, shown: null, P: null, t: null, f: null, ready: false, caseOn: null, propsOn: {}, model: "rs_log" };
const MODEL_KEYS = ["rs_log", "linear"];
const cur = () => (st.meta.models ? st.meta.models[st.model] : { label: "Rotation-and-stretch (log stretch)", var_share: st.meta.model.var_share });
const YLORRD = ["#ffffcc", "#ffeda0", "#fed976", "#feb24c", "#fd8d3c", "#fc4e2a", "#e31a1c", "#bd0026", "#800026"].map(h => new THREE.Color(h));
const PLAIN = new THREE.Color("#e3d3c6"), DIST_MAX = 15;

// ---------------------------------------------------------------- 3-D view
const view = $("view");
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2)); renderer.setClearColor(0xffffff);
view.appendChild(renderer.domElement);
const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(30, 1, 1, 5000);
scene.add(new THREE.HemisphereLight(0xffffff, 0x8899aa, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.6); camera.add(sun); sun.position.set(0.4, 0.6, 1); scene.add(camera);
// Turning the shape: one rule in every view, upside down included, taken in the screen's right-handed frame (x right, y up,
// z towards the viewer). Swipe left to right: the shape turns by +theta about the screen's y axis (the front moves right with
// the finger). Swipe down: it turns about the screen's x axis, the front moving down. No stop at the top or bottom.
// One finger turns, two fingers pinch to zoom, the wheel zooms; no moving.
// Speed: a swipe across the full width of the view turns 2.5 rad (143 deg); a short glide continues after the finger lifts.
class TurnControls {
  constructor(cam, el) {
    Object.assign(this, { cam, el, target: new THREE.Vector3(), speed: 1.25,
                          minDistance: 0, maxDistance: Infinity, vel: [0, 0], last: 0, ptrs: new Map(), pinch: 0, onstart: null });
    el.style.touchAction = "none";
    el.addEventListener("pointerdown", (e) => {
      el.setPointerCapture(e.pointerId); this.ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY });
      this.vel = [0, 0]; this.pinch = this.spread(); if (this.onstart) this.onstart();
    });
    el.addEventListener("pointermove", (e) => {
      const p = this.ptrs.get(e.pointerId); if (!p) return;
      const dx = e.clientX - p.x, dy = e.clientY - p.y; p.x = e.clientX; p.y = e.clientY;
      if (this.ptrs.size === 1) {
        const k = 2 * this.speed / Math.max(el.clientWidth, 1);
        const cap = (v) => Math.max(-0.05, Math.min(0.05, v));                       // glide at most ~0.05 rad per frame
        this.vel = [cap(dx * k), cap(dy * k)]; this.last = performance.now(); this.turn(dx * k, dy * k);
      } else if (this.ptrs.size === 2) {
        const s = this.spread(); if (this.pinch > 0 && s > 0) this.zoom(this.pinch / s); this.pinch = s;
      }
    });
    const up = (e) => {
      this.ptrs.delete(e.pointerId); this.pinch = this.spread();
      if (this.ptrs.size || performance.now() - this.last > 80) this.vel = [0, 0];   // no glide after a pause or a pinch
    };
    el.addEventListener("pointerup", up); el.addEventListener("pointercancel", up);
    el.addEventListener("wheel", (e) => { e.preventDefault(); if (this.onstart) this.onstart(); this.zoom(Math.exp(e.deltaY * 0.0015)); },
                        { passive: false });
  }
  spread() { const p = [...this.ptrs.values()]; return p.length === 2 ? Math.hypot(p[0].x - p[1].x, p[0].y - p[1].y) : 0; }
  turn(a, b) {               // the shape turns +a about the screen's up axis and +b about its right axis; the camera turns the other way
    const off = this.cam.position.clone().sub(this.target), q = new THREE.Quaternion();
    const up = this.cam.up.clone().projectOnPlane(off).normalize();          // screen y (camera up, square to the view)
    q.setFromAxisAngle(up, -a); off.applyQuaternion(q); this.cam.up.copy(up);
    const right = off.clone().negate().cross(this.cam.up).normalize();
    q.setFromAxisAngle(right, -b); off.applyQuaternion(q); this.cam.up.applyQuaternion(q).normalize();
    this.cam.position.copy(this.target).add(off); this.cam.lookAt(this.target);
  }
  zoom(f) {
    const off = this.cam.position.clone().sub(this.target);
    off.setLength(Math.min(this.maxDistance, Math.max(this.minDistance, off.length() * f)));
    this.cam.position.copy(this.target).add(off);
  }
  stop() { this.vel = [0, 0]; }
  update() {
    if (this.ptrs.size || (Math.abs(this.vel[0]) + Math.abs(this.vel[1])) < 1e-4) return;
    this.turn(this.vel[0], this.vel[1]); this.vel[0] *= 0.8; this.vel[1] *= 0.8;
  }
}
const controls = new TurnControls(camera, renderer.domElement);
const geom = new THREE.BufferGeometry();
const surf = new THREE.Mesh(geom, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.65, metalness: 0, side: THREE.DoubleSide,
  polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 }));
const wire = new THREE.Mesh(geom, new THREE.MeshBasicMaterial({ color: 0x000000, wireframe: true, transparent: true, opacity: 0.35 }));
wire.visible = false; scene.add(surf); scene.add(wire);
let home = null;
function resize() {
  const w = view.clientWidth, h = view.clientHeight; renderer.setSize(w, h, false); camera.aspect = w / Math.max(h, 1); camera.updateProjectionMatrix();
  if (home && !moved) resetCam();
}
let moved = false; controls.onstart = () => { moved = true; };
new ResizeObserver(resize).observe(view);
(function loop() { requestAnimationFrame(loop); controls.update(); renderer.render(scene, camera); })();

function setHome(ref, frame) {
  const N = ref.length / 3, c = new THREE.Vector3();
  for (let i = 0; i < N; i++) c.add(new THREE.Vector3(ref[3 * i], ref[3 * i + 1], ref[3 * i + 2]));
  c.divideScalar(N); let r = 0;
  for (let i = 0; i < N; i++) r = Math.max(r, Math.hypot(ref[3 * i] - c.x, ref[3 * i + 1] - c.y, ref[3 * i + 2] - c.z));
  const [FX, FY, FZ] = frame.map(a => new THREE.Vector3(...a));
  const dir = FY.clone().multiplyScalar(-1).add(FZ.clone().multiplyScalar(0.45)).normalize();   // from behind and above: four veins and the appendage
  const bs = geom.boundingSphere;                    // the whole mesh in view
  home = { c: bs.center.clone(), up: FZ, dir, r: bs.radius };
  resetCam();
}
function resetCam() {
  if (!home) return;
  const v = THREE.MathUtils.degToRad(camera.fov) / 2, h = Math.atan(Math.tan(v) * camera.aspect), d = home.r / Math.sin(Math.min(v, h)) * 1.05;
  camera.up.copy(home.up); camera.position.copy(home.c).add(home.dir.clone().multiplyScalar(d)); controls.target.copy(home.c);
  camera.near = home.r * 0.05; camera.far = home.r * 40;
  controls.minDistance = home.r * 2.2; controls.maxDistance = d * 3;     // zoom stops outside the shape and before it gets tiny
  camera.lookAt(home.c); camera.updateProjectionMatrix();
  controls.stop();                                                       // also stops any glide still running
}
$("b_rc").onclick = resetCam;
$("b_edges").onclick = () => { st.edges = !st.edges; wire.visible = st.edges; $("b_edges").classList.toggle("on", st.edges); };

// ---------------------------------------------------------------- colours
function ramp(v) {
  v = Math.min(1, Math.max(0, v)) * (YLORRD.length - 1); const i = Math.min(Math.floor(v), YLORRD.length - 2), f = v - i;
  return YLORRD[i].clone().lerp(YLORRD[i + 1], f);
}
function paint() {
  if (!st.P) return;
  const N = st.N, col = geom.getAttribute("color"), a = col.array, m = st.meta, ref = st.ref;
  const rc = m.region_colors.map(h => new THREE.Color(h)), [lo, hi] = m.thickness.range;
  for (let i = 0; i < N; i++) {
    let c;
    if (st.color === "thickness") c = ramp((st.t[i] - lo) / (hi - lo));
    else if (st.color === "regions") c = rc[st.region[i]] || PLAIN;
    else if (st.color === "distance") c = ramp(Math.hypot(st.P[3 * i] - ref[3 * i], st.P[3 * i + 1] - ref[3 * i + 1], st.P[3 * i + 2] - ref[3 * i + 2]) / DIST_MAX);
    else c = PLAIN;
    a[3 * i] = c.r; a[3 * i + 1] = c.g; a[3 * i + 2] = c.b;
  }
  col.needsUpdate = true; legend();
}
function legend() {
  const L = $("legend"), m = st.meta;
  const grad = "linear-gradient(90deg," + YLORRD.map(c => "#" + c.getHexString()).join(",") + ")";
  if (st.color === "thickness") L.innerHTML = `Wall thickness (mm)<div class="grad" style="background:${grad}"></div><div class="ends"><span>${m.thickness.range[0]}</span><span>${m.thickness.range[1]}</span></div>`;
  else if (st.color === "distance") L.innerHTML = `Distance from the mean shape (mm)<div class="grad" style="background:${grad}"></div><div class="ends"><span>0</span><span>${DIST_MAX}</span></div>`;
  else if (st.color === "regions") L.innerHTML = m.regions.map((n, i) => `<span class="sw" style="background:${m.region_colors[i]}"></span>${n === "LAA" ? "Appendage" : n}`).join("");
  else L.innerHTML = "";
  L.hidden = st.color === "plain";
}
$("w_color").onchange = (e) => { st.color = e.target.value; paint(); };

// ---------------------------------------------------------------- worker
const worker = new Worker("worker.js?v=20261207b");
worker.onmessage = (ev) => {
  const m = ev.data;
  if (m.type === "meta") onMeta(m.meta);
  else if (m.type === "mesh") onMesh(m);
  else if (m.type === "progress") onProgress(m);
  else if (m.type === "ready") { st.ready = true; dots(); }
  else if (m.type === "mode") { st.modes = m.q + 1; enable(); }
  else if (m.type === "round") { busy(true, `Setting properties: round ${m.rnd + 1} (off by ${m.err.toFixed(1)} × the tolerance)`); }
  else if (m.type === "shape") onShape(m);
  else if (m.type === "error") { status("Error: " + m.message, true); busy(false); st.busy = false; }
};
worker.onerror = (e) => status("The page could not start its model (" + (e.message || "worker error") + ").", true);
worker.postMessage({ cmd: "init" });

function status(t, err) { $("status").textContent = t; $("status").classList.toggle("err", !!err); }
function busy(on, text) { $("busy").hidden = !on; if (text) $("busytext").textContent = text; }

function onMeta(meta) {
  st.meta = meta; st.N = meta.N; st.z = new Array(meta.K).fill(0); st.eps = new Array(meta.thickness.kt).fill(0);
  buildSliders(); buildProps(); buildCases(); buildModel(); legend();
}
function onMesh(m) {
  st.ref = m.ref; st.region = m.region;
  geom.setIndex(new THREE.BufferAttribute(m.tris, 1));
  geom.setAttribute("position", new THREE.BufferAttribute(new Float32Array(m.ref), 3));
  geom.setAttribute("color", new THREE.BufferAttribute(new Float32Array(m.ref.length), 3));
  geom.computeVertexNormals(); geom.computeBoundingSphere();
  setHome(m.ref, st.meta.props.frame);
}
function onProgress(m) {
  const total = 3 + st.meta.K, fr = m.done / total;
  $("loadbar").style.width = (100 * fr).toFixed(0) + "%";
  const txt = m.what === "done" ? "" : m.done < 3 ? "Loading the model: " + m.what : `Loading shape mode ${m.done - 2} of ${st.meta.K}`;
  $("loadtext").textContent = txt;
  if (m.done >= 3) $("loading").classList.add("small");
  if (m.what === "done") $("loading").hidden = true;
}

function onShape(m) {
  if (m.id && m.id !== st.reqId) { return next(); }      // an older request: drop it
  st.P = m.P; st.t = m.t; st.f = m.f; st.shown = m; if (m.model === "linear") st.linLoaded = true;
  geom.getAttribute("position").array.set(m.P); geom.getAttribute("position").needsUpdate = true; geom.computeVertexNormals();
  paint(); info(m);
  if (m.kind === "props") {
    const s = m.solve, pm = st.meta.props;
    st.z = m.z.slice(); syncSliders();
    $("propresult").innerHTML = (s.met ? `<b>Met</b> in ${s.rounds} round${s.rounds === 1 ? "" : "s"}.` : `<b>Not met</b> within the bound; the closest shape is shown (round ${s.rounds}).`) + "<br>" +
      s.index.map((i, a) => `${pm.labels[i]}: wanted ${s.wanted[a].toFixed(1)}, got ${s.got[a].toFixed(1)} ${pm.units[i]}`).join("<br>");
  }
  if (m.kind !== "case") { st.caseOn = null; document.querySelectorAll("#cases button").forEach(b => b.classList.remove("on")); }
  const what = m.kind === "case" ? `Training shape ${m.cid} (registered patient atrium, measured thickness).` :
    m.kind === "mean" ? `Shape with all coefficients 0, built on this device in ${(m.ms / 1000).toFixed(2)} s.` :
    m.kind === "model" ? `Shape model: ${cur().label}. Same coefficients, built on this device in ${(m.ms / 1000).toFixed(2)} s.` :
    `${st.model === "linear" ? "Linear model. " : ""}Built on this device in ${(m.ms / 1000).toFixed(2)} s${m.its ? " (" + m.its + " solver iterations)" : ""}. As drawn: not repaired.`;
  status(what); showCheck(m.chk);
  if (m.kind !== "case") st.generated = true;
  dots(); next();
}
function next() {
  st.busy = false;
  if (st.pending) { const p = st.pending; st.pending = null; send(p); } else busy(false);
}
function send(msg) {
  if (!st.ready) return;
  if (st.busy) { st.pending = msg; return; }
  st.busy = true; st.reqId += 1; msg.id = st.reqId;
  busy(true, msg.cmd === "props" ? "Setting properties" : msg.cmd === "case" ? "Loading the case" :
    msg.cmd === "model" ? (msg.key === "linear" && !st.linLoaded ? "Loading the linear model (4 MB)" : "Switching the shape model") : "Building the shape");
  worker.postMessage(msg);
}
function requestShape(kind) { send({ cmd: "sample", z: st.z.slice(), eps: st.eps.slice(), expected: st.expected, kind: kind || "sliders" }); }

// ---------------------------------------------------------------- steps
function dots() {
  const d = document.querySelectorAll("#steps .dot");
  d[0].classList.toggle("done", st.ready); d[1].classList.toggle("done", st.ready); d[2].classList.toggle("done", !!st.generated);
}
document.querySelectorAll("#steps button").forEach(b => b.onclick = () => {
  st.step = +b.dataset.step;
  document.querySelectorAll("#steps button").forEach(x => x.classList.toggle("on", x === b));
  for (const k of [1, 2, 3]) $("p" + k).hidden = k !== st.step;
  if (st.step === 2) drawChart();
});
document.addEventListener("click", (e) => {
  const b = e.target.closest("button.info"); if (!b) return;
  const h = $("h_" + b.dataset.help); if (h) h.hidden = !h.hidden;
});
function seg(id, fn) {
  const el = $(id);
  el.querySelectorAll("button").forEach(b => b.onclick = () => { el.querySelectorAll("button").forEach(x => x.classList.toggle("on", x === b)); fn(+b.dataset.v); });
}
seg("w_model", (v) => {
  const key = MODEL_KEYS[v]; if (key === st.model) return;
  st.model = key; buildModel(); labelSliders(); if (st.step === 2) drawChart();
  if (st.shown && st.shown.kind === "case") st.shown = null;
  send({ cmd: "model", key, z: st.z.slice(), eps: st.eps.slice(), expected: st.expected, kind: "model" });
});
seg("w_sampler", (v) => { st.sampler = v; $("box_random").hidden = v !== 0; $("box_props").hidden = v !== 1; });
seg("w_tmap", (v) => { st.expected = v === 1; if (st.shown && st.shown.kind !== "case") requestShape("map"); });

// ---------------------------------------------------------------- step 3: sliders, Mean, Random
function gauss() { let u = 0, v = 0; while (!u) u = Math.random(); while (!v) v = Math.random(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }
const clipB = (x) => Math.max(-st.meta.bound, Math.min(st.meta.bound, x));
function buildSliders() {
  const box = $("sliders"), K = st.meta.K, b = st.meta.bound, sh = st.meta.model.var_share;
  box.innerHTML = "";
  for (let q = 0; q < K; q++) {
    const row = document.createElement("div"); row.className = "sl off"; row.id = "sl" + q;
    row.innerHTML = `<span>Mode ${q + 1}</span><input type="range" min="${-b}" max="${b}" step="0.05" value="0" disabled
      aria-label="Mode ${q + 1}, ${(100 * sh[q]).toFixed(1)} % of the variance"><span class="val">0.00</span>`;
    const inp = row.querySelector("input");
    inp.addEventListener("input", () => { st.z[q] = +inp.value; row.querySelector(".val").textContent = (+inp.value).toFixed(2); requestShape("sliders"); });
    inp.addEventListener("change", () => requestShape("sliders"));
    box.appendChild(row);
  }
}
function labelSliders() {
  const sh = cur().var_share;
  for (let q = 0; q < st.meta.K; q++) { const r = $("sl" + q); if (r) r.querySelector("input").setAttribute("aria-label", `Mode ${q + 1}, ${(100 * sh[q]).toFixed(1)} % of the variance`); }
}
function syncSliders() {
  st.z.forEach((v, q) => { const r = $("sl" + q); if (!r) return; r.querySelector("input").value = v; r.querySelector(".val").textContent = v.toFixed(2); });
}
function enable() {
  for (let q = 0; q < st.meta.K; q++) {
    const r = $("sl" + q), on = q < st.modes; r.classList.toggle("off", !on); r.querySelector("input").disabled = !on;
  }
  const all = st.modes >= st.meta.K;
  document.querySelectorAll("#w_model button").forEach(b => { b.disabled = !all || !st.meta.models; });
  $("b_random").disabled = !all; $("b_draw").disabled = !all;
  $("b_random").textContent = all ? "Random" : `Random (loading ${st.modes}/${st.meta.K})`;
}
$("b_mean").onclick = () => { st.z = st.z.map(() => 0); syncSliders(); requestShape("mean"); };
$("b_random").onclick = () => {
  st.z = st.z.map(() => clipB(gauss())); st.eps = st.eps.map(() => gauss()); syncSliders(); requestShape("random");
};

// ---------------------------------------------------------------- step 3: set properties
// picture and words for the (i) of each property (pictures: SSM_Builder/lite/property_figures/make_property_figures.py web)
const VEIN_DIR = "Vein direction (red): from the centre of the ostium ring (yellow, where the vein meets the body) to the centre of its open end.";
function propHelp(name) {
  if (name === "laa_length_mm") return ["laa_length", "The way along the appendage wall from the ostium ring (yellow, where the appendage meets the body) to the tip, the appendage point farthest from the ostium. Measured on the surface, so a curled appendage counts its full length."];
  if (name === "laa_ostium_mm") return ["laa_ostium", "Twice the mean distance of the ostium ring nodes (yellow) from their centre. Top: the appendage and its ring. Bottom: appendage removed, looking into the atrium through the ostium."];
  const m = name.match(/^(\w+?)_(up|fwd)_deg$/); if (!m) return null;
  if (m[2] === "up") return [m[1] + "_up", "Side view. Up angle: how far the vein points above the level plane; + towards the roof, − towards the floor. " + VEIN_DIR];
  return [m[1] + "_forward", "View from above, onto the level plane. Forward angle: the turn of the vein from pointing straight out to its own side (dashed); + towards the mitral valve, − towards the back. " + VEIN_DIR];
}
function buildProps() {
  const pm = st.meta.props, box = $("props"); box.innerHTML = "";
  for (const i of pm.settable) {
    const lo = pm.cases_min[i], hi = pm.cases_max[i], pad = 0.25 * (hi - lo), mm = pm.units[i] === "mm";
    const step = mm ? 0.5 : 1, a = Math.floor((lo - pad) / step) * step, b = Math.ceil((hi + pad) / step) * step, c = Math.round(pm.centre[i] / step) * step;
    const row = document.createElement("div"); row.className = "pr off";
    const ph = propHelp(pm.names[i]);
    row.innerHTML = `<div class="prh"><label><input type="checkbox"> ${pm.labels[i]}</label>${ph ? `<button class="info" data-help="prop${i}" aria-label="What is ${pm.labels[i]}?">i</button>` : ""}</div>
      ${ph ? `<div class="help prfig" id="h_prop${i}" hidden><img src="img/props/${ph[0]}.jpg" alt="${pm.labels[i]} on the mean shape" loading="lazy">${ph[1]}
        Mean shape ${pm.centre[i].toFixed(1)} ${pm.units[i]}.</div>` : ""}
      <div class="sl"><input type="range" min="${a}" max="${b}" step="${step}" value="${c}" disabled><span class="val">${c.toFixed(1)} ${pm.units[i]}</span></div>
      <div class="rng">patients ${lo.toFixed(0)} to ${hi.toFixed(0)} ${pm.units[i]}, mean shape ${pm.centre[i].toFixed(0)}</div>`;
    const cb = row.querySelector("input[type=checkbox]"), r = row.querySelector("input[type=range]");
    cb.onchange = () => { r.disabled = !cb.checked; row.classList.toggle("off", !cb.checked); if (cb.checked) st.propsOn[i] = +r.value; else delete st.propsOn[i]; };
    r.oninput = () => { row.querySelector(".val").textContent = (+r.value).toFixed(1) + " " + pm.units[i]; if (cb.checked) st.propsOn[i] = +r.value; };
    box.appendChild(row);
  }
}
$("b_draw").onclick = () => {
  if (!Object.keys(st.propsOn).length) { $("propresult").textContent = "Tick at least one property to set, or use Random coefficients."; return; }
  $("propresult").textContent = "";
  const zr = st.z.map(() => clipB(gauss())); st.eps = st.eps.map(() => gauss());
  send({ cmd: "props", targets: Object.assign({}, st.propsOn), zRandom: zr, eps: st.eps.slice(), expected: st.expected });
};

// ---------------------------------------------------------------- step 1: training shapes
function buildCases() {
  const box = $("cases"); box.innerHTML = "";
  st.meta.cases.forEach(cid => {
    const b = document.createElement("button"); b.textContent = cid;
    b.onclick = () => { document.querySelectorAll("#cases button").forEach(x => x.classList.toggle("on", x === b)); send({ cmd: "case", cid }); };
    box.appendChild(b);
  });
}

// ---------------------------------------------------------------- step 2: model
function buildModel() {
  const m = st.meta, sh = cur().var_share, cum = sh.slice(0, m.K).reduce((a, v) => a + v, 0), th = m.thickness;
  const fmt = (n) => n.toLocaleString("en-US");
  $("modelinfo").innerHTML = [
    ["Training shapes", `${m.cases.length} registered patient atria`], ["Mesh", `${fmt(m.N)} nodes, ${fmt(m.T)} triangles`],
    ["Alignment", "none (shapes are already aligned)"], ["Model", st.model === "linear" ? "Linear PCA of node coordinates (Scalismo)" : "Rotation-and-stretch, log stretch"],
    ["Modes used", `${m.K} of ${sh.length} (${(100 * cum).toFixed(0)} % of the variance)`], ["Bound of deviation", `±${m.bound} sd, clipped`],
  ].map(([a, b]) => `<tr><td>${a}</td><td>${b}</td></tr>`).join("");
  $("thickinfo").innerHTML = [
    ["Scale", "log thickness"], ["Thickness modes", `${th.kt} (${(100 * th.kept).toFixed(0)} % of the variance)`],
    ["Coupling to shape", "Recommended: level independent, patterns follow shape"], ["Pattern factor", th.pattern_factor.toFixed(2)],
  ].map(([a, b]) => `<tr><td>${a}</td><td>${b}</td></tr>`).join("");
}
function drawChart() {
  const cv = $("chart"), m = st.meta; if (!m) return;
  const dpr = Math.min(window.devicePixelRatio || 1, 2), W = cv.clientWidth, H = 150; cv.width = W * dpr; cv.height = H * dpr;
  const g = cv.getContext("2d"); g.scale(dpr, dpr); g.clearRect(0, 0, W, H);
  const sh = cur().var_share.slice(0, 20), L = 30, B = 22, w = (W - L - 8) / sh.length, top = 8, ph = H - B - top, mx = Math.max(...sh);
  g.font = "11px sans-serif"; g.fillStyle = "#52606d"; g.strokeStyle = "#d9e2ec";
  for (const v of [0, 0.5, 1]) { const y = top + ph * (1 - v); g.beginPath(); g.moveTo(L, y); g.lineTo(W - 8, y); g.stroke(); g.fillText((100 * v).toFixed(0) + "%", 0, y + 4); }
  sh.forEach((v, i) => { g.fillStyle = i < m.K ? "#1d4f91" : "#a9bcd6"; const h = ph * v / 1; g.fillRect(L + i * w + 1, top + ph - h, w - 2, h); });
  let c = 0; g.strokeStyle = "#e8590c"; g.lineWidth = 1.5; g.beginPath();
  sh.forEach((v, i) => { c += v; const x = L + i * w + w / 2, y = top + ph * (1 - c); i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke();
  g.fillStyle = "#52606d"; [1, 5, 10, 15, 20].forEach(k => g.fillText(String(k), L + (k - 1) * w + w / 2 - 3, H - 6));
}

// ---------------------------------------------------------------- size and shape check
function checkName(n) {                             // feature and metric names of ssm_core in words
  const reg = (r) => r === "LAA" ? "appendage" : r === "Body" ? "body" : r;
  let x;
  if ((x = n.match(/^area_(\w+)$/))) return reg(x[1]) + " area";
  if ((x = n.match(/^ring_(\w+)$/))) return reg(x[1]) + " ostium ring length";
  if (n === "rim_mitral") return "mitral rim length";
  if ((x = n.match(/^rim_(\w+)$/))) return reg(x[1]) + " open end length";
  if ((x = n.match(/^aspect_band_(\w+)$/))) return reg(x[1]) + " tube roundness";
  if ((x = n.match(/^aspect_ring_(\w+)$/))) return reg(x[1]) + " ostium ring roundness";
  if ((x = n.match(/^aspect_rim_(\w+)$/))) return reg(x[1]) + " open end roundness";
  return { sharp_pct: "sharp bends", sliver_pct: "sliver triangles", shrunk_pct: "shrunk triangles" }[n] || n;
}
function checkWhy(c) {
  const a = [];
  if (c.sizeOut.length) a.push("size out of the patient range (" + c.sizeOut.map(checkName).join(", ") + ")");
  if (c.shapeOut.length) a.push("shape flags (" + c.shapeOut.map(checkName).join(", ") + ")");
  return a.join("; ");
}
function showCheck(c) {
  const el = $("check"); if (!c) { el.hidden = true; return; }
  el.hidden = false; el.className = c.pass ? "ok" : "bad";
  el.textContent = c.pass ? "✓ Size and shape: pass" : "✗ Size and shape: fail";
  el.title = c.pass ? "All 16 size measures in the patient range and no shape flags (folds are not checked here)" : checkWhy(c);
}
$("check").onclick = () => { const c = st.shown && st.shown.chk; if (c) status("Size and shape check: " + (c.pass ? "pass: all 16 size measures in the patient range, no shape flags. Folds are not checked on the phone." : "fail: " + checkWhy(c) + ".")); };

// ---------------------------------------------------------------- shape in view
function info(m) {
  const pm = st.meta.props, f = m.f, t = m.t; let s = 0, lo = Infinity, hi = 0;
  for (let i = 0; i < t.length; i++) { s += t[i]; lo = Math.min(lo, t[i]); hi = Math.max(hi, t[i]); }
  const name = m.kind === "case" ? "Training shape " + m.cid : m.kind === "props" ? "Drawn with set properties" : m.kind === "mean" ? "All coefficients 0" : "Drawn shape";
  const ang = (v) => `up ${f[pm.names.indexOf(v + "_up_deg")].toFixed(0)}°, forward ${f[pm.names.indexOf(v + "_fwd_deg")].toFixed(0)}°`;
  $("shapeinfo").innerHTML = [
    ["Shape", name], ["Appendage", `length ${f[0].toFixed(1)} mm, ostium ${f[1].toFixed(1)} mm`],
    ...["RSPV", "RIPV", "LSPV", "LIPV"].map(v => [v + " direction", ang(v)]),
    ["Wall thickness", `mean ${(s / t.length).toFixed(2)} mm (node average), ${lo.toFixed(2)} to ${hi.toFixed(2)} mm`],
    ...(m.chk ? [["Size and shape check", m.chk.pass ? "<b class='ok'>pass</b>" : "<b class='bad'>fail</b>: " + checkWhy(m.chk)]] : []),
  ].map(([a, b]) => `<tr><td>${a}</td><td>${b}</td></tr>`).join("");
}
