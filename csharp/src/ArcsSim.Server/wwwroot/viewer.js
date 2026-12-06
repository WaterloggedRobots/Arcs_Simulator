// The 3D view of the C# edition (replaces the Viser viewer the Python app embedded).
// The server pushes scene frames over /ws/scene; picks and gizmo drags go back on it.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { TransformControls } from "three/addons/controls/TransformControls.js";
import { ColladaLoader } from "three/addons/loaders/ColladaLoader.js";
import { STLLoader } from "three/addons/loaders/STLLoader.js";

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const params = new URLSearchParams(location.search);
const ROLE = params.get("role") || "world";          // world | camera (camera panes render from a Camera object)

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio || 1);
renderer.setSize(innerWidth, innerHeight);
document.body.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x212224);
const camera = new THREE.PerspectiveCamera(50, innerWidth / innerHeight, 0.01, 100);
const CAM_LOOK = new THREE.Vector3(0.35, 0, 0.30), CAM_DIST = 1.85;
const CAM_VIEWS = { front: [1, 0, 0.12], back: [-1, 0, 0.12], right: [0, 1, 0.12], left: [0, -1, 0.12], top: [0.08, 0, 1], bottom: [0.08, 0, -1], iso: [0.85, -0.75, 0.55] };
function setView(name) {
  const v = new THREE.Vector3(...(CAM_VIEWS[name] || CAM_VIEWS.front)).normalize();
  camera.position.copy(CAM_LOOK).addScaledVector(v, CAM_DIST);
  if (name === "bottom") camera.position.z = Math.min(camera.position.z, CAM_LOOK.z - 0.9);
  orbit.target.copy(CAM_LOOK);
  orbit.update();
}
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.enableDamping = true;
orbit.dampingFactor = 0.15;
setView("front");

scene.add(new THREE.HemisphereLight(0xffffff, 0x444444, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.8);
sun.position.set(2, -1.5, 3);
scene.add(sun);
const floor = new THREE.Mesh(new THREE.BoxGeometry(4, 4, 0.004), new THREE.MeshStandardMaterial({ color: 0x5a5a5a }));
floor.position.z = -0.002;
floor.userData.floor = true;
scene.add(floor);
const grid = new THREE.GridHelper(4, 40, 0x3c3c3c, 0x484848);
grid.rotation.x = Math.PI / 2;
grid.position.z = 0.001;
scene.add(grid);
scene.add(new THREE.AxesHelper(0.15));

// ---------------------------------------------------------------- helpers
const pose = (obj, p) => { if (!p) return; obj.position.set(p[0], p[1], p[2]); obj.quaternion.set(p[4], p[5], p[6], p[3]); };
const mat = (c, o = 1) => new THREE.MeshStandardMaterial({ color: c, transparent: o < 1, opacity: o, roughness: 0.6 });
const basic = (c, o = 1) => new THREE.MeshBasicMaterial({ color: c, transparent: o < 1, opacity: o, depthTest: o >= 1 });
const pickables = [];
function pickable(obj, target) { obj.userData.pick = target; obj.traverse((c) => { c.userData.pick = target; }); pickables.push(obj); return obj; }
function clearGroup(g) { while (g.children.length) { const c = g.children.pop(); const i = pickables.indexOf(c); if (i >= 0) pickables.splice(i, 1); c.traverse((x) => { x.geometry?.dispose?.(); }); } }

// ---------------------------------------------------------------- robot
const dae = new ColladaLoader(), stl = new STLLoader();
const meshCache = new Map();
function loadMesh(url) {
  if (meshCache.has(url)) return meshCache.get(url);
  const p = new Promise((resolve) => {
    const lower = url.toLowerCase();
    if (lower.endsWith(".dae")) {
      dae.load(url, (d) => { const s = d.scene; s.rotation.set(0, 0, 0); s.updateMatrix(); resolve(s); }, undefined, () => resolve(null));
    } else {
      stl.load(url, (g) => { g.computeVertexNormals(); resolve(new THREE.Mesh(g, mat(0xdddddd))); }, undefined, () => resolve(null));
    }
  });
  meshCache.set(url, p);
  return p;
}

class RobotView {
  constructor(tint, opacity, pick) { this.root = new THREE.Group(); this.links = {}; this.tint = tint; this.opacity = opacity; this.pick = pick; scene.add(this.root); }
  build(desc) {
    clearGroup(this.root); this.links = {};
    for (const l of desc.links) {
      const g = new THREE.Group(); g.name = l.name; this.links[l.name] = g; this.root.add(g);
      for (const v of l.visuals) {
        if (!v.url) continue;
        loadMesh(v.url).then((m) => {
          if (!m) return;
          const inst = m.clone(true);
          const holder = new THREE.Group(); pose(holder, v.origin); holder.scale.set(...v.scale);
          inst.traverse((c) => {
            if (!c.isMesh) return;
            const base = new THREE.Color(v.rgba[0], v.rgba[1], v.rgba[2]);
            c.material = this.tint ? mat(this.tint, this.opacity) : mat(base.getHex() === 0xffffff ? 0xd8d8d8 : base, 1);
            if (this.tint) c.material.depthWrite = false;
          });
          holder.add(inst); g.add(holder);
          if (this.pick) pickable(holder, this.pick);
        });
      }
    }
  }
  apply(poses) {
    this.root.visible = !!poses;
    if (!poses) return;
    for (const [name, p] of Object.entries(poses)) { const g = this.links[name]; if (g) pose(g, p); }
  }
}
const simBot = new RobotView(0x5a96e6, 0.6, "bot");
const realBot = new RobotView(null, 1, "real");

// ---------------------------------------------------------------- cursors
function cursor(color, target) {
  const g = new THREE.Group();
  g.add(new THREE.Mesh(new THREE.SphereGeometry(0.03, 20, 14), mat(color, 0.85)));
  const fwd = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.07, color, 0.02, 0.012);
  g.add(fwd);
  const side = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.05, 0xd24a4a, 0.015, 0.009);
  g.add(side);
  scene.add(g);
  return pickable(g, target);
}
const simCursor = cursor(0x50c8ff, "sim");
const realCursor = cursor(0xffb450, "real");

// ---------------------------------------------------------------- dynamic layers
const layers = { wps: new THREE.Group(), paths: new THREE.Group(), dots: new THREE.Group(), ctrls: new THREE.Group(), objs: new THREE.Group(), poses: new THREE.Group(), extra: new THREE.Group() };
Object.values(layers).forEach((g) => scene.add(g));
const objCache = new Map();   // id -> {key, node}

function arrow(dir, len, color) { return new THREE.ArrowHelper(dir, new THREE.Vector3(), len, color, len * 0.3, len * 0.18); }

function buildWaypoints(list) {
  clearGroup(layers.wps);
  for (const w of list) {
    const g = new THREE.Group(); pose(g, w.p);
    const col = w.sel ? 0xffd34d : (w.status === "fail" ? 0xd24a4a : w.status === "too_fast" ? 0xe39a3b : 0xf0f0f0);
    g.add(new THREE.Mesh(new THREE.SphereGeometry(0.02, 16, 12), mat(col)));
    g.add(arrow(new THREE.Vector3(0, 0, 1), 0.06, 0x50a0ff));
    g.add(arrow(new THREE.Vector3(1, 0, 0), 0.04, 0xd24a4a));
    layers.wps.add(pickable(g, "wp:" + w.i));
  }
}

function buildPaths(list) {
  clearGroup(layers.paths);
  for (const s of list) {
    const geo = new THREE.BufferGeometry(); geo.setAttribute("position", new THREE.Float32BufferAttribute(s.pts, 3));
    layers.paths.add(new THREE.Line(geo, new THREE.LineBasicMaterial({ color: s.color })));
  }
}

function buildDots(list) {
  clearGroup(layers.dots);
  const geo = new THREE.SphereGeometry(0.006, 8, 6);
  for (const d of list) {
    const m = new THREE.Mesh(geo, mat(d[5] ? 0xffd34d : 0xbfc5cc));
    m.position.set(d[2], d[3], d[4]);
    layers.dots.add(pickable(m, `sample:${d[0]}:${d[1]}`));
  }
}

function buildCtrls(list) {
  clearGroup(layers.ctrls);
  for (const c of list) {
    const m = new THREE.Mesh(new THREE.SphereGeometry(0.012, 12, 8), mat(c.sel ? 0xffd34d : 0xc080ff));
    m.position.set(...c.p);
    layers.ctrls.add(pickable(m, `ctrl:${c.i}:${c.which}`));
    const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(...c.anchor), new THREE.Vector3(...c.p)]);
    const line = new THREE.Line(geo, new THREE.LineDashedMaterial({ color: 0xc080ff, dashSize: 0.01, gapSize: 0.008 }));
    line.computeLineDistances();
    layers.ctrls.add(line);
  }
}

function objectNode(o) {
  const g = new THREE.Group();
  const col = o.sel ? 0xffd34d : 0x9fb3c8;
  if (o.kind === "cube") g.add(new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.1, 0.1), mat(col, 0.9)));
  else if (o.kind === "sphere") g.add(new THREE.Mesh(new THREE.SphereGeometry(0.05, 20, 14), mat(col, 0.9)));
  else if (o.kind === "cylinder") { const c = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 0.1, 20), mat(col, 0.9)); c.rotation.x = Math.PI / 2; g.add(c); }
  else if (o.kind === "gimbal") {
    const h = new THREE.Mesh(new THREE.BoxGeometry(0.035, 0.035, 0.16), mat(o.sel ? 0xffd34d : 0x555a60)); h.position.z = 0.08; g.add(h);
    const head = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.05, 0.05), mat(0x303438)); head.position.set(0.03, 0, 0.19); g.add(head);
  } else if (o.kind === "mesh" && o.mesh) {
    loadMesh(o.mesh).then((m) => { if (m) { const i = m.clone(true); i.traverse((c) => { if (c.isMesh) c.material = mat(col, 0.95); }); g.add(i); pickable(i, "obj:" + o.id); } });
  } else g.add(new THREE.AxesHelper(0.08));
  if (o.camera) {
    // a camera looks along its -z, y up
    const f = new THREE.Group();
    const pts = [[0, 0, 0], [-0.04, -0.03, -0.08], [0, 0, 0], [0.04, -0.03, -0.08], [0, 0, 0], [0.04, 0.03, -0.08], [0, 0, 0], [-0.04, 0.03, -0.08],
      [-0.04, -0.03, -0.08], [0.04, -0.03, -0.08], [0.04, -0.03, -0.08], [0.04, 0.03, -0.08], [0.04, 0.03, -0.08], [-0.04, 0.03, -0.08], [-0.04, 0.03, -0.08], [-0.04, -0.03, -0.08]];
    const geo = new THREE.BufferGeometry().setFromPoints(pts.map((p) => new THREE.Vector3(...p)));
    f.add(new THREE.LineSegments(geo, new THREE.LineBasicMaterial({ color: 0x66d9ef })));
    g.add(f);
  }
  return g;
}

function buildObjects(list) {
  const seen = new Set();
  for (const o of list) {
    seen.add(o.id);
    const key = [o.kind, o.sel, o.mesh, o.camera].join("|");
    let rec = objCache.get(o.id);
    if (!rec || rec.key !== key) {
      if (rec) { layers.objs.remove(rec.node); const i = pickables.indexOf(rec.node); if (i >= 0) pickables.splice(i, 1); }
      rec = { key, node: pickable(objectNode(o), "obj:" + o.id) };
      objCache.set(o.id, rec); layers.objs.add(rec.node);
    }
    pose(rec.node, o.p);
    if (o.scale) rec.node.scale.set(o.scale[0], o.scale[1], o.scale[2]);
    rec.node.userData.camera = o.camera; rec.node.userData.name = o.name;
  }
  for (const [id, rec] of objCache) if (!seen.has(id)) { layers.objs.remove(rec.node); objCache.delete(id); }
}

function buildPoses(list) {
  clearGroup(layers.poses);
  for (const p of list) {
    if (!p.p) continue;
    const m = new THREE.Mesh(new THREE.OctahedronGeometry(0.015), mat(p.sel ? 0xffd34d : 0x8fd18f));
    m.position.set(...p.p); m.userData.name = p.name;
    layers.poses.add(pickable(m, "pose:" + p.id));
  }
}

function buildExtra(f) {
  clearGroup(layers.extra);
  if (f.measure && f.measure.a) {
    const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(...f.measure.a), new THREE.Vector3(...f.measure.b)]);
    layers.extra.add(new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0xffd34d })));
  }
  for (const t of f.tracked || []) {
    const m = new THREE.Mesh(new THREE.SphereGeometry(t.primary ? 0.018 : 0.012, 12, 8), basic(t.primary ? 0xff4d6d : 0xff9db0));
    m.position.set(...t.pos); layers.extra.add(m);
  }
}

// ---------------------------------------------------------------- gizmo
const gizmoProxy = new THREE.Object3D(); scene.add(gizmoProxy);
const gizmo = new TransformControls(camera, renderer.domElement);
gizmo.setSize(0.8);
scene.add(gizmo);
let gizmoTarget = null, dragging = false, dragStart = false, lastSend = 0, gizmoMode = "translate";
gizmo.addEventListener("dragging-changed", (e) => {
  orbit.enabled = !e.value; dragging = e.value;
  if (e.value) dragStart = true; else sendGizmo(true);
});
gizmo.addEventListener("objectChange", () => { const now = performance.now(); if (now - lastSend > 33) sendGizmo(false); });
function sendGizmo(force) {
  if (!gizmoTarget) return;
  lastSend = performance.now();
  const p = gizmoProxy.position, q = gizmoProxy.quaternion;
  send({ type: "gizmo", target: gizmoTarget, p: [p.x, p.y, p.z, q.w, q.x, q.y, q.z], start: dragStart, end: force && !dragging });
  dragStart = false;
}
function applyGizmo(g) {
  if (ROLE !== "world") return;
  if (!g) { if (gizmo.object) gizmo.detach(); gizmoTarget = null; return; }
  if (gizmoTarget !== g.target) { gizmoTarget = g.target; gizmo.attach(gizmoProxy); }
  if (!dragging) pose(gizmoProxy, g.p);
  gizmo.space = g.space === "world" ? "world" : "local";
  gizmo.setMode(g.translate_only ? "translate" : gizmoMode);
  gizmo.showX = gizmo.showY = gizmo.showZ = true;
}
addEventListener("keydown", (e) => {
  if (e.key === "w" || e.key === "W") { gizmoMode = "translate"; gizmo.setMode("translate"); }
  if (e.key === "e" || e.key === "E" || e.key === "r" || e.key === "R") { gizmoMode = "rotate"; gizmo.setMode("rotate"); }
  // the page owns the other shortcuts (Delete, Ctrl+Z, ...): hand them over (same origin)
  try { window.parent?.document?.dispatchEvent(new KeyboardEvent("keydown", { key: e.key, code: e.code, ctrlKey: e.ctrlKey, shiftKey: e.shiftKey, metaKey: e.metaKey, altKey: e.altKey, bubbles: true })); } catch (_) {}
});

// ---------------------------------------------------------------- picking
const ray = new THREE.Raycaster(), ndc = new THREE.Vector2();
let downAt = null;
renderer.domElement.addEventListener("pointerdown", (e) => { downAt = [e.clientX, e.clientY]; });
renderer.domElement.addEventListener("pointerup", (e) => {
  if (!downAt || ROLE !== "world") return;
  const moved = Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]);
  downAt = null;
  if (moved > 4 || dragging || gizmo.axis) return;
  const hit = hitAt(e.clientX, e.clientY);
  const mode = e.ctrlKey || e.metaKey ? "add" : e.shiftKey ? "range" : "replace";
  send({ type: "pick", target: hit || "", mode });
});
function hitAt(x, y) {
  const r = renderer.domElement.getBoundingClientRect();
  ndc.set(((x - r.left) / r.width) * 2 - 1, -((y - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(ndc, camera);
  const hits = ray.intersectObjects(pickables.filter((o) => o.visible !== false), true);
  for (const h of hits) { let o = h.object; while (o && !o.userData.pick) o = o.parent; if (o && visibleChain(o)) return o.userData.pick; }
  return null;
}
function visibleChain(o) { for (; o; o = o.parent) if (o.visible === false) return false; return true; }
const hover = document.getElementById("hover");
renderer.domElement.addEventListener("pointermove", (e) => {
  if (e.buttons || ROLE !== "world") { hover.style.display = "none"; return; }
  const t = hitAt(e.clientX, e.clientY);
  if (!t) { hover.style.display = "none"; return; }
  const names = { sim: "Sim Arm Cursor", real: "Real Arm Cursor", bot: "Aubo Arm" };
  let label = names[t] || t;
  if (t.startsWith("wp:")) label = "Waypoint #" + t.slice(3);
  else if (t.startsWith("obj:")) label = objCache.get(t.slice(4))?.node.userData.name || t;
  else if (t.startsWith("sample:")) label = "Sample s" + t.slice(7).replace(":", ".");
  hover.textContent = label; hover.style.left = (e.clientX + 12) + "px"; hover.style.top = (e.clientY + 10) + "px"; hover.style.display = "block";
});

// ---------------------------------------------------------------- connection
let ws = null, lastViewSeq = -1, frameCount = 0;
function send(m) { if (ws && ws.readyState === 1) ws.send(JSON.stringify(m)); }
function connect() {
  ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws/scene");
  ws.onmessage = (ev) => {
    const m = JSON.parse(ev.data);
    if (m.type === "robot") { simBot.build(m.robot); realBot.build(m.robot); return; }
    if (m.type !== "frame") return;
    frameCount++;
    simBot.apply(m.sim); realBot.apply(m.real);
    pose(simCursor, m.sim_cursor);
    realCursor.visible = !!m.real_cursor; if (m.real_cursor) pose(realCursor, m.real_cursor);
    simCursor.children[0].material.color.set(m.sim_cursor_sel ? 0xffd34d : 0x50c8ff);
    buildWaypoints(m.waypoints); buildPaths(m.paths); buildDots(m.dots); buildCtrls(m.ctrls);
    buildObjects(m.objects); buildPoses(m.poses); buildExtra(m);
    applyGizmo(m.gizmo);
    if (m.cam_view && m.cam_view.seq !== lastViewSeq) { if (lastViewSeq >= 0 || m.cam_view.seq > 0) setView(m.cam_view.view); lastViewSeq = m.cam_view.seq; }
    window.__lastFrame = m;
  };
  ws.onopen = () => { lastViewSent = ""; };
  ws.onclose = () => setTimeout(connect, 800);
}
connect();

// ---------------------------------------------------------------- camera panes
function cameraPaneView() {
  // A camera pane shows the first Camera object (or the one picked in the page's camera tabs).
  const want = params.get("cam") || window.parent?.__camTab;
  let node = null;
  for (const [id, rec] of objCache) { if (!rec.node.userData.camera) continue; if (!node || id === want) node = rec.node; }
  if (!node) return;
  node.updateWorldMatrix(true, false);
  camera.position.setFromMatrixPosition(node.matrixWorld);
  camera.quaternion.setFromRotationMatrix(node.matrixWorld);
}
if (ROLE === "camera") { orbit.enabled = false; gizmo.visible = false; }

let lastSize = "";
function fitCanvas() {
  const w = document.documentElement.clientWidth || innerWidth, h = document.documentElement.clientHeight || innerHeight;
  const key = w + "x" + h;
  if (key === lastSize || !w || !h) return;
  lastSize = key;
  camera.aspect = w / h; camera.updateProjectionMatrix(); renderer.setSize(w, h);
}
addEventListener("resize", fitCanvas);
function loop() {
  requestAnimationFrame(loop);
  fitCanvas();   // the page resizes the iframe without always firing resize (panels, camera panes)
  if (ROLE === "camera") cameraPaneView(); else { orbit.update(); reportView(); }
  renderer.render(scene, camera);
}
// The page's view cube polls /api/camera_state for the world view's yaw / pitch
// about the look-at point (as robot_runtime.camera_view_angles does for Viser).
let lastViewSent = "", lastViewAt = 0;
function reportView() {
  const now = performance.now();
  if (now - lastViewAt < 40) return;
  const d = camera.position.clone().sub(orbit.target);
  const yaw = Math.atan2(d.y, d.x) * 180 / Math.PI;
  const pitch = Math.atan2(d.z, Math.hypot(d.x, d.y) + 1e-9) * 180 / Math.PI;
  const key = yaw.toFixed(2) + "," + pitch.toFixed(2);
  if (key === lastViewSent || !ws || ws.readyState !== 1) return;
  lastViewSent = key; lastViewAt = now;
  send({ type: "view", yaw, pitch });
}
loop();
window.__viewer = { scene, camera, frames: () => frameCount };
