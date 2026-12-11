import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { TransformControls } from "three/addons/controls/TransformControls.js";
import { createShapeByKind } from "./polyhedra.js";

const viewport = document.getElementById("viewport");
const loadingEl = document.getElementById("loading");
const wasmStatusEl = document.getElementById("wasm-status");
const runBadgeEl = document.getElementById("run-badge");

// ---- Three.js Scene Setup ----
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(45, viewport.clientWidth / viewport.clientHeight, 0.05, 100);
camera.position.set(5.2, 3.8, 6.0);

const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.setSize(viewport.clientWidth, viewport.clientHeight);
viewport.appendChild(renderer.domElement);

scene.add(new THREE.AmbientLight(0xffffff, 0.55));
const dir1 = new THREE.DirectionalLight(0xffffff, 0.9);
dir1.position.set(6, 10, 7);
scene.add(dir1);
const dir2 = new THREE.DirectionalLight(0x88b8ff, 0.45);
dir2.position.set(-7, -4, -6);
scene.add(dir2);

const grid = new THREE.GridHelper(12, 24, 0x30363d, 0x1c2128);
grid.position.y = -2.2;
scene.add(grid);

const orbit = new OrbitControls(camera, renderer.domElement);
orbit.enableDamping = true;

const transform = new TransformControls(camera, renderer.domElement);
transform.setSize(0.85);
scene.add(transform.getHelper ? transform.getHelper() : transform);

let isGizmoDragging = false;
let freeDragSlot = null;
let freeDragPointerId = null;
let freeDragMoved = false;
let lastLiveRunMs = 0;
let lastRunDurationMs = 0;
let liveRunTimerId = 0;

function cancelPendingLiveRun() {
  if (liveRunTimerId) {
    clearTimeout(liveRunTimerId);
    liveRunTimerId = 0;
  }
}

function syncOrbitEnabled() {
  orbit.enabled = !isGizmoDragging && !freeDragSlot;
  transform.enabled = !freeDragSlot;
}

function maybeLiveRunBoolean() {
  if (!emberMod || !document.getElementById("chk-autorun").checked) return;
  const totalIn = (isBakedA ? bakedPolyCount : inputA.triCount) + inputB.triCount + (useMeshC ? inputC.triCount : 0);
  if (totalIn > 1200) return;
  const now = performance.now();
  const minInterval = Math.max(20, Math.min(250, lastRunDurationMs * 1.15));
  const remaining = minInterval - (now - lastLiveRunMs);
  if (remaining <= 0) {
    cancelPendingLiveRun();
    lastLiveRunMs = now;
    runBoolean();
  } else if (!liveRunTimerId) {
    liveRunTimerId = setTimeout(() => {
      liveRunTimerId = 0;
      if (!isGizmoDragging && !freeDragSlot) return;
      if (!emberMod || !document.getElementById("chk-autorun").checked) return;
      lastLiveRunMs = performance.now();
      runBoolean();
    }, Math.ceil(remaining));
  }
}

transform.addEventListener("dragging-changed", (ev) => {
  isGizmoDragging = ev.value;
  syncOrbitEnabled();
  if (!ev.value) {
    cancelPendingLiveRun();
    if (document.getElementById("chk-autorun").checked) {
      runBoolean();
    }
  }
});

transform.addEventListener("objectChange", () => {
  if (isGizmoDragging) maybeLiveRunBoolean();
});

// ---- Mesh State ----
let emberMod = null;
let currentOp = 0; // 0=unite, 1=intersect, 2=subtract, 3=xor
let randomSeed = 42;
let lastObjText = "";
let hasValidResult = false;
let useMeshC = false;
let isBakedA = false;
let bakedStepCount = 0;
let bakedPolyCount = 0;
let lastParsedResult = null;

function flatTrisToBufferGeometry(positionsF64) {
  const f32 = new Float32Array(positionsF64.length);
  for (let i = 0; i < positionsF64.length; ++i) f32[i] = positionsF64[i];
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(f32, 3));
  geo.computeVertexNormals();
  return geo;
}

function makeInputGroup(colorHex, initialPos) {
  const group = new THREE.Group();
  group.position.set(initialPos[0], initialPos[1], initialPos[2]);
  const wireMat = new THREE.MeshBasicMaterial({
    color: colorHex, wireframe: true, transparent: true, opacity: 0.45,
  });
  const ghostMat = new THREE.MeshPhongMaterial({
    color: colorHex, transparent: true, opacity: 0.14, depthWrite: false, side: THREE.DoubleSide,
  });
  // Invisible solid mesh used exclusively for click-to-select & free-drag raycasting
  const hitMat = new THREE.MeshBasicMaterial({
    transparent: true, opacity: 0, depthWrite: false, colorWrite: false, side: THREE.DoubleSide,
  });
  const wireMesh = new THREE.Mesh(new THREE.BufferGeometry(), wireMat);
  const ghostMesh = new THREE.Mesh(new THREE.BufferGeometry(), ghostMat);
  const hitMesh = new THREE.Mesh(new THREE.BufferGeometry(), hitMat);
  group.add(ghostMesh, wireMesh, hitMesh);
  scene.add(group);
  return { group, wireMesh, ghostMesh, hitMesh, localTris: null, triCount: 0 };
}

const inputA = makeInputGroup(0x58a6ff, [-0.65, 0.0, 0.0]);
const inputB = makeInputGroup(0xf78166, [0.65, 0.15, 0.1]);
const inputC = makeInputGroup(0x3fb950, [0.0, 0.55, -0.45]);
inputC.group.visible = false;

const resultGroup = new THREE.Group();
scene.add(resultGroup);

const resultMat = new THREE.MeshStandardMaterial({
  color: 0x38bdf8,
  roughness: 0.38,
  metalness: 0.12,
  flatShading: true,
  polygonOffset: true,
  polygonOffsetFactor: 1,
  polygonOffsetUnits: 1,
  side: THREE.DoubleSide,
});
const resultEdgeMat = new THREE.LineBasicMaterial({ color: 0xe6edf3, transparent: true, opacity: 0.85 });

let resultSolidMesh = null;
let resultEdgeLines = null;

function setInputShape(slot, kind, seed) {
  const data = createShapeByKind(kind, seed);
  slot.localTris = data.positions;
  slot.triCount = data.triCount;
  const geo = flatTrisToBufferGeometry(data.positions);
  slot.wireMesh.geometry.dispose();
  slot.ghostMesh.geometry.dispose();
  slot.hitMesh.geometry.dispose();
  slot.wireMesh.geometry = geo;
  slot.ghostMesh.geometry = geo.clone();
  slot.hitMesh.geometry = geo.clone();
}

function getWorldFlatTris(slot) {
  if (!slot.localTris) return new Float64Array(0);
  slot.group.updateMatrixWorld(true);
  const m = slot.group.matrixWorld.elements;
  // Upper-left 3x3 determinant: swap v1/v2 if reflected (negative scale) to keep outward winding
  const det =
    m[0] * (m[5] * m[10] - m[9] * m[6]) -
    m[4] * (m[1] * m[10] - m[9] * m[2]) +
    m[8] * (m[1] * m[6]  - m[5] * m[2]);
  const flip = det < 0;
  const src = slot.localTris;
  const out = new Float64Array(src.length);
  for (let t = 0; t < src.length; t += 9) {
    const order = flip ? [0, 6, 3] : [0, 3, 6];
    for (let v = 0; v < 3; ++v) {
      const si = t + order[v];
      const di = t + v * 3;
      const x = src[si], y = src[si + 1], z = src[si + 2];
      out[di]     = m[0] * x + m[4] * y + m[8]  * z + m[12];
      out[di + 1] = m[1] * x + m[5] * y + m[9]  * z + m[13];
      out[di + 2] = m[2] * x + m[6] * y + m[10] * z + m[14];
    }
  }
  return out;
}

// Parse ember-cpp staged-rounding OBJ into fan-triangulated solid + exact convex N-gon boundary edges
function parseResultObj(objText) {
  const verts = [];
  const triPos = [];
  const edgePos = [];
  let signedVol6 = 0;

  for (const raw of objText.split("\n")) {
    const ln = raw.trim();
    if (ln.startsWith("v ")) {
      const p = ln.split(/\s+/);
      if (p.length >= 4) {
        verts.push([parseFloat(p[1]), parseFloat(p[2]), parseFloat(p[3])]);
      }
    } else if (ln.startsWith("f ")) {
      const toks = ln.split(/\s+/).slice(1);
      const idx = [];
      let valid = toks.length >= 3;
      for (const tok of toks) {
        const k = parseInt(tok.split("/")[0], 10);
        const mapped = k < 0 ? verts.length + k : k - 1;
        if (!Number.isInteger(k) || k === 0 || mapped < 0 || mapped >= verts.length) {
          valid = false;
          break;
        }
        idx.push(mapped);
      }
      if (!valid) continue;
      // Exact convex N-gon outline edges
      for (let i = 0; i < idx.length; ++i) {
        const a = verts[idx[i]], b = verts[idx[(i + 1) % idx.length]];
        edgePos.push(a[0], a[1], a[2], b[0], b[1], b[2]);
      }
      // Fan triangulation for rendering + signed volume
      const v0 = verts[idx[0]];
      for (let i = 1; i + 1 < idx.length; ++i) {
        const v1 = verts[idx[i]], v2 = verts[idx[i + 1]];
        triPos.push(v0[0], v0[1], v0[2], v1[0], v1[1], v1[2], v2[0], v2[1], v2[2]);
        const cx = v1[1] * v2[2] - v1[2] * v2[1];
        const cy = v1[2] * v2[0] - v1[0] * v2[2];
        const cz = v1[0] * v2[1] - v1[1] * v2[0];
        signedVol6 += v0[0] * cx + v0[1] * cy + v0[2] * cz;
      }
    }
  }
  return {
    triPositions: new Float32Array(triPos),
    edgePositions: new Float32Array(edgePos),
    signedVolume: signedVol6 / 6.0,
  };
}

function updateResultGeometry(parsed) {
  if (resultSolidMesh) {
    resultSolidMesh.geometry.dispose();
    resultGroup.remove(resultSolidMesh);
    resultSolidMesh = null;
  }
  if (resultEdgeLines) {
    resultEdgeLines.geometry.dispose();
    resultGroup.remove(resultEdgeLines);
    resultEdgeLines = null;
  }
  if (parsed && parsed.triPositions.length > 0) {
    const sGeo = new THREE.BufferGeometry();
    sGeo.setAttribute("position", new THREE.BufferAttribute(parsed.triPositions, 3));
    sGeo.computeVertexNormals();
    resultSolidMesh = new THREE.Mesh(sGeo, resultMat);
    resultGroup.add(resultSolidMesh);

    const eGeo = new THREE.BufferGeometry();
    eGeo.setAttribute("position", new THREE.BufferAttribute(parsed.edgePositions, 3));
    resultEdgeLines = new THREE.LineSegments(eGeo, resultEdgeMat);
    resultGroup.add(resultEdgeLines);
  }
  syncVisibility();
}

function syncVisibility() {
  const showRes = document.getElementById("vis-result").checked;
  const showEdg = document.getElementById("vis-edges").checked;
  const showA = document.getElementById("vis-a").checked;
  const showB = document.getElementById("vis-b").checked;
  const showC = useMeshC && document.getElementById("vis-c").checked;
  if (resultSolidMesh) resultSolidMesh.visible = showRes;
  if (resultEdgeLines) resultEdgeLines.visible = showEdg;
  inputA.wireMesh.visible = showA;
  inputA.ghostMesh.visible = showA;
  inputB.wireMesh.visible = showB;
  inputB.ghostMesh.visible = showB;
  inputC.group.visible = useMeshC;
  inputC.wireMesh.visible = showC;
  inputC.ghostMesh.visible = showC;
}

function updateModeUi() {
  const bakedBadge = document.getElementById("baked-badge");
  bakedBadge.style.display = isBakedA ? "inline-flex" : "none";
  bakedBadge.textContent = `Baked CSG #${bakedStepCount}`;
  document.getElementById("btn-unbake").disabled = !isBakedA;
  document.getElementById("sel-a").disabled = isBakedA;
  document.getElementById("shape-a").disabled = isBakedA;
  document.getElementById("sel-c").disabled = !useMeshC || isBakedA;
  document.getElementById("shape-c-row").style.display = useMeshC ? "block" : "none";
  document.getElementById("vis-c-wrap").style.display = useMeshC ? "flex" : "none";
  document.getElementById("chk-mesh-c").checked = useMeshC;
  document.getElementById("chk-mesh-c").disabled = isBakedA;
  document.getElementById("op-xor").disabled = isBakedA;
  if (isBakedA && currentOp === 3) {
    currentOp = 2; // switch to Subtract when baking from XOR
    document.querySelectorAll("[data-op]").forEach((b) =>
      b.classList.toggle("active", parseInt(b.dataset.op, 10) === currentOp)
    );
  }
  syncVisibility();
}

function clearBakedState(restoreShapeA) {
  if (emberMod && emberMod._ember_wasm_clear_baked) emberMod._ember_wasm_clear_baked();
  isBakedA = false;
  bakedStepCount = 0;
  bakedPolyCount = 0;
  if (restoreShapeA) {
    inputA.group.position.set(-0.65, 0.0, 0.0);
    inputA.group.rotation.set(0, 0, 0);
    inputA.group.scale.set(1, 1, 1);
    setInputShape(inputA, document.getElementById("shape-a").value, randomSeed);
  }
  updateModeUi();
}

function setText(id, val) { document.getElementById(id).textContent = val; }

function clearResultStats() {
  for (const id of ["st-poly", "st-bnd", "st-scale", "st-cells", "st-early", "st-vol"]) {
    setText(id, "—");
  }
}

function runBoolean() {
  if (!emberMod) return;
  const worldB = getWorldFlatTris(inputB);
  const nb = inputB.triCount;
  const assumeNnc = document.getElementById("chk-nnc").checked ? 1 : 0;

  let pa = 0;
  let pb = 0;
  let pc = 0;
  let resJson = null;
  let elapsed = 0;
  try {
    pb = emberMod._malloc(worldB.byteLength);
    if (!pb) throw new Error("OOM_B");
    emberMod.HEAPF64.set(worldB, pb >>> 3);

    if (isBakedA) {
      setText("st-in", `soup(${bakedPolyCount}p) + ${nb}`);
      const t0 = performance.now();
      const resPtr = emberMod._ember_wasm_run_baked(currentOp, pb, nb, assumeNnc, 25, 14);
      elapsed = performance.now() - t0;
      resJson = JSON.parse(emberMod.UTF8ToString(resPtr));
    } else if (useMeshC) {
      const worldA = getWorldFlatTris(inputA);
      const worldC = getWorldFlatTris(inputC);
      const na = inputA.triCount;
      const nc = inputC.triCount;
      setText("st-in", `${na} + ${nb} + ${nc}`);
      pa = emberMod._malloc(worldA.byteLength);
      pc = emberMod._malloc(worldC.byteLength);
      if (!pa || !pc) throw new Error("OOM_AC");
      emberMod.HEAPF64.set(worldA, pa >>> 3);
      emberMod.HEAPF64.set(worldC, pc >>> 3);
      const t0 = performance.now();
      const resPtr = emberMod._ember_wasm_run_multi(currentOp, pa, na, pb, nb, pc, nc, 25, 14);
      elapsed = performance.now() - t0;
      resJson = JSON.parse(emberMod.UTF8ToString(resPtr));
    } else {
      const worldA = getWorldFlatTris(inputA);
      const na = inputA.triCount;
      setText("st-in", `${na} + ${nb}`);
      pa = emberMod._malloc(worldA.byteLength);
      if (!pa) throw new Error("OOM_A");
      emberMod.HEAPF64.set(worldA, pa >>> 3);
      const t0 = performance.now();
      const resPtr = emberMod._ember_wasm_run(currentOp, pa, na, pb, nb, assumeNnc, 25, 14);
      elapsed = performance.now() - t0;
      resJson = JSON.parse(emberMod.UTF8ToString(resPtr));
    }
  } catch (err) {
    runBadgeEl.textContent = String(err.message || "").startsWith("OOM") ? "OOM" : "WASM TRAP";
    runBadgeEl.className = "badge err";
    setText("st-ms", "—");
    clearResultStats();
    lastObjText = "";
    lastParsedResult = null;
    hasValidResult = false;
    updateResultGeometry(null);
    console.error("ember-wasm error:", err);
    return;
  } finally {
    if (pa) emberMod._free(pa);
    if (pb) emberMod._free(pb);
    if (pc) emberMod._free(pc);
  }

  lastRunDurationMs = elapsed;
  setText("st-ms", `${elapsed.toFixed(1)} ms`);

  if (!resJson.ok) {
    runBadgeEl.textContent =
      resJson.error === "mesh_b_outside_baked_grid"
        ? "B OUTSIDE BAKED GRID"
        : `ERR: ${resJson.error}`;
    runBadgeEl.className = "badge err";
    clearResultStats();
    lastObjText = "";
    lastParsedResult = null;
    hasValidResult = false;
    updateResultGeometry(null);
    return;
  }

  lastObjText = emberMod.UTF8ToString(emberMod._ember_wasm_get_obj());
  hasValidResult = true;
  const parsed = parseResultObj(lastObjText);
  lastParsedResult = parsed;
  updateResultGeometry(parsed);

  const modeTag = isBakedA ? "EXACT CSG" : useMeshC ? "3-MESH WNV" : "EXACT OK";
  runBadgeEl.textContent = resJson.fp_ok ? modeTag : `${modeTag} (RAT)`;
  runBadgeEl.className = "badge ok";
  setText("st-poly", String(resJson.polygons));
  setText("st-bnd", String(resJson.bounds));
  setText("st-scale", Number(resJson.scale).toLocaleString());
  setText("st-cells", resJson.used_cells ? `${resJson.cells} / ${resJson.splits} / ${resJson.leaves}` : "single-cell");
  setText("st-early", String(resJson.early_discarded));
  setText("st-vol", parsed.signedVolume.toFixed(4));
}

function applyPreset(name) {
  clearBakedState(false);
  inputA.group.rotation.set(0, 0, 0);
  inputB.group.rotation.set(0, 0, 0);
  inputC.group.rotation.set(0, 0, 0);
  inputA.group.scale.set(1, 1, 1);
  inputB.group.scale.set(1, 1, 1);
  inputC.group.scale.set(1, 1, 1);
  useMeshC = (name === "multi3");

  if (name === "random") {
    randomSeed = (randomSeed + 17) >>> 0;
    document.getElementById("shape-a").value = "random16";
    document.getElementById("shape-b").value = "random16";
    setInputShape(inputA, "random16", randomSeed);
    setInputShape(inputB, "random16", randomSeed + 101);
    inputA.group.position.set(-0.55, 0.0, 0.0);
    inputB.group.position.set(0.55, 0.1, 0.05);
  } else if (name === "coplanar") {
    // EMBER Fig. 23a style: exact shared y=±1 and z=±1 planes
    document.getElementById("shape-a").value = "box";
    document.getElementById("shape-b").value = "box";
    setInputShape(inputA, "box", 1);
    setInputShape(inputB, "box", 2);
    inputA.group.position.set(-0.5, 0.0, 0.0);
    inputB.group.position.set(0.5, 0.0, 0.0);
  } else if (name === "edgetouch") {
    // EMBER Fig. 23c: exact edge-to-edge touch (two 2x2x2 cubes touching strictly along x=0, y=0)
    document.getElementById("shape-a").value = "box";
    document.getElementById("shape-b").value = "box";
    setInputShape(inputA, "box", 1);
    setInputShape(inputB, "box", 2);
    inputA.group.position.set(-1.0, -1.0, 0.0);
    inputB.group.position.set(1.0, 1.0, 0.0);
  } else if (name === "torus_rand") {
    randomSeed = (randomSeed + 29) >>> 0;
    document.getElementById("shape-a").value = "torus";
    document.getElementById("shape-b").value = "random16";
    setInputShape(inputA, "torus", 1);
    setInputShape(inputB, "random16", randomSeed);
    inputA.group.position.set(-0.3, 0.0, 0.0);
    inputB.group.position.set(0.6, 0.15, 0.1);
  } else if (name === "multi3") {
    randomSeed = (randomSeed + 37) >>> 0;
    document.getElementById("shape-a").value = "box";
    document.getElementById("shape-b").value = "sphere1";
    document.getElementById("shape-c").value = "octa";
    setInputShape(inputA, "box", 1);
    setInputShape(inputB, "sphere1", 2);
    setInputShape(inputC, "octa", 3);
    inputA.group.position.set(-0.5, 0.0, 0.0);
    inputB.group.position.set(0.55, 0.1, 0.15);
    inputC.group.position.set(0.05, 0.55, -0.4);
  }
  updateModeUi();
  if (!useMeshC && transform.object === inputC.group) selectMesh("a");
  runBoolean();
}

function downloadText(filename, text) {
  if (!text) return;
  const blob = new Blob([text], { type: "text/plain;charset=utf-8" });
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = filename;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

// ---- UI Wiring ----
function selectMesh(which) {
  if (which === "a" && isBakedA) which = "b";
  if (which === "c" && (!useMeshC || isBakedA)) which = "b";
  const slot = which === "a" ? inputA : which === "c" ? inputC : inputB;
  transform.attach(slot.group);
  document.getElementById("sel-a").classList.toggle("active", which === "a");
  document.getElementById("sel-b").classList.toggle("active", which === "b");
  document.getElementById("sel-c").classList.toggle("active", which === "c");
}

function setGizmoMode(mode) {
  transform.setMode(mode);
  document.getElementById("mode-translate").classList.toggle("active", mode === "translate");
  document.getElementById("mode-rotate").classList.toggle("active", mode === "rotate");
  document.getElementById("mode-scale").classList.toggle("active", mode === "scale");
}

document.querySelectorAll("[data-op]").forEach((btn) => {
  btn.addEventListener("click", () => {
    if (btn.disabled) return;
    currentOp = parseInt(btn.dataset.op, 10);
    document.querySelectorAll("[data-op]").forEach((b) => b.classList.toggle("active", b === btn));
    runBoolean();
  });
});

document.getElementById("sel-a").addEventListener("click", () => selectMesh("a"));
document.getElementById("sel-b").addEventListener("click", () => selectMesh("b"));
document.getElementById("sel-c").addEventListener("click", () => selectMesh("c"));
document.getElementById("mode-translate").addEventListener("click", () => setGizmoMode("translate"));
document.getElementById("mode-rotate").addEventListener("click", () => setGizmoMode("rotate"));
document.getElementById("mode-scale").addEventListener("click", () => setGizmoMode("scale"));
document.getElementById("btn-run").addEventListener("click", runBoolean);
document.getElementById("chk-nnc").addEventListener("change", runBoolean);

document.getElementById("chk-mesh-c").addEventListener("change", (e) => {
  useMeshC = e.target.checked;
  if (useMeshC && !inputC.localTris) {
    setInputShape(inputC, document.getElementById("shape-c").value, randomSeed + 203);
  }
  updateModeUi();
  if (!useMeshC && transform.object === inputC.group) selectMesh("a");
  runBoolean();
});

document.getElementById("btn-bake").addEventListener("click", () => {
  if (!emberMod || !hasValidResult || !lastParsedResult) return;
  if (!emberMod._ember_wasm_bake_last()) return;
  isBakedA = true;
  useMeshC = false;
  bakedStepCount += 1;
  bakedPolyCount = parseInt(document.getElementById("st-poly").textContent, 10) || 0;
  // Visualize baked exact soup inside Mesh A wire at world origin (planes are fixed in exact grid)
  inputA.group.position.set(0, 0, 0);
  inputA.group.rotation.set(0, 0, 0);
  inputA.group.scale.set(1, 1, 1);
  const f64 = new Float64Array(lastParsedResult.triPositions.length);
  for (let i = 0; i < f64.length; ++i) f64[i] = lastParsedResult.triPositions[i];
  inputA.localTris = f64;
  inputA.triCount = Math.floor(f64.length / 9);
  const geo = flatTrisToBufferGeometry(f64);
  inputA.wireMesh.geometry.dispose();
  inputA.ghostMesh.geometry.dispose();
  inputA.hitMesh.geometry.dispose();
  inputA.wireMesh.geometry = geo;
  inputA.ghostMesh.geometry = geo.clone();
  inputA.hitMesh.geometry = geo.clone();
  // Pull Mesh B slightly toward origin so next cut stays inside the baked grid and is immediately visible
  inputB.group.position.multiplyScalar(0.65);
  inputB.group.position.y *= 0.85;
  if (currentOp === 0) {
    currentOp = 2; // Default to Subtract for intuitive sculptural CSG carving
    document.querySelectorAll("[data-op]").forEach((b) =>
      b.classList.toggle("active", parseInt(b.dataset.op, 10) === currentOp)
    );
  }
  updateModeUi();
  selectMesh("b");
  runBoolean();
});

document.getElementById("btn-unbake").addEventListener("click", () => {
  clearBakedState(true);
  selectMesh("a");
  runBoolean();
});

document.getElementById("btn-new-random").addEventListener("click", () => applyPreset("random"));
document.getElementById("btn-snap-z").addEventListener("click", () => {
  if (!inputA.localTris || !inputB.localTris) return;
  const wa = getWorldFlatTris(inputA);
  const wb = getWorldFlatTris(inputB);
  if (wa.length === 0 || wb.length === 0) return;
  let minA = Infinity, minB = Infinity;
  for (let i = 2; i < wa.length; i += 3) if (wa[i] < minA) minA = wa[i];
  for (let i = 2; i < wb.length; i += 3) if (wb[i] < minB) minB = wb[i];
  inputB.group.position.z += (minA - minB);
  runBoolean();
});

document.getElementById("shape-a").addEventListener("change", (e) => {
  randomSeed = (randomSeed + 7) >>> 0;
  setInputShape(inputA, e.target.value, randomSeed);
  runBoolean();
});
document.getElementById("shape-b").addEventListener("change", (e) => {
  randomSeed = (randomSeed + 13) >>> 0;
  setInputShape(inputB, e.target.value, randomSeed);
  runBoolean();
});
document.getElementById("shape-c").addEventListener("change", (e) => {
  randomSeed = (randomSeed + 19) >>> 0;
  setInputShape(inputC, e.target.value, randomSeed);
  runBoolean();
});
document.querySelectorAll("[data-preset]").forEach((btn) => {
  btn.addEventListener("click", () => applyPreset(btn.dataset.preset));
});

["vis-result", "vis-edges", "vis-a", "vis-b", "vis-c"].forEach((id) => {
  document.getElementById(id).addEventListener("change", syncVisibility);
});

document.getElementById("btn-dl-obj").addEventListener("click", () => downloadText("ember_result.obj", lastObjText));
document.getElementById("btn-dl-soup").addEventListener("click", () => {
  if (!emberMod || !hasValidResult) return;
  downloadText("ember_result.soup", emberMod.UTF8ToString(emberMod._ember_wasm_get_soup()));
});

// ---- Direct Click-to-Select & Free-Drag on 3D Meshes ----
const raycaster = new THREE.Raycaster();
const pointerNdc = new THREE.Vector2();
const dragPlane = new THREE.Plane();
const dragHitPt = new THREE.Vector3();
const dragOffset = new THREE.Vector3();
const dragCamDir = new THREE.Vector3();

function updatePointerNdc(ev) {
  const rect = renderer.domElement.getBoundingClientRect();
  if (rect.width <= 0 || rect.height <= 0) return false;
  pointerNdc.x = ((ev.clientX - rect.left) / rect.width) * 2 - 1;
  pointerNdc.y = -((ev.clientY - rect.top) / rect.height) * 2 + 1;
  return true;
}

function pickInputSlot(ev) {
  if (!inputB.localTris) return null;
  if (!updatePointerNdc(ev)) return null;
  raycaster.setFromCamera(pointerNdc, camera);
  const targets = [];
  if (!isBakedA && inputA.localTris) targets.push(inputA.hitMesh);
  targets.push(inputB.hitMesh);
  if (useMeshC && !isBakedA && inputC.localTris) targets.push(inputC.hitMesh);
  const hits = raycaster.intersectObjects(targets, false);
  if (hits.length === 0) return null;
  const obj = hits[0].object;
  if (obj === inputA.hitMesh) return { which: "a", slot: inputA };
  if (obj === inputC.hitMesh) return { which: "c", slot: inputC };
  return { which: "b", slot: inputB };
}

function endFreeDrag(runFinal) {
  if (!freeDragSlot) return;
  cancelPendingLiveRun();
  const shouldRun = runFinal && freeDragMoved && document.getElementById("chk-autorun").checked;
  const pid = freeDragPointerId;
  freeDragSlot = null;
  freeDragPointerId = null;
  freeDragMoved = false;
  syncOrbitEnabled();
  renderer.domElement.style.cursor = "";
  if (pid !== null) {
    try { renderer.domElement.releasePointerCapture(pid); } catch { /* ignore */ }
  }
  if (shouldRun) runBoolean();
}

renderer.domElement.addEventListener("pointerdown", (ev) => {
  if (ev.button !== 0 || isGizmoDragging || transform.axis !== null) return;
  const picked = pickInputSlot(ev);
  if (!picked) return;
  selectMesh(picked.which);
  camera.getWorldDirection(dragCamDir);
  dragPlane.setFromNormalAndCoplanarPoint(dragCamDir, picked.slot.group.position);
  if (raycaster.ray.intersectPlane(dragPlane, dragHitPt)) {
    dragOffset.copy(picked.slot.group.position).sub(dragHitPt);
    freeDragSlot = picked.slot;
    freeDragPointerId = ev.pointerId;
    freeDragMoved = false;
    syncOrbitEnabled();
    renderer.domElement.style.cursor = "grabbing";
    try { renderer.domElement.setPointerCapture(ev.pointerId); } catch { /* ignore */ }
  }
}, { capture: true });

renderer.domElement.addEventListener("pointermove", (ev) => {
  if (freeDragSlot) {
    if (ev.pointerId !== freeDragPointerId) return;
    if (!updatePointerNdc(ev)) return;
    raycaster.setFromCamera(pointerNdc, camera);
    if (raycaster.ray.intersectPlane(dragPlane, dragHitPt)) {
      freeDragSlot.group.position.copy(dragHitPt).add(dragOffset);
      freeDragMoved = true;
      maybeLiveRunBoolean();
    }
    return;
  }
  if (!isGizmoDragging && transform.axis === null) {
    const picked = pickInputSlot(ev);
    renderer.domElement.style.cursor = picked ? "grab" : "";
  }
});

renderer.domElement.addEventListener("pointerup", (ev) => {
  if (freeDragSlot && ev.pointerId === freeDragPointerId) endFreeDrag(true);
});
renderer.domElement.addEventListener("pointercancel", (ev) => {
  if (freeDragSlot && ev.pointerId === freeDragPointerId) endFreeDrag(false);
});
window.addEventListener("blur", () => endFreeDrag(false));

window.addEventListener("keydown", (e) => {
  if (e.target.tagName === "SELECT" || e.target.tagName === "INPUT") return;
  if (e.key === "w" || e.key === "W") setGizmoMode("translate");
  else if (e.key === "e" || e.key === "E") setGizmoMode("rotate");
  else if (e.key === "r" || e.key === "R") setGizmoMode("scale");
});

window.addEventListener("resize", () => {
  camera.aspect = viewport.clientWidth / viewport.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(viewport.clientWidth, viewport.clientHeight);
});

// ---- Animation Loop & WASM Boot ----
function animate() {
  requestAnimationFrame(animate);
  orbit.update();
  renderer.render(scene, camera);
}
animate();

if (typeof window.createEmberModule !== "function") {
  loadingEl.textContent = "ember_wasm.js not found — build locally with: bash demo/build_wasm.sh";
  wasmStatusEl.textContent = "WASM Missing";
  wasmStatusEl.className = "badge err";
} else {
  Promise.resolve()
    .then(() => window.createEmberModule())
    .then((M) => {
      emberMod = M;
      const fpCode = M._ember_wasm_check_fp();
      wasmStatusEl.textContent = fpCode === 0 ? "WASM Ready (FP OK)" : "WASM Ready (Rational)";
      wasmStatusEl.className = "badge ok";
      loadingEl.style.display = "none";
      selectMesh("a");
      applyPreset("random");
    })
    .catch((err) => {
      loadingEl.textContent = `Failed to load WASM: ${err}`;
      wasmStatusEl.textContent = "WASM Error";
      wasmStatusEl.className = "badge err";
    });
}
