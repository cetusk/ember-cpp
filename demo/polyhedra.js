// Pure-JS watertight outward-oriented polyhedra generators for the ember-cpp WASM demo.
// Every generator returns { positions: Float64Array (9 * nTris), triCount: number }.

export function mulberry32(seed) {
  let a = seed >>> 0;
  return function () {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
function cross(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}
function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function norm(a) { return Math.hypot(a[0], a[1], a[2]); }
function normalize(a) {
  const n = norm(a);
  return n > 0 ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 1];
}

function packTriangles(verts, faces) {
  // Verify positive signed volume; flip all faces if needed
  let vol6 = 0;
  for (const [i, j, k] of faces) {
    vol6 += dot(verts[i], cross(verts[j], verts[k]));
  }
  const flip = vol6 < 0;
  const out = new Float64Array(faces.length * 9);
  let off = 0;
  for (const [i, j, k] of faces) {
    const a = verts[i];
    const b = verts[flip ? k : j];
    const c = verts[flip ? j : k];
    out[off++] = a[0]; out[off++] = a[1]; out[off++] = a[2];
    out[off++] = b[0]; out[off++] = b[1]; out[off++] = b[2];
    out[off++] = c[0]; out[off++] = c[1]; out[off++] = c[2];
  }
  return { positions: out, triCount: faces.length };
}

function makeHex(p000, p100, p110, p010, p001, p101, p111, p011) {
  const verts = [p000, p100, p110, p010, p001, p101, p111, p011];
  const quads = [
    [0, 3, 2, 1], // -z
    [4, 5, 6, 7], // +z
    [0, 1, 5, 4], // -y
    [3, 7, 6, 2], // +y
    [0, 4, 7, 3], // -x
    [1, 2, 6, 5], // +x
  ];
  const faces = [];
  for (const [a, b, c, d] of quads) {
    faces.push([a, b, c], [a, c, d]);
  }
  return packTriangles(verts, faces);
}

export function makeBox(sx = 2, sy = 2, sz = 2) {
  const hx = sx / 2, hy = sy / 2, hz = sz / 2;
  return makeHex(
    [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
    [-hx, -hy,  hz], [hx, -hy,  hz], [hx, hy,  hz], [-hx, hy,  hz]
  );
}

export function makeSlantedPrism(sx = 1.8, sy = 1.8, sz = 2.2, shearX = 0.65, shearY = 0.35) {
  const hx = sx / 2, hy = sy / 2, hz = sz / 2;
  return makeHex(
    [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
    [-hx + shearX, -hy + shearY, hz], [hx + shearX, -hy + shearY, hz],
    [hx + shearX, hy + shearY, hz], [-hx + shearX, hy + shearY, hz]
  );
}

export function makeOctahedron(r = 1.45) {
  const verts = [
    [r, 0, 0], [-r, 0, 0],
    [0, r, 0], [0, -r, 0],
    [0, 0, r], [0, 0, -r],
  ];
  const faces = [
    [0, 2, 4], [2, 1, 4], [1, 3, 4], [3, 0, 4],
    [2, 0, 5], [1, 2, 5], [3, 1, 5], [0, 3, 5],
  ];
  return packTriangles(verts, faces);
}

export function makeGeodesicSphere(subdiv = 1, radius = 1.25) {
  const phi = (1 + Math.sqrt(5)) / 2;
  let verts = [
    [-1, phi, 0], [1, phi, 0], [-1, -phi, 0], [1, -phi, 0],
    [0, -1, phi], [0, 1, phi], [0, -1, -phi], [0, 1, -phi],
    [phi, 0, -1], [phi, 0, 1], [-phi, 0, -1], [-phi, 0, 1],
  ].map((v) => normalize(v));
  let faces = [
    [0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11],
    [1, 5, 9], [5, 11, 4], [11, 10, 2], [10, 7, 6], [7, 1, 8],
    [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8], [3, 8, 9],
    [4, 9, 5], [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1],
  ];
  for (let s = 0; s < subdiv; ++s) {
    const midCache = new Map();
    const mid = (i, j) => {
      const key = i < j ? `${i}_${j}` : `${j}_${i}`;
      if (midCache.has(key)) return midCache.get(key);
      const a = verts[i], b = verts[j];
      const idx = verts.length;
      verts.push(normalize([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2]));
      midCache.set(key, idx);
      return idx;
    };
    const next = [];
    for (const [a, b, c] of faces) {
      const ab = mid(a, b), bc = mid(b, c), ca = mid(c, a);
      next.push([a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]);
    }
    faces = next;
  }
  verts = verts.map((v) => [v[0] * radius, v[1] * radius, v[2] * radius]);
  return packTriangles(verts, faces);
}

export function makeTorus(R = 1.05, r = 0.42, segU = 16, segV = 8) {
  const verts = [];
  for (let i = 0; i < segU; ++i) {
    const u = (2 * Math.PI * i) / segU;
    const cu = Math.cos(u), su = Math.sin(u);
    for (let j = 0; j < segV; ++j) {
      const v = (2 * Math.PI * j) / segV;
      const cv = Math.cos(v), sv = Math.sin(v);
      const rad = R + r * cv;
      verts.push([rad * cu, rad * su, r * sv]);
    }
  }
  const faces = [];
  for (let i = 0; i < segU; ++i) {
    const ni = (i + 1) % segU;
    for (let j = 0; j < segV; ++j) {
      const nj = (j + 1) % segV;
      const a = i * segV + j;
      const b = ni * segV + j;
      const c = ni * segV + nj;
      const d = i * segV + nj;
      faces.push([a, b, c], [a, c, d]);
    }
  }
  return packTriangles(verts, faces);
}

// Exact-orientation 3D incremental convex hull of random points on a perturbed sphere.
// Guarantees a closed, outward-oriented, non-degenerate convex polyhedron.
export function makeRandomConvexPolyhedron(seed = 1, numPoints = 18, radius = 1.25) {
  for (let attempt = 0; attempt < 12; ++attempt) {
    const rng = mulberry32((seed + attempt * 7919) >>> 0);
    const pts = [];
    const ax = 0.8 + 0.5 * rng();
    const ay = 0.8 + 0.5 * rng();
    const az = 0.8 + 0.5 * rng();
    for (let i = 0; i < numPoints; ++i) {
      // Uniform direction on sphere via cylindrical equal-area
      const z = 2 * rng() - 1;
      const phi = 2 * Math.PI * rng();
      const s = Math.sqrt(Math.max(0, 1 - z * z));
      const rad = radius * (0.82 + 0.36 * rng());
      // Round slightly so points aren't artificially microscopic
      pts.push([
        Math.round(rad * ax * s * Math.cos(phi) * 1e5) / 1e5,
        Math.round(rad * ay * s * Math.sin(phi) * 1e5) / 1e5,
        Math.round(rad * az * z * 1e5) / 1e5,
      ]);
    }

    // 1. Initial non-degenerate tetrahedron
    let i0 = 0, i1 = 0;
    for (let i = 1; i < pts.length; ++i) {
      if (pts[i][0] < pts[i0][0]) i0 = i;
      if (pts[i][0] > pts[i1][0]) i1 = i;
    }
    if (i0 === i1) continue;
    const d01 = sub(pts[i1], pts[i0]);
    let i2 = -1, best2 = 1e-6;
    for (let i = 0; i < pts.length; ++i) {
      if (i === i0 || i === i1) continue;
      const area = norm(cross(d01, sub(pts[i], pts[i0])));
      if (area > best2) { best2 = area; i2 = i; }
    }
    if (i2 < 0) continue;
    const n012 = cross(d01, sub(pts[i2], pts[i0]));
    let i3 = -1, best3 = 1e-6;
    for (let i = 0; i < pts.length; ++i) {
      if (i === i0 || i === i1 || i === i2) continue;
      const vol = Math.abs(dot(n012, sub(pts[i], pts[i0])));
      if (vol > best3) { best3 = vol; i3 = i; }
    }
    if (i3 < 0) continue;

    // Centroid strictly inside tetrahedron
    const cen = [
      (pts[i0][0] + pts[i1][0] + pts[i2][0] + pts[i3][0]) / 4,
      (pts[i0][1] + pts[i1][1] + pts[i2][1] + pts[i3][1]) / 4,
      (pts[i0][2] + pts[i1][2] + pts[i2][2] + pts[i3][2]) / 4,
    ];
    const makeFace = (a, b, c) => {
      let n = cross(sub(pts[b], pts[a]), sub(pts[c], pts[a]));
      if (dot(n, sub(pts[a], cen)) < 0) {
        const tmp = b; b = c; c = tmp;
        n = [-n[0], -n[1], -n[2]];
      }
      const len = norm(n);
      if (len < 1e-9) return null;
      return { a, b, c, n: [n[0] / len, n[1] / len, n[2] / len] };
    };

    let hull = [
      makeFace(i0, i1, i2),
      makeFace(i0, i1, i3),
      makeFace(i1, i2, i3),
      makeFace(i2, i0, i3),
    ];
    if (hull.some((f) => f === null)) continue;

    // 2. Incremental insertion
    let ok = true;
    for (let pi = 0; pi < pts.length; ++pi) {
      if (pi === i0 || pi === i1 || pi === i2 || pi === i3) continue;
      const p = pts[pi];
      const visible = [];
      const kept = [];
      for (const f of hull) {
        const dist = dot(f.n, sub(p, pts[f.a]));
        if (dist > 1e-6) visible.push(f);
        else kept.push(f);
      }
      if (visible.length === 0) continue;

      // Horizon edges: directed edge (u, v) in visible whose reverse (v, u) is not in visible
      const visEdges = new Set();
      for (const f of visible) {
        visEdges.add(`${f.a}_${f.b}`);
        visEdges.add(`${f.b}_${f.c}`);
        visEdges.add(`${f.c}_${f.a}`);
      }
      const horizon = [];
      for (const f of visible) {
        for (const [u, v] of [[f.a, f.b], [f.b, f.c], [f.c, f.a]]) {
          if (!visEdges.has(`${v}_${u}`)) horizon.push([u, v]);
        }
      }
      for (const [u, v] of horizon) {
        const nf = makeFace(u, v, pi);
        if (!nf) { ok = false; break; }
        kept.push(nf);
      }
      if (!ok) break;
      hull = kept;
    }

    if (!ok || hull.length < 4) continue;
    // Check Euler manifoldness & no tiny sliver faces
    let minArea = Infinity;
    const edgeCount = new Map();
    for (const f of hull) {
      const area = 0.5 * norm(cross(sub(pts[f.b], pts[f.a]), sub(pts[f.c], pts[f.a])));
      if (area < minArea) minArea = area;
      for (const [u, v] of [[f.a, f.b], [f.b, f.c], [f.c, f.a]]) {
        const k = `${u}_${v}`;
        edgeCount.set(k, (edgeCount.get(k) || 0) + 1);
      }
    }
    let closed = true;
    for (const [k, cnt] of edgeCount.entries()) {
      const [u, v] = k.split("_");
      if (cnt !== 1 || edgeCount.get(`${v}_${u}`) !== 1) { closed = false; break; }
    }
    if (closed && minArea > 1e-5) {
      return packTriangles(pts, hull.map((f) => [f.a, f.b, f.c]));
    }
  }
  return makeOctahedron(radius);
}

export function createShapeByKind(kind, seed = 1) {
  switch (kind) {
    case "random16": return makeRandomConvexPolyhedron(seed, 16, 1.25);
    case "random32": return makeRandomConvexPolyhedron(seed, 32, 1.25);
    case "box":      return makeBox(2.0, 2.0, 2.0);
    case "prism":    return makeSlantedPrism(1.8, 1.8, 2.2, 0.7, 0.35);
    case "octa":     return makeOctahedron(1.5);
    case "sphere1":  return makeGeodesicSphere(1, 1.25);
    case "sphere2":  return makeGeodesicSphere(2, 1.25);
    case "torus":    return makeTorus(1.05, 0.42, 16, 8);
    default:         return makeRandomConvexPolyhedron(seed, 18, 1.25);
  }
}
