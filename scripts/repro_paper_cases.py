#!/usr/bin/env python3
"""Self-contained EMBER §5.4 paper stress reproduction script (Fig. 23, 24, 25a).

Generates synthetic OBJ stress meshes on the fly (zero external data required),
runs ember_bool across unite/intersect/subtract, checks t1 == t2 SHA-256
determinism, and verifies signed-volume inclusion-exclusion identities.
"""

import argparse
import hashlib
import math
import os
import subprocess
import sys
import tempfile
import time


def add_box(verts, faces, x0, y0, z0, x1, y1, z1, rot_deg=0.0):
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    th = math.radians(rot_deg)
    ct, st = math.cos(th), math.sin(th)
    corners = [
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
    ]
    base = len(verts) + 1
    for x, y, z in corners:
        if rot_deg != 0.0:
            dx, dy = x - cx, y - cy
            x, y = cx + dx * ct - dy * st, cy + dx * st + dy * ct
        verts.append((x, y, z))
    quads = [
        (0, 3, 2, 1), (4, 5, 6, 7),
        (0, 1, 5, 4), (3, 7, 6, 2),
        (0, 4, 7, 3), (1, 2, 6, 5),
    ]
    for a, b, c, d in quads:
        faces.append((base + a, base + b, base + c))
        faces.append((base + a, base + c, base + d))


def write_obj(path, verts, faces):
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        for x, y, z in verts:
            f.write(f"v {x:.17g} {y:.17g} {z:.17g}\n")
        for a, b, c in faces:
            f.write(f"f {a} {b} {c}\n")


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def obj_signed_volume(path):
    verts = []
    vol6 = 0.0
    with open(path, "r", encoding="utf-8") as f:
        for ln in f:
            if ln.startswith("v "):
                p = ln.split()
                verts.append((float(p[1]), float(p[2]), float(p[3])))
            elif ln.startswith("f "):
                idx = [int(t.split("/")[0]) - 1 for t in ln.split()[1:]]
                v0 = verts[idx[0]]
                for i in range(1, len(idx) - 1):
                    v1, v2 = verts[idx[i]], verts[idx[i + 1]]
                    cx = v1[1] * v2[2] - v1[2] * v2[1]
                    cy = v1[2] * v2[0] - v1[0] * v2[2]
                    cz = v1[0] * v2[1] - v1[1] * v2[0]
                    vol6 += v0[0] * cx + v0[1] * cy + v0[2] * cz
    return vol6 / 6.0


def build_cases(work_dir, include_20x20=False):
    cases = []

    def reg(name, va, fa, vb, fb, extra, expect_vols, is_nsi=True):
        pa = os.path.join(work_dir, f"{name}_a.obj")
        pb = os.path.join(work_dir, f"{name}_b.obj")
        write_obj(pa, va, fa)
        write_obj(pb, vb, fb)
        cases.append((name, pa, pb, extra, expect_vols, is_nsi))

    # Fig. 23a: partial overlap with 4 coplanar face pairs
    va, fa, vb, fb = [], [], [], []
    add_box(va, fa, 0, 0, 0, 4, 4, 4)
    add_box(vb, fb, 2, 0, 0, 6, 4, 4)
    reg("Fig23a_coplanar", va, fa, vb, fb, [], (96.0, 32.0, 32.0))

    # Fig. 23b: exact face-to-face touch (intersection must be empty)
    va, fa, vb, fb = [], [], [], []
    add_box(va, fa, 0, 0, 0, 4, 4, 4)
    add_box(vb, fb, 4, 0, 0, 8, 4, 4)
    reg("Fig23b_face_touch", va, fa, vb, fb, [], (128.0, 0.0, 64.0))

    # Fig. 23c: exact edge-to-edge touch
    va, fa, vb, fb = [], [], [], []
    add_box(va, fa, 0, 0, 0, 4, 4, 4)
    add_box(vb, fb, 4, 4, 0, 8, 8, 4)
    reg("Fig23c_edge_hit", va, fa, vb, fb, [], (128.0, 0.0, 64.0))

    # Fig. 23d: exact single-vertex touch
    va, fa, vb, fb = [], [], [], []
    add_box(va, fa, 0, 0, 0, 4, 4, 4)
    add_box(vb, fb, 4, 4, 4, 8, 8, 8)
    reg("Fig23d_vertex_hit", va, fa, vb, fb, [], (128.0, 0.0, 64.0))

    # Fig. 23e: inscribed diamond prism sharing exact z=0/z=4 planes and 4 edge midpoints
    va, fa, vb, fb = [], [], [], []
    add_box(va, fa, 0, 0, 0, 4, 4, 4)
    side = 2.0 * math.sqrt(2.0)
    lo = 2.0 - 0.5 * side
    hi = 2.0 + 0.5 * side
    add_box(vb, fb, lo, lo, 0, hi, hi, 4, rot_deg=45.0)
    reg("Fig23e_diamond", va, fa, vb, fb, [], (64.0, 32.0, 32.0))

    # Fig. 24: 10x10 orthogonal intersecting beams (240 tris -> 100 cubes)
    va, fa, vb, fb = [], [], [], []
    for i in range(10):
        add_box(va, fa, 2 * i, 0, 0, 2 * i + 1, 20, 1)
        add_box(vb, fb, 0, 2 * i, 0, 20, 2 * i + 1, 1)
    reg("Fig24_beams_10x10", va, fa, vb, fb, [], (300.0, 100.0, 100.0))

    if include_20x20:
        va, fa, vb, fb = [], [], [], []
        for i in range(20):
            add_box(va, fa, 2 * i, 0, 0, 2 * i + 1, 40, 1)
            add_box(vb, fb, 0, 2 * i, 0, 40, 2 * i + 1, 1)
        reg("Fig24_beams_20x20", va, fa, vb, fb, [], (1200.0, 400.0, 400.0))

    # Fig. 25a: 20 axis-aligned cubes sharing exact top/bottom planes z=0 and z=10 (non-NSI)
    va, fa, vb, fb = [], [], [], []
    for i in range(10):
        s = 0.25 * i
        add_box(va, fa, s, s, 0.0, s + 10.0, s + 10.0, 10.0)
        add_box(vb, fb, s + 0.125, s + 0.125, 0.0, s + 10.125, s + 10.125, 10.0)
    reg("Fig25a_20cubes_aa", va, fa, vb, fb, ["--leaf-threshold", "48"], None, is_nsi=False)

    return cases


def main():
    ap = argparse.ArgumentParser(description="Reproduce EMBER §5.4 stress benchmarks locally.")
    ap.add_argument("--bin", default="./build/ember_bool", help="Path to ember_bool binary")
    ap.add_argument("--threads", type=int, default=2, help="Worker thread count for parallel check")
    ap.add_argument("--include-20x20", action="store_true", help="Also run Fig. 24 20x20 beams")
    args = ap.parse_args()

    if not os.path.isfile(args.bin):
        print(f"error: binary not found: {args.bin}", file=sys.stderr)
        return 1

    with tempfile.TemporaryDirectory(prefix="ember_repro_") as tmp:
        cases = build_cases(tmp, include_20x20=args.include_20x20)
        print(f"{'Case':<20} {'Op':<9} {'t1(ms)':>8} {'tN(ms)':>8} {'Polys':>7} {'Vol(approx)':>12} {'Check':>10}")
        print("-" * 82)
        failures = 0
        for name, pa, pb, extra, expect_vols, is_nsi in cases:
            vols = {}
            for oi, op in enumerate(("unite", "intersect", "subtract")):
                s1 = os.path.join(tmp, f"{name}_{op}_t1.soup")
                s2 = os.path.join(tmp, f"{name}_{op}_tN.soup")
                o1 = os.path.join(tmp, f"{name}_{op}_t1.obj")
                r1 = os.path.join(tmp, f"{name}_{op}_t1.rep")

                t0 = time.perf_counter()
                c1 = subprocess.run(
                    [args.bin, "--op", op, "--a", pa, "--b", pb, "--out", s1,
                     "--export-obj", o1, "--report", r1, "--threads", "1"] + extra,
                    capture_output=True, text=True,
                )
                ms1 = (time.perf_counter() - t0) * 1000.0

                cmd2 = [args.bin, "--op", op, "--a", pa, "--b", pb, "--out", s2,
                        "--threads", str(args.threads)] + extra
                if is_nsi:
                    cmd2 += ["--assume-nsi", "--assume-nnc"]
                t0 = time.perf_counter()
                c2 = subprocess.run(cmd2, capture_output=True, text=True)
                ms2 = (time.perf_counter() - t0) * 1000.0

                if c1.returncode != 0 or c2.returncode != 0:
                    print(f"{name:<20} {op:<9} FAIL rc={c1.returncode}/{c2.returncode}")
                    if c1.stderr:
                        print("  t1 stderr:", c1.stderr.strip())
                    if c2.stderr:
                        print("  tN stderr:", c2.stderr.strip())
                    failures += 1
                    continue

                det_ok = sha256_file(s1) == sha256_file(s2)
                polys = -1
                with open(r1, "r", encoding="utf-8") as rf:
                    for ln in rf:
                        if ln.startswith("polygons "):
                            polys = int(ln.split()[1])
                vol = obj_signed_volume(o1)
                vols[op] = vol

                vol_ok = True
                if expect_vols is not None:
                    ref_v = expect_vols[oi]
                    tol = max(1e-3, 1e-4 * abs(ref_v))
                    vol_ok = abs(vol - ref_v) <= tol

                ok = det_ok and vol_ok
                if not ok:
                    failures += 1
                tag = "PASS" if ok else ("SHA_DIFF" if not det_ok else "VOL_DIFF")
                print(f"{name:<20} {op:<9} {ms1:8.1f} {ms2:8.1f} {polys:7d} {vol:12.4f} {tag:>10}")

            # Check inclusion-exclusion for non-self-intersecting cases
            if expect_vols is not None and len(vols) == 3:
                va = obj_signed_volume(pa)
                vb = obj_signed_volume(pb)
                err_ui = abs((vols["unite"] + vols["intersect"]) - (va + vb))
                err_si = abs((vols["subtract"] + vols["intersect"]) - va)
                if err_ui > 1e-2 or err_si > 1e-2:
                    print(f"  FAIL inclusion-exclusion on {name}: err_ui={err_ui:.4g}, err_si={err_si:.4g}")
                    failures += 1

        print("-" * 82)
        print(f"Done. failures={failures}")
        return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
