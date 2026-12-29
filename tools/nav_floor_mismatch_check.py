"""Red regression: cached nav surface must not sit below the physical floor.

Checks the saved partial-fixture cache (tile-border ramp experiment). This
demonstrates a separate static-mesh correctness defect discovered during the
fixture investigation; it is not a partial-edge feature success.
"""
import json
from pathlib import Path
import sys

import bsp_tool
import numpy as np

import nav_inspect as ni

ROOT = Path(__file__).resolve().parent.parent
BSP = ROOT / "output/nav_partial_fixture/unibox_nav_partial_edges.bsp"
NAVC = ROOT / "output/nav_partial_fixture/unibox_nav_partial_edges.navc"
OUT = ROOT / "output/nav_partial_fixture/lane6_floor_mismatch.json"


def world_tris(path):
    b = bsp_tool.load_bsp(str(path))
    verts = np.array([[v.x, v.y, v.z] for v in b.VERTICES], dtype=np.float64)
    tris = []
    for f in b.FACES:
        plane = b.PLANES[f.plane]
        n = np.array([plane.normal.x, plane.normal.y, plane.normal.z], dtype=np.float64)
        if f.side:
            n = -n
        if abs(n[2]) < 0.05:
            continue
        idx = []
        for e in range(f.num_edges):
            se = b.SURFEDGES[f.first_edge + e]
            k = abs(se)
            if k >= len(b.EDGES):
                continue
            e0, e1 = b.EDGES[k]
            idx.append(e1 if se < 0 else e0)
        if len(idx) < 3:
            continue
        v0 = verts[idx[0]]
        for j in range(1, len(idx) - 1):
            tri = np.stack([v0, verts[idx[j]], verts[idx[j + 1]]])
            if tri[:, 0].min() > 750 or tri[:, 0].max() < 200 or tri[:, 1].min() > 2800 or tri[:, 1].max() < 2400:
                continue
            if tri[:, 2].min() < -250 or tri[:, 2].max() > 100:
                continue
            tris.append(tri)
    return tris


def floor_at(tris, x, y):
    best = None
    for tri in tris:
        a, b, c = tri
        den = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(den) < 1e-9:
            continue
        l1 = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / den
        l2 = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / den
        l3 = 1 - l1 - l2
        if l1 >= -1e-6 and l2 >= -1e-6 and l3 >= -1e-6:
            z = l1 * a[2] + l2 * b[2] + l3 * c[2]
            if best is None or z > best:
                best = float(z)
    return best


def main():
    tris = world_tris(BSP)
    nav = ni.load_navc(NAVC)
    node = 100
    tri = nav["tris"][node]
    a, b, c = tri
    v0, v1 = b - a, c - a
    mat = np.array([[v0[0], v1[0]], [v0[1], v1[1]]])
    samples = []
    for y in range(2520, 2701, 12):
        for x in (475.0, 477.0, 479.0):
            uv = np.linalg.solve(mat, np.array([x - a[0], y - a[1]]))
            u, v = float(uv[0]), float(uv[1])
            if u >= -1e-4 and v >= -1e-4 and u + v <= 1 + 1e-4:
                nz = float(a[2] + u * v0[2] + v * v1[2])
                fz = floor_at(tris, x, y)
                if fz is not None:
                    samples.append({"x": x, "y": float(y), "navZ": round(nz, 3),
                                    "floorZ": round(fz, 3), "delta": round(nz - fz, 3)})
    mismatches = [s for s in samples if s["delta"] < -4.0]
    tile = next((t for t in nav["tiles"] if t[2] <= node < t[2] + t[3]), None)
    result = {
        "node": node,
        "tile": list(tile[:2]) if tile else None,
        "vertices": tri.tolist(),
        "area": int(nav["areas"][node]),
        "samples": samples,
        "mismatchCount": len(mismatches),
        "maxBelowFloor": min((s["delta"] for s in samples), default=0),
    }
    OUT.write_text(json.dumps(result, indent=2) + "\n")
    print(f"node={node} samples={len(samples)} mismatch={len(mismatches)} maxBelow={result['maxBelowFloor']}hu")
    print(OUT)
    raise SystemExit(1 if mismatches else 0)


if __name__ == "__main__":
    main()
