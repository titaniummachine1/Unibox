"""Lightweight Phase-4 audit of preserved v74 caches.

Flags standing triangles with steep geometric normals or large vertical rise
over narrow horizontal width, checks tile-boundary concentration and nearby
contradictory elevations. This is candidate screening, not a proven defect
classification; props, displacements and stacked floors need separate proof.
"""
import json
from pathlib import Path
import sys

import numpy as np

import nav_inspect as ni

ROOT = Path(__file__).resolve().parent.parent
CACHES = ROOT / "output/nav_realmap/v74_caches"
OUT = ROOT / "output/nav_realmap/v74_steep_audit.json"
WALKABLE_NZ = 0.7009  # cos(45.5 deg)


def point_heights(x, y, tris):
    """Return (z, tri_index) for all triangles whose XY projection contains x,y."""
    a = tris[:, 0, :2]
    b = tris[:, 1, :2]
    c = tris[:, 2, :2]
    den = (b[:, 1] - c[:, 1]) * (a[:, 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (a[:, 1] - c[:, 1])
    ok = np.abs(den) > 1e-9
    l1 = np.zeros(len(tris))
    l2 = np.zeros(len(tris))
    l1[ok] = ((b[ok, 1] - c[ok, 1]) * (x - c[ok, 0]) + (c[ok, 0] - b[ok, 0]) * (y - c[ok, 1])) / den[ok]
    l2[ok] = ((c[ok, 1] - a[ok, 1]) * (x - c[ok, 0]) + (a[ok, 0] - c[ok, 0]) * (y - c[ok, 1])) / den[ok]
    l3 = 1.0 - l1 - l2
    inside = ok & (l1 >= -1e-5) & (l2 >= -1e-5) & (l3 >= -1e-5)
    idx = np.nonzero(inside)[0]
    z = l1[idx] * tris[idx, 0, 2] + l2[idx] * tris[idx, 1, 2] + l3[idx] * tris[idx, 2, 2]
    return z, idx


def main():
    report = {"cacheDir": str(CACHES), "maps": [], "thresholds": {
        "walkableNormalAbsZ": WALKABLE_NZ, "highRatioMinZRange": 24.0,
        "highRatioMin": 8.0, "contradictionDeltaZ": 24.0}}
    for cache in sorted(CACHES.glob("*.navc")):
        nav = ni.load_navc(cache)
        tris = nav["tris"].astype(np.float64)
        areas = nav["areas"]
        n = len(tris)
        a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
        normals = np.cross(b - a, c - a)
        nl = np.linalg.norm(normals, axis=1)
        absnz = np.divide(np.abs(normals[:, 2]), nl, out=np.zeros_like(nl), where=nl > 1e-8)
        zrange = tris[:, :, 2].max(1) - tris[:, :, 2].min(1)
        xspan = tris[:, :, 0].max(1) - tris[:, :, 0].min(1)
        yspan = tris[:, :, 1].max(1) - tris[:, :, 1].min(1)
        minspan = np.minimum(xspan, yspan)
        ratio = np.divide(zrange, minspan, out=np.zeros_like(zrange), where=minspan > 0.01)
        stand = areas == 1
        bad_normal = stand & (absnz < WALKABLE_NZ)
        high_ratio = stand & (zrange > 24.0) & (ratio > 8.0)
        near_boundary = np.zeros(n, dtype=bool)
        tile_of = np.zeros(n, dtype=np.int32)
        tile_xy = []
        for tx, ty, base, nt in nav["tiles"]:
            lo_tx = tx * 480.0
            hi_tx = (tx + 1) * 480.0
            lo_ty = ty * 480.0
            hi_ty = (ty + 1) * 480.0
            sl = slice(base, base + nt)
            ts = tris[sl]
            if len(ts):
                dx = np.minimum(np.abs(ts[:, :, 0] - lo_tx), np.abs(ts[:, :, 0] - hi_tx)).min(1)
                dy = np.minimum(np.abs(ts[:, :, 1] - lo_ty), np.abs(ts[:, :, 1] - hi_ty)).min(1)
                near_boundary[sl] = (dx < 0.25) | (dy < 0.25)
                tile_of[sl] = len(tile_xy)
            tile_xy.append([tx, ty])
        candidates = np.nonzero(bad_normal | high_ratio)[0]
        rows = []
        for idx in candidates:
            t = tris[idx]
            cx = float((t[0, 0] + t[1, 0] + t[2, 0]) / 3.0)
            cy = float((t[0, 1] + t[1, 1] + t[2, 1]) / 3.0)
            zs, hit_idx = point_heights(cx, cy, tris)
            # Exclude the candidate itself and near-coplanar copies.
            others = [(float(z), int(hi)) for z, hi in zip(zs, hit_idx)
                      if int(hi) != int(idx) and abs(float(z) - float(t[:, 2].mean())) > 24.0]
            has_contradiction = bool(others)
            tx, ty = tile_xy[tile_of[idx]]
            rows.append({
                "node": int(idx), "tile": [int(tx), int(ty)], "area": int(areas[idx]),
                "absNormalZ": round(float(absnz[idx]), 4),
                "zRange": round(float(zrange[idx]), 2),
                "minHorizontalSpan": round(float(minspan[idx]), 2),
                "heightToWidthRatio": round(float(ratio[idx]), 2),
                "nearTileBoundary": bool(near_boundary[idx]),
                "contradictoryNearbyElevation": has_contradiction,
                "steepNormal": bool(bad_normal[idx]), "highRatio": bool(high_ratio[idx]),
                "centroid": [round(cx, 2), round(cy, 2), round(float(t[:, 2].mean()), 2)],
                "tri": [[round(float(x), 2) for x in p] for p in t],
            })
        rows.sort(key=lambda r: (-int(r["highRatio"]), -int(r["contradictoryNearbyElevation"]),
                                 -int(r["nearTileBoundary"]), r["absNormalZ"], -r["heightToWidthRatio"]))
        report["maps"].append({
            "map": cache.stem, "triangles": n, "standing": int(stand.sum()),
            "steepStandingNormal": int(bad_normal.sum()), "highHeightRatio": int(high_ratio.sum()),
            "both": int((bad_normal & high_ratio).sum()),
            "candidates": len(rows),
            "candidatesNearBoundary": sum(1 for r in rows if r["nearTileBoundary"]),
            "candidatesWithContradiction": sum(1 for r in rows if r["contradictoryNearbyElevation"]),
            "topCandidates": rows[:12],
        })
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(report, indent=2) + "\n")
    for row in report["maps"]:
        print(f"{row['map']}: tris={row['triangles']} stand={row['standing']} "
              f"steep={row['steepStandingNormal']} highRatio={row['highHeightRatio']} "
              f"candidates={row['candidates']} nearBoundary={row['candidatesNearBoundary']} "
              f"contradictory={row['candidatesWithContradiction']}")
    print(OUT)


if __name__ == "__main__":
    main()
