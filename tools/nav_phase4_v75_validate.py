"""Re-evaluate saved Phase-4 candidate locations against regenerated v75 caches.

Compares v74 and v75 nav geometry spatially at the same sampled XY points and
physical BSP floor reference. Connectivity is reported separately by the live
harness; this script reports coverage and floor-error changes.
"""
import json
from pathlib import Path

import numpy as np

import nav_inspect as ni
from nav_phase4_validate import BspFloor, ROOT, TF_MAPS

V74 = ROOT / "output/nav_realmap/v74_caches"
V75 = ROOT / "output/nav_realmap/v75_caches"
IN = ROOT / "output/nav_realmap/v74_phase4_validation.json"
OUT = ROOT / "output/nav_realmap/v75_targeted_validation.json"
WEIGHTS = [
    (0.34, 0.33, 0.33), (0.55, 0.25, 0.20), (0.20, 0.55, 0.25),
    (0.20, 0.25, 0.55), (0.45, 0.45, 0.10), (0.45, 0.10, 0.45),
    (0.10, 0.45, 0.45),
]


def nav_z_at(tris, x, y, floor_z):
    zs = []
    lo, hi = floor_z - 140.0, floor_z + 40.0
    for tri in tris:
        if tri[:, 2].max() < lo or tri[:, 2].min() > hi:
            continue
        a, b, c = tri
        den = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(den) < 1e-9:
            continue
        l1 = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / den
        l2 = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / den
        l3 = 1.0 - l1 - l2
        if l1 >= -1e-4 and l2 >= -1e-4 and l3 >= -1e-4:
            z = l1 * a[2] + l2 * b[2] + l3 * c[2]
            if lo <= z <= hi:
                zs.append(float(z))
    return zs


def eval_points(tris, samples, floors):
    out = {"samples": len(samples), "covered": 0, "below": 0, "above": 0,
           "minDelta": 0.0, "maxDelta": 0.0}
    if not samples:
        return out
    deltas = []
    for (x, y), fz in zip(samples, floors):
        zs = nav_z_at(tris, x, y, fz)
        if not zs:
            continue
        out["covered"] += 1
        lo = min(zs) - fz
        hi = max(zs) - fz
        deltas.extend([lo, hi])
        if lo < -4.0:
            out["below"] += 1
        if hi > 20.0:
            out["above"] += 1
    if deltas:
        out["minDelta"] = round(min(deltas), 2)
        out["maxDelta"] = round(max(deltas), 2)
    return out


def main():
    src = json.loads(IN.read_text())
    report = {"sourceCandidates": str(IN), "maps": [], "totals": {
        "candidates": 0, "v74BelowCandidates": 0, "v75BelowCandidates": 0,
        "fixedBelowCandidates": 0, "v75CoveragePreserved": 0}}
    for map_entry in src["maps"]:
        map_name = map_entry["map"]
        rows = [r for r in map_entry["validated"] if r["belowFloorSamples"] >= 2]
        if not rows:
            continue
        floor = BspFloor(TF_MAPS / (map_name + ".bsp"))
        tris74 = ni.load_navc(V74 / (map_name + ".navc"))["tris"].astype(np.float64)
        tris75 = ni.load_navc(V75 / (map_name + ".navc"))["tris"].astype(np.float64)
        out_rows = []
        for row in rows:
            tri = np.array(row["triangle"], dtype=np.float64)
            samples = []
            floors = []
            for wa, wb, wc in WEIGHTS:
                p = tri[0] * wa + tri[1] * wb + tri[2] * wc
                hits = floor.heights_at(float(p[0]), float(p[1]), row["flatZ"])
                if len(hits):
                    samples.append((float(p[0]), float(p[1])))
                    floors.append(float(hits.max()))
            e74 = eval_points(tris74, samples, floors)
            e75 = eval_points(tris75, samples, floors)
            report["totals"]["candidates"] += 1
            if e74["below"] >= 2:
                report["totals"]["v74BelowCandidates"] += 1
            if e75["below"] >= 2:
                report["totals"]["v75BelowCandidates"] += 1
            if e74["below"] >= 2 and e75["below"] == 0:
                report["totals"]["fixedBelowCandidates"] += 1
            if e75["covered"] >= e74["covered"]:
                report["totals"]["v75CoveragePreserved"] += 1
            out_rows.append({
                "node_v74": row["node"],
                "triangle": row["triangle"],
                "anomalousVertex": row["anomalousVertex"],
                "v74": e74, "v75": e75,
                "belowFixed": e74["below"] >= 2 and e75["below"] == 0,
                "coveragePreserved": e75["covered"] >= e74["covered"],
                "samples": samples,
            })
        report["maps"].append({"map": map_name, "candidates": out_rows})
        print(f"{map_name}: candidates={len(out_rows)} "
              f"v74Below={sum(1 for r in out_rows if r['v74']['below']>=2)} "
              f"v75Below={sum(1 for r in out_rows if r['v75']['below']>=2)} "
              f"fixed={sum(1 for r in out_rows if r['belowFixed'])} "
              f"coveragePreserved={sum(1 for r in out_rows if r['coveragePreserved'])}")
    OUT.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report["totals"], indent=2))
    print(OUT)


if __name__ == "__main__":
    main()
