"""Targeted BSP validation of high-confidence Phase-4 nav candidates.

Screens saved v74 caches for standing, narrow steep triangles with one
anomalous vertex next to a coherent flat pair, then samples the BSP world
floor at points inside the triangle. Results are candidate validation
evidence, not a claim of defect prevalence: static props, displacements and
non-world brush entities are not classified here.
"""
import json
import sys
from pathlib import Path

import numpy as np

import nav_inspect as ni

ROOT = Path(__file__).resolve().parent.parent
CACHES = ROOT / "output/nav_realmap/v74_caches"
OUT = ROOT / "output/nav_realmap/v74_phase4_validation.json"
TF_MAPS = ni.TF_MAPS
WALKABLE_NZ = 0.7009
FLOOR_NZ = 0.30


def tri_normals(tris):
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    n = np.cross(b - a, c - a)
    nl = np.linalg.norm(n, axis=1)
    nz = np.divide(np.abs(n[:, 2]), nl, out=np.zeros_like(nl), where=nl > 1e-8)
    return nz


def candidate_triangles(nav):
    tris = nav["tris"].astype(np.float64)
    areas = nav["areas"]
    n = len(tris)
    nz = tri_normals(tris)
    zrange = tris[:, :, 2].max(1) - tris[:, :, 2].min(1)
    xspan = tris[:, :, 0].max(1) - tris[:, :, 0].min(1)
    yspan = tris[:, :, 1].max(1) - tris[:, :, 1].min(1)
    minspan = np.minimum(xspan, yspan)
    ratio = np.divide(zrange, minspan, out=np.zeros_like(zrange), where=minspan > 0.01)
    stand = areas == 1
    bad_normal = stand & (nz < WALKABLE_NZ)
    high_ratio = stand & (zrange > 24.0) & (ratio > 8.0)
    rows = []
    for idx in np.nonzero(bad_normal | high_ratio)[0]:
        zs = tris[idx, :, 2]
        anom = None
        pair = None
        for k in range(3):
            oth_idx = [j for j in range(3) if j != k]
            if abs(zs[oth_idx[0]] - zs[oth_idx[1]]) <= 8.0 and abs(zs[k] - float(np.median(zs[oth_idx]))) > 24.0:
                anom = k
                pair = oth_idx
                break
        if anom is None:
            continue
        rows.append({
            "node": int(idx), "tri": tris[idx], "anom": anom, "pair": pair,
            "flatZ": float((zs[pair[0]] + zs[pair[1]]) * 0.5),
            "anomZ": float(zs[anom]), "absNormalZ": float(nz[idx]),
            "zRange": float(zrange[idx]), "heightToWidthRatio": float(ratio[idx]),
            "steepNormal": bool(bad_normal[idx]), "highRatio": bool(high_ratio[idx]),
        })
    rows.sort(key=lambda r: (-int(r["highRatio"]), -abs(r["anomZ"] - r["flatZ"]),
                             r["absNormalZ"], -r["heightToWidthRatio"]))
    return rows


class BspFloor:
    def __init__(self, path):
        world = ni.load_bsp_world(path)
        faces = world["faces"]
        normals = world["normals"]
        keep = normals[:, 2] > FLOOR_NZ
        self.tris = faces[keep].astype(np.float64)
        a = self.tris[:, 0, :2]
        b = self.tris[:, 1, :2]
        c = self.tris[:, 2, :2]
        self.den = (b[:, 1] - c[:, 1]) * (a[:, 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (a[:, 1] - c[:, 1])
        self.ok = np.abs(self.den) > 1e-9

    def heights_at(self, x, y, ref_z, below=120.0, above=30.0):
        if not len(self.tris):
            return np.array([])
        a = self.tris[:, 0, :2]
        b = self.tris[:, 1, :2]
        c = self.tris[:, 2, :2]
        den = self.den
        l1 = np.zeros(len(self.tris))
        l2 = np.zeros(len(self.tris))
        l1[self.ok] = ((b[self.ok, 1] - c[self.ok, 1]) * (x - c[self.ok, 0])
                       + (c[self.ok, 0] - b[self.ok, 0]) * (y - c[self.ok, 1])) / den[self.ok]
        l2[self.ok] = ((c[self.ok, 1] - a[self.ok, 1]) * (x - c[self.ok, 0])
                       + (a[self.ok, 0] - c[self.ok, 0]) * (y - c[self.ok, 1])) / den[self.ok]
        l3 = 1.0 - l1 - l2
        inside = self.ok & (l1 >= -1e-5) & (l2 >= -1e-5) & (l3 >= -1e-5)
        idx = np.nonzero(inside)[0]
        if not len(idx):
            return np.array([])
        z = l1[idx] * self.tris[idx, 0, 2] + l2[idx] * self.tris[idx, 1, 2] + l3[idx] * self.tris[idx, 2, 2]
        return z[(z >= ref_z - below) & (z <= ref_z + above)]


def sample_triangle(row):
    tri = row["tri"]
    a, b, c = tri[0], tri[1], tri[2]
    weights = [
        (0.34, 0.33, 0.33),
        (0.55, 0.25, 0.20),
        (0.20, 0.55, 0.25),
        (0.20, 0.25, 0.55),
        (0.45, 0.45, 0.10),
        (0.45, 0.10, 0.45),
        (0.10, 0.45, 0.45),
    ]
    out = []
    for wa, wb, wc in weights:
        p = a * wa + b * wb + c * wc
        out.append((float(p[0]), float(p[1]), float(p[2])))
    return out


def validate_map(cache_path, bsp_path, limit=24):
    nav = ni.load_navc(cache_path)
    rows = candidate_triangles(nav)
    if not rows:
        return {"map": cache_path.stem, "candidatesTested": 0, "validated": [], "summary": {}}
    floor = BspFloor(bsp_path)
    validated = []
    for row in rows[:limit]:
        samples = sample_triangle(row)
        floor_z = []
        nav_z = []
        for x, y, z in samples:
            hits = floor.heights_at(x, y, row["flatZ"])
            if len(hits):
                floor_z.append(float(hits.max()))
                nav_z.append(z)
        if len(floor_z) < 4:
            continue
        floor_arr = np.array(floor_z)
        nav_arr = np.array(nav_z)
        if float(floor_arr.max() - floor_arr.min()) > 12.0:
            continue
        delta = nav_arr - floor_arr
        below = int((delta < -4.0).sum())
        above = int((delta > 20.0).sum())
        if below < 2 and above < 2:
            continue
        validated.append({
            "node": row["node"],
            "triangle": [[round(float(v), 2) for v in p] for p in row["tri"]],
            "anomalousVertex": int(row["anom"]),
            "flatZ": round(row["flatZ"], 2),
            "anomalousZ": round(row["anomZ"], 2),
            "absNormalZ": round(row["absNormalZ"], 4),
            "zRange": round(row["zRange"], 2),
            "heightToWidthRatio": round(row["heightToWidthRatio"], 2),
            "steepNormal": row["steepNormal"], "highRatio": row["highRatio"],
            "samplesWithBspFloor": len(floor_z),
            "physicalFloorMin": round(float(floor_arr.min()), 2),
            "physicalFloorMax": round(float(floor_arr.max()), 2),
            "belowFloorSamples": below,
            "aboveFloorSamples": above,
            "minDelta": round(float(delta.min()), 2),
            "maxDelta": round(float(delta.max()), 2),
        })
    validated.sort(key=lambda r: (min(r["minDelta"], -(r["maxDelta"] - 4.0)), -int(r["highRatio"])))
    return {
        "map": cache_path.stem,
        "oneAnomalousVertexCandidates": len(rows),
        "candidatesTested": min(len(rows), limit),
        "validated": validated,
        "summary": {
            "physicalMismatchCandidates": len(validated),
            "belowFloorCandidates": sum(1 for r in validated if r["belowFloorSamples"] >= 2),
            "aboveFloorCandidates": sum(1 for r in validated if r["aboveFloorSamples"] >= 2),
        },
    }


def main():
    if len(sys.argv) > 1:
        names = sys.argv[1:]
    else:
        names = ["cp_process_final", "cp_snakewater_final1", "ctf_foundry", "ctf_haarp", "pl_badwater", "pl_upward"]
    report = {"cacheDir": str(CACHES), "maps": [], "thresholds": {
        "walkableNormalAbsZ": WALKABLE_NZ, "floorNormalZ": FLOOR_NZ,
        "flatPairDeltaMax": 8.0, "anomalousVertexDeltaMin": 24.0,
        "belowFloorHu": -4.0, "aboveFloorHu": 20.0, "physicalFloorRangeMax": 12.0}}
    total = 0
    for name in names:
        cache = CACHES / (name + ".navc")
        bsp = TF_MAPS / (name + ".bsp")
        if not cache.exists() or not bsp.exists():
            print(f"skip {name}: missing cache/BSP")
            continue
        result = validate_map(cache, bsp)
        report["maps"].append(result)
        total += len(result["validated"])
        print(f"{name}: oneWeird={result['oneAnomalousVertexCandidates']} "
              f"tested={result['candidatesTested']} validated={len(result['validated'])} "
              f"below={result['summary'].get('belowFloorCandidates', 0)} "
              f"above={result['summary'].get('aboveFloorCandidates', 0)}")
        for r in result["validated"][:4]:
            print(f"  node={r['node']} tri={r['triangle']} floor={r['physicalFloorMin']}..{r['physicalFloorMax']} "
                  f"below={r['belowFloorSamples']} above={r['aboveFloorSamples']} "
                  f"minDelta={r['minDelta']} maxDelta={r['maxDelta']} "
                  f"steep={r['steepNormal']} high={r['highRatio']}")
    report["totalValidated"] = total
    OUT.write_text(json.dumps(report, indent=2) + "\n")
    print(f"totalValidated={total} -> {OUT}")


if __name__ == "__main__":
    main()
