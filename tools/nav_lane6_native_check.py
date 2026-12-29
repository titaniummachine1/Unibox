"""Spatial physical-floor oracle for the native lane-6 fixture cache.

Evaluates the upper platform layer and descending ramp by world location
instead of node id. Compares against the preserved v74 cache when provided.
"""
import argparse
import hashlib
import json
import struct
from pathlib import Path

import numpy as np

import nav_floor_mismatch_check as floor_check
import nav_inspect as ni

ROOT = Path(__file__).resolve().parent.parent
BSP = ROOT / "output/nav_partial_fixture/unibox_nav_partial_edges.bsp"


def header(path):
    data = Path(path).read_bytes()
    version, hsz, bsp_key, params = struct.unpack_from("<IIQQ", data, 8)
    return {"version": version, "headerSize": hsz, "bspKey": bsp_key, "params": params,
            "bytes": len(data), "sha256": hashlib.sha256(data).hexdigest()}


def layer_z_at(tris, x, y, lo, hi):
    out = []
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
            out.append(float(l1 * a[2] + l2 * b[2] + l3 * c[2]))
    return out


def evaluate(nav_path, physical_tris):
    nav = ni.load_navc(nav_path)
    tris = nav["tris"].astype(np.float64)
    platform = {"samples": 0, "uncovered": 0, "below": 0, "above": 0,
                "minDelta": 1e9, "maxDelta": -1e9}
    for x in np.arange(246.0, 474.01, 12.0):
        for y in np.arange(2466.0, 2750.01, 12.0):
            platform["samples"] += 1
            fz = floor_check.floor_at(physical_tris, float(x), float(y))
            zs = layer_z_at(tris, float(x), float(y), -200.0, 50.0)
            if fz is None or not zs:
                platform["uncovered"] += 1
                continue
            lo = min(zs) - fz
            hi = max(zs) - fz
            platform["minDelta"] = min(platform["minDelta"], lo)
            platform["maxDelta"] = max(platform["maxDelta"], hi)
            if lo < -4.0:
                platform["below"] += 1
            if hi > 8.0:
                platform["above"] += 1
    if platform["samples"] == platform["uncovered"]:
        platform["minDelta"] = platform["maxDelta"] = 0.0

    ramp = {"samples": 0, "uncovered": 0, "bad": 0, "maxError": 0.0}
    for x in np.arange(486.0, 714.01, 12.0):
        for y in np.arange(2466.0, 2750.01, 12.0):
            ramp["samples"] += 1
            fz = floor_check.floor_at(physical_tris, float(x), float(y))
            zs = layer_z_at(tris, float(x), float(y), -170.0, 20.0)
            if fz is None or not zs:
                ramp["uncovered"] += 1
                continue
            zbest = min(zs, key=lambda z: abs(z - fz))
            err = abs(zbest - fz)
            ramp["maxError"] = max(ramp["maxError"], err)
            if err > 8.0:
                ramp["bad"] += 1

    deep = []
    for tri in tris:
        if tri[:, 0].max() > 480.5 or tri[:, 1].min() < 2450.0 or tri[:, 1].max() > 2770.0:
            continue
        if tri[:, 2].max() > 50.0 or tri[:, 2].min() < -300.0:
            continue
        for p in tri:
            if p[2] < -4.0:
                deep.append([round(float(p[0]), 2), round(float(p[1]), 2), round(float(p[2]), 2)])
    platform["deepVertices"] = len(deep)
    platform["deepVertexSample"] = deep[:6]
    return {"path": str(nav_path), "header": header(nav_path), "platform": platform, "ramp": ramp}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--fresh", type=Path,
                    default=ROOT / "output/nav_partial_fixture/cache76_fresh.navc")
    ap.add_argument("--warm", type=Path,
                    default=ROOT / "output/nav_partial_fixture/cache76_warm.navc")
    ap.add_argument("--baseline", type=Path,
                    default=ROOT / "output/nav_partial_fixture/cache74_installed/unibox_nav_partial_edges.navc")
    ap.add_argument("--out", type=Path,
                    default=ROOT / "output/nav_partial_fixture/cache76_lane6_oracle.json")
    args = ap.parse_args()
    physical_tris = floor_check.world_tris(BSP)
    fresh = evaluate(args.fresh, physical_tris)
    warm = evaluate(args.warm, physical_tris)
    baseline = evaluate(args.baseline, physical_tris) if args.baseline.exists() else None
    checks = {
        "freshVersion76": fresh["header"]["version"] == 76,
        "warmVersion76": warm["header"]["version"] == 76,
        "freshWarmIdentical": fresh["header"]["sha256"] == warm["header"]["sha256"],
        "platformNoBelowFloor": fresh["platform"]["below"] == 0,
        "platformNoAboveFloor": fresh["platform"]["above"] == 0,
        "platformNoDeepVertex": fresh["platform"]["deepVertices"] == 0,
        "platformCoveragePreserved": baseline is not None and
            fresh["platform"]["uncovered"] <= baseline["platform"]["uncovered"],
        "rampCoveragePreserved": baseline is not None and
            fresh["ramp"]["uncovered"] <= baseline["ramp"]["uncovered"],
        "rampErrorPreserved": baseline is not None and
            fresh["ramp"]["maxError"] <= baseline["ramp"]["maxError"] + 0.01,
        "baselineReproducedRed": baseline is not None and
            baseline["platform"]["below"] > 0 and baseline["platform"]["deepVertices"] > 0,
    }
    report = {"fresh": fresh, "warm": warm, "baseline": baseline,
              "checks": checks, "ok": all(checks.values())}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({"fresh": fresh["platform"], "warmRamp": warm["ramp"],
                      "baseline": baseline["platform"] if baseline else None,
                      "checks": checks, "ok": report["ok"]}, indent=2))
    print(args.out)
    raise SystemExit(0 if report["ok"] else 1)


if __name__ == "__main__":
    main()
