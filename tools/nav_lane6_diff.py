"""Phase-2 differential offline Recast bake matrix + geometry-based oracle."""
import json
import os
from pathlib import Path
import subprocess
import tempfile

import nav_lane6_bake_repro as base

ROOT = Path(__file__).resolve().parent.parent
OUT_MATRIX = ROOT / "output/nav_partial_fixture/lane6_diff_matrix.json"
OUT_LOG = ROOT / "output/nav_partial_fixture/lane6_diff_log.txt"
OUT_BASELINE_LOG = ROOT / "output/nav_partial_fixture/lane6_diff_baseline_log.txt"

prefix = base.CPP_MAIN.split("static void BakeTile(")[0]
part1 = (ROOT / "tools/nav_lane6_diff_part1.cpp").read_text()
part2 = (ROOT / "tools/nav_lane6_diff_part2.cpp").read_text()
source = ("#include \"Recast.h\"\n" + base.doors.clipped_source() + base.CPP_PREAMBLE
          + base.ERODE + base.NUDGE_FILL + base.CEIL + prefix + part1 + part2)

recast_dir = ROOT / "Unibox/include/Recast"
recast_detail = recast_dir / "Source/RecastMeshDetail.cpp"
detail_prod_src = recast_detail.read_text()
PROD_SAMPLE = (
    "\t\t\t\tconst unsigned short stdH = getHeight(pos[0],pos[1],pos[2], cs, ics, chf.ch, heightSearchRadius, hp);\n"
    "\t\t\t\t// Edge endpoints are coarse polygon vertices already; only\n"
    "\t\t\t\t// interior outline samples can become new detail vertices.\n"
    "\t\t\t\tconst unsigned short h = (k > 0 && k < nn)\n"
    "\t\t\t\t\t? getOwnerAwareBoundaryHeight(pos[0], pos[2], pos[1],\n"
    "\t\t\t\t\t\tcenterX, centerZ, ics, chf.ch, chf, hp, polyRegion, stdH, sampleMaxError)\n"
    "\t\t\t\t\t: stdH;\n"
    "\t\t\t\tpos[1] = h*chf.ch;"
)
BASELINE_SAMPLE = "\t\t\t\tpos[1] = getHeight(pos[0],pos[1],pos[2], cs, ics, chf.ch, heightSearchRadius, hp)*chf.ch;"
if detail_prod_src.count(PROD_SAMPLE) != 1:
    raise RuntimeError("Integrated owner-aware boundary sampling block not found once in RecastMeshDetail.cpp")
detail_baseline_src = detail_prod_src.replace(PROD_SAMPLE, BASELINE_SAMPLE, 1)


def parse_rows(log):
    rows = []
    for line in log.splitlines():
        if not line.startswith("DIFF "):
            continue
        parts = line.split()
        row = {"scenario": parts[1]}
        for token in parts[2:]:
            k, v = token.split("=", 1)
            try:
                row[k] = int(v)
            except ValueError:
                try:
                    row[k] = float(v)
                except ValueError:
                    row[k] = v
        rows.append(row)
    return rows


def evaluate_mode(rows):
    by_name = {r["scenario"]: r for r in rows}
    checks = {}
    aliases = {
        "platform_alone_clean": "platform_alone", "equal_height_seam_clean": "equal_height_seam",
        "touching_ramp_reproduces": "touching_ramp_desc", "separation_6_clean": "separation_6",
        "separation_12_clean": "separation_12", "separation_24_clean": "separation_24",
        "mirrored_x_clean": "mirrored_x", "rotated_reproduces": "rotated_xy",
        "translated_reproduces": "translated_120", "continuous_ramp_clean": "continuous_ramp_seam",
        "legal_step_connected": "legal_18hu_step", "coarse_control_clean": "touching_ramp_coarse_only",
        "stacked_clean": "disconnected_stacked",
    }
    def ok(name, predicate):
        checks[name] = bool(predicate(by_name.get(aliases.get(name, name), {})))
    ok("platform_alone_clean", lambda r: r.get("samples", 0) > 0 and r.get("uncovered") == 0
       and r.get("below") == 0 and r.get("above") == 0)
    ok("equal_height_seam_clean", lambda r: r.get("samples", 0) > 0 and r.get("uncovered") == 0
       and r.get("below") == 0 and r.get("above") == 0 and r.get("crossSeamPortals", 0) > 0
       and r.get("reciprocalMismatches") == 0 and r.get("portalGeometryMismatches") == 0)
    ok("touching_ramp_reproduces", lambda r: r.get("samples", 0) > 0 and r.get("below", 0) > 0)
    for gap in (6, 12, 24):
        ok(f"separation_{gap}_clean", lambda r: r.get("samples", 0) > 0 and r.get("uncovered") == 0
           and r.get("below") == 0 and r.get("above") == 0)
    ok("mirrored_x_clean", lambda r: r.get("samples", 0) > 0 and r.get("uncovered") == 0
       and r.get("below") == 0 and r.get("above") == 0)
    ok("rotated_reproduces", lambda r: r.get("samples", 0) > 0 and r.get("below", 0) > 0)
    ok("translated_reproduces", lambda r: r.get("samples", 0) > 0 and r.get("below", 0) > 0)
    ok("continuous_ramp_clean", lambda r: r.get("rampSamples", 0) > 0 and r.get("rampUncovered") == 0
       and r.get("rampBad") == 0 and r.get("rampMaxErr", 99) <= 6.0 and r.get("crossSeamPortals", 0) > 0
       and r.get("reciprocalMismatches") == 0 and r.get("portalGeometryMismatches") == 0)
    ok("legal_step_connected", lambda r: r.get("samples", 0) > 0 and r.get("uncovered") == 0
       and r.get("crossSeamPortals", 0) > 0)
    ok("legal_step_surface_clean", lambda r: r.get("above") == 0)
    ok("ascending_ramp_clean", lambda r: r.get("samples", 0) > 0
       and r.get("below") == 0 and r.get("above") == 0)
    ok("coarse_control_clean", lambda r: r.get("coarse") == 1 and r.get("below") == 0)
    ok("stacked_clean", lambda r: r.get("covLower") == r.get("samples") and r.get("covUpper") == r.get("samples")
       and r.get("midTriangles") == 0)
    return by_name, checks


def corrected_checks(by_name, baseline_by_name):
    checks = {}
    def ok(name, predicate):
        checks[name] = bool(predicate())
    def clean(r):
        return (r.get("samples", 0) > 0 and r.get("uncovered") == 0
                and r.get("below") == 0 and r.get("above") == 0)
    def baseline_clean(name):
        return clean(baseline_by_name.get(name, {}))
    def same_row(name):
        return by_name.get(name, {})
    ok("platform_alone_preserved", lambda: baseline_clean("platform_alone")
       and clean(same_row("platform_alone")))
    ok("equal_height_seam_preserved", lambda: baseline_clean("equal_height_seam")
       and clean(same_row("equal_height_seam"))
       and same_row("equal_height_seam").get("crossSeamPortals") == baseline_by_name.get("equal_height_seam", {}).get("crossSeamPortals")
       and same_row("equal_height_seam").get("crossSeamPortals", 0) > 0
       and same_row("equal_height_seam").get("reciprocalMismatches") == 0
       and same_row("equal_height_seam").get("portalGeometryMismatches") == 0)
    ok("touching_ramp_fixed", lambda: same_row("touching_ramp_desc").get("samples", 0) > 0
       and same_row("touching_ramp_desc").get("below") == 0
       and same_row("touching_ramp_desc").get("above") == 0
       and same_row("touching_ramp_desc").get("uncovered", 999)
       <= baseline_by_name.get("touching_ramp_desc", {}).get("uncovered", 999))
    for gap in (6, 12, 24):
        name = f"separation_{gap}"
        ok(f"separation_{gap}_preserved", lambda name=name: baseline_clean(name)
           and clean(same_row(name)))
    ok("mirrored_x_preserved", lambda: baseline_clean("mirrored_x")
       and clean(same_row("mirrored_x")))
    ok("rotated_fixed", lambda: same_row("rotated_xy").get("samples", 0) > 0
       and same_row("rotated_xy").get("below") == 0
       and same_row("rotated_xy").get("above") == 0
       and same_row("rotated_xy").get("uncovered", 999)
       <= baseline_by_name.get("rotated_xy", {}).get("uncovered", 999))
    ok("translated_fixed", lambda: same_row("translated_120").get("samples", 0) > 0
       and same_row("translated_120").get("below") == 0
       and same_row("translated_120").get("above") == 0
       and same_row("translated_120").get("uncovered", 999)
       <= baseline_by_name.get("translated_120", {}).get("uncovered", 999))
    def ramp_preserved(name):
        b = baseline_by_name.get(name, {})
        r = same_row(name)
        return (b.get("rampSamples", 0) > 0 and r.get("rampSamples", 0) > 0
                and r.get("rampUncovered") == 0 and r.get("rampBad") == 0
                and r.get("rampMaxErr", 99) <= max(6.0, b.get("rampMaxErr", 0.0) + 1e-3)
                and r.get("crossSeamPortals") == b.get("crossSeamPortals")
                and r.get("crossSeamPortals", 0) > 0
                and r.get("reciprocalMismatches") == 0
                and r.get("portalGeometryMismatches") == 0)
    ok("continuous_ramp_preserved", lambda: ramp_preserved("continuous_ramp_seam"))
    ok("continuous_ramp_cross_seam_preserved", lambda: ramp_preserved("continuous_ramp_cross_seam"))
    ok("legal_step_connected", lambda: same_row("legal_18hu_step").get("samples", 0) > 0
       and same_row("legal_18hu_step").get("uncovered") == 0
       and same_row("legal_18hu_step").get("crossSeamPortals") == baseline_by_name.get("legal_18hu_step", {}).get("crossSeamPortals")
       and same_row("legal_18hu_step").get("crossSeamPortals", 0) > 0
       and same_row("legal_18hu_step").get("reciprocalMismatches") == 0
       and same_row("legal_18hu_step").get("portalGeometryMismatches") == 0)
    ok("legal_step_no_new_error", lambda: same_row("legal_18hu_step").get("above", 999)
       <= baseline_by_name.get("legal_18hu_step", {}).get("above", 999)
       and same_row("legal_18hu_step").get("maxRel", 999)
       <= baseline_by_name.get("legal_18hu_step", {}).get("maxRel", 999) + 1e-3)
    ok("ascending_ramp_no_new_contamination", lambda: same_row("ascending_ramp").get("samples", 0) > 0
       and same_row("ascending_ramp").get("below") == 0
       and same_row("ascending_ramp").get("above", 999)
       <= baseline_by_name.get("ascending_ramp", {}).get("above", 999)
       and same_row("ascending_ramp").get("uncovered", 999)
       <= baseline_by_name.get("ascending_ramp", {}).get("uncovered", 999))
    ok("oblique_platform_clean", lambda: clean(same_row("oblique_platform_alone")))
    ok("oblique_touching_ramp_clean", lambda: same_row("oblique_touching_ramp").get("samples", 0) > 0
       and same_row("oblique_touching_ramp").get("uncovered") == 0
       and same_row("oblique_touching_ramp").get("below") == 0
       and same_row("oblique_touching_ramp").get("above") == 0)
    ok("coarse_control_clean", lambda: same_row("touching_ramp_coarse_only").get("coarse") == 1
       and same_row("touching_ramp_coarse_only").get("below") == 0)
    ok("stacked_clean", lambda: same_row("disconnected_stacked").get("covLower") == same_row("disconnected_stacked").get("samples")
       and same_row("disconnected_stacked").get("covUpper") == same_row("disconnected_stacked").get("samples")
       and same_row("disconnected_stacked").get("midTriangles") == 0)
    return checks


def build_and_run(cpp_source, exe_name, detail_source, workspace):
    clip = ROOT / "Unibox/include/Clipper2"
    d = Path(workspace)
    cpp = d / (exe_name + ".cpp")
    exe = d / (exe_name + ".exe")
    cpp.write_text(cpp_source, encoding="utf-8")
    detail_copy = d / ("RecastMeshDetail_" + exe_name + ".cpp")
    detail_copy.write_text(detail_source, encoding="utf-8")
    recast_sources = sorted((recast_dir / "Source").glob("*.cpp"))
    recast_sources = [detail_copy if p.name == "RecastMeshDetail.cpp" else p for p in recast_sources]
    cmd = ["g++", "-std=c++20", "-O1", "-I", str(recast_dir),
           "-I", str(clip / "include"), "-I", str(ROOT / "Unibox/src/Features/NavBot"),
           str(cpp), *[str(p) for p in recast_sources],
           str(clip / "src/clipper.engine.cpp"), str(clip / "src/clipper.triangulation.cpp"),
           "-o", str(exe)]
    subprocess.run(cmd, check=True)
    res = subprocess.run([str(exe)], capture_output=True, text=True, check=True)
    bench_runs = []
    for _ in range(3):
        bench_res = subprocess.run([str(exe), exe_name, "bench"], capture_output=True, text=True, check=True)
        for line in bench_res.stdout.splitlines():
            if line.startswith("BENCH "):
                bench_row = {}
                for token in line.split()[1:]:
                    k, v = token.split("=", 1)
                    try:
                        bench_row[k] = int(v)
                    except ValueError:
                        bench_row[k] = float(v)
                bench_runs.append(bench_row)
    bench = {}
    if bench_runs:
        bench = min(bench_runs, key=lambda r: r.get("ms", 1e18))
        bench["runsMs"] = [r.get("ms") for r in bench_runs]
    return res.stdout, bench


if __name__ == "__main__":
    base_dir = Path(os.environ.get("LOCALAPPDATA", tempfile.gettempdir())) / "Temp/opencode"
    base_dir.mkdir(parents=True, exist_ok=True)
    logs = {}
    bench = {}
    with tempfile.TemporaryDirectory(prefix="nav-lane6-diff-", dir=base_dir) as directory:
        d = Path(directory)
        # Production executable compiles the actual integrated Recast source.
        logs["production"], bench["production"] = build_and_run(
            source, "production", detail_prod_src, d)
        # Baseline control is the same harness with only the integrated boundary
        # correction reverted in a temporary copy; it preserves the red checks.
        logs["baseline"], bench["baseline"] = build_and_run(
            source, "baseline", detail_baseline_src, d)
    OUT_LOG.write_text(logs["production"], encoding="utf-8")
    OUT_BASELINE_LOG.write_text(logs["baseline"], encoding="utf-8")
    baseline_rows = parse_rows(logs["baseline"])
    production_rows = parse_rows(logs["production"])
    baseline_by_name, baseline_checks = evaluate_mode(baseline_rows)
    production_by_name, _ = evaluate_mode(production_rows)
    production_checks = corrected_checks(production_by_name, baseline_by_name)
    if len(production_rows) == 0 or len(baseline_rows) == 0:
        raise SystemExit("Missing DIFF rows from production or baseline executable")
    baseline_clean_failures = [k for k in ("platform_alone_clean", "equal_height_seam_clean",
        "separation_6_clean", "separation_12_clean", "separation_24_clean", "mirrored_x_clean",
        "ascending_ramp_clean", "continuous_ramp_clean", "legal_step_connected",
        "legal_step_surface_clean", "coarse_control_clean", "stacked_clean") if not baseline_checks[k]]
    baseline_expected_failures = [k for k in baseline_clean_failures
                                  if k not in ("ascending_ramp_clean", "legal_step_surface_clean")]
    report = {
        "productionSource": str(recast_detail.relative_to(ROOT)),
        "rows": production_rows,
        "checks": production_checks,
        "modes": {
            "baseline": {"rows": baseline_rows, "checks": baseline_checks},
            "production": {"rows": production_rows, "checks": production_checks},
        },
        "baselineCleanFailures": baseline_clean_failures,
        "unexpectedBaselineFailures": baseline_expected_failures,
        "baselineReproductionPresent": (baseline_checks["touching_ramp_reproduces"]
            and baseline_checks["rotated_reproduces"] and baseline_checks["translated_reproduces"]),
        "aboveThresholdHu": 8,
        "bench": bench,
    }
    OUT_MATRIX.write_text(json.dumps(report, indent=2) + "\n")
    for label in ("baseline", "production"):
        print(f"--- {label} ---")
        for r in (baseline_rows if label == "baseline" else production_rows):
            print(f"{r['scenario']}: samples={r.get('samples')} uncovered={r.get('uncovered')} "
                  f"below={r.get('below')} above={r.get('above')} minRel={r.get('minRel')} maxRel={r.get('maxRel')} "
                  f"rampSamples={r.get('rampSamples')} rampUncovered={r.get('rampUncovered')} "
                  f"rampBad={r.get('rampBad')} rampMaxErr={r.get('rampMaxErr')} "
                  f"crossSeamPortals={r.get('crossSeamPortals')} recip={r.get('reciprocalMismatches')} "
                  f"portalGeom={r.get('portalGeometryMismatches')}")
        print(f"checks: {baseline_checks if label == 'baseline' else production_checks}")
        print(f"bench: {bench.get(label)}")
    print(f"baselineCleanFailures: {baseline_clean_failures}")
    print(f"unexpectedBaselineFailures: {baseline_expected_failures}")
    print(f"baselineReproductionPresent: {report['baselineReproductionPresent']}")
    print(f"productionChecksAllPass: {all(production_checks.values())}")
    print(f"matrix: {OUT_MATRIX}")
    if (not report["baselineReproductionPresent"] or baseline_expected_failures
            or not all(production_checks.values())):
        raise SystemExit(1)
