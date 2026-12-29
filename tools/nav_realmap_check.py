"""Fresh/warm cache-76 measurements on installed representative TF2 maps.

Uses only the existing CLI and the existing build. The caller injects the DLL
and handles final unloading. This script creates an isolated profile, restores
the original profile, and saves results incrementally.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import statistics
import struct
import time

from nav_fixture_check import query

def safe_query(command, timeout=25):
    deadline = time.monotonic() + timeout
    last = ""
    while time.monotonic() < deadline:
        try:
            last = query(command)
            if not last.startswith("ERR timeout"):
                return last
        except OSError as error:
            last = repr(error)
        time.sleep(0.15)
    raise RuntimeError(f"CLI request timed out ({command.split(';')[0]}): {last}")

ROOT = Path(__file__).resolve().parent.parent
GAME = Path(r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2")
MAPS = GAME / "tf/maps"
CONFIGS = GAME / "unibox"
DLL = ROOT / "output/x64/Release/Uniboxx64Release.dll"
DEFAULT_MAPS = [
    "ctf_turbine", "cp_process_final", "ctf_foundry", "cp_reckoner",
    "cp_snakewater_final1", "pl_upward", "pl_badwater", "ctf_haarp",
]


def parse_bench(text):
    result = {}
    for key, value in re.findall(r"\b([A-Za-z][A-Za-z0-9]*)=([^\s]+)", text):
        if key in result:
            continue
        try:
            result[key] = float(value) if "." in value else int(value)
        except ValueError:
            result[key] = value
    return result


def cache_header(path):
    data = path.read_bytes()[:64]
    if len(data) < 56 or data[:8] != b"NAVV2CA1":
        raise ValueError("Invalid cache header: " + str(path))
    version, hsz, bsp_key, params = struct.unpack_from("<IIQQ", data, 8)
    min_tx, min_ty, count_x, count_y, tiles, links, nodes = struct.unpack_from("<iiiiIII", data, 32)
    return {"magic": data[:8].decode(), "version": version, "headerSize": hsz,
            "bspKey": bsp_key, "params": params, "minTx": min_tx, "minTy": min_ty,
            "countX": count_x, "countY": count_y, "tiles": tiles, "links": links, "nodes": nodes}


def active_name():
    try:
        return json.loads((CONFIGS / "active.cfg").read_text())["Config"]
    except (OSError, ValueError):
        return ""


def wait_for(predicate, timeout=15, interval=0.1):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(interval)
    raise RuntimeError("Timed out")


def wait_ready(map_name, timeout=45):
    deadline = time.monotonic() + timeout
    last = ""
    while time.monotonic() < deadline:
        try:
            last = safe_query("navbench 1", timeout=6)
        except RuntimeError as error:
            last = str(error)
            time.sleep(0.4)
            continue
        if last.startswith(f"V2 map={map_name} "):
            return last
        time.sleep(0.4)
    raise RuntimeError(f"Map {map_name} did not become ready: {last[:300]}")


def dynamic_signature(bench):
    return tuple(bench.get(k) for k in (
        "cutGraph", "cuts", "tops", "doorCuts", "mlDoorCuts", "scriptCuts", "scriptObs",
        "scriptTrig", "attachPads", "attachConnectedPads", "synthAreas"))


def settle(map_name, expected_hit):
    text = safe_query("navbench 1")
    if not text.startswith(f"V2 map={map_name} "):
        text = wait_ready(map_name)
    last = parse_bench(text)
    for _ in range(10):
        time.sleep(0.7)
        text2 = safe_query("navbench 1")
        if text2.startswith(f"V2 map={map_name} "):
            current = parse_bench(text2)
            if dynamic_signature(current) == dynamic_signature(last) and current.get("cacheHit") == expected_hit:
                return text2, current
            last = current
            text = text2
    return text, last


def ensure_team():
    deadline = time.monotonic() + 12
    state = ""
    while time.monotonic() < deadline:
        try:
            state = safe_query("navstate", timeout=5)
        except RuntimeError:
            time.sleep(0.3)
            continue
        if "team=2 " in state:
            return state
        safe_query("cmd sv_cheats 1; mp_waitingforplayers_cancel 1; jointeam 2; joinclass scout; cancelselect", timeout=8)
        time.sleep(0.7)
    raise RuntimeError("Could not establish consistent RED team: " + state[:250])


def take_phase(map_name, expected_hit, cache_before):
    settle_text, settle_data = settle(map_name, expected_hit)
    runs = []
    for _ in range(3):
        raw = safe_query("navbench 3")
        data = parse_bench(raw)
        runs.append({"raw": raw, "data": data})
        time.sleep(0.15)
    cache = cache_header(MAPS / (map_name + ".navc"))
    if cache_before is not None and cache != cache_before:
        raise RuntimeError("Cache header changed across warm reload: " + map_name)
    if cache["version"] != 76:
        raise RuntimeError(f"Expected cache version 76, got {cache['version']} for {map_name}")
    metrics = {}
    for key in ("meanUs", "p50Us", "p95Us", "totalMs", "loadMs", "bakeMs", "finalizeMs"):
        values = [run["data"][key] for run in runs if isinstance(run["data"].get(key), (int, float))]
        if values:
            metrics[key] = statistics.median(values)
    return {"settleRaw": settle_text, "settle": settle_data, "runs": runs,
            "medians": metrics, "cache": cache}


def validate_phase(name, phase, result, expected_hit):
    anomalies = []
    first = result["settle"]
    if first.get("cacheHit") != expected_hit:
        anomalies.append(f"{name} {phase}: cacheHit={first.get('cacheHit')} expected={expected_hit}")
    for i, run in enumerate(result["runs"]):
        data = run["data"]
        if data.get("map") != name or data.get("paths") != 384 or data.get("ok") != 384:
            anomalies.append(f"{name} {phase} run{i+1}: paths/ok={data.get('paths')}/{data.get('ok')} map={data.get('map')}")
        for key in ("failed", "unreachable", "endpoint", "component", "other"):
            if data.get(key) != 0:
                anomalies.append(f"{name} {phase} run{i+1}: {key}={data.get(key)}")
    return anomalies


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("maps", nargs="*", default=DEFAULT_MAPS)
    parser.add_argument("--out", type=Path, default=ROOT / "output/nav_realmap/cache76_results.json")
    args = parser.parse_args()

    active = json.loads((CONFIGS / "active.cfg").read_text())
    original_name = active["Config"]
    original_path = CONFIGS / (original_name + ".json")
    original_bytes = original_path.read_bytes()
    profile = json.loads(original_bytes)
    for name, value in {
        "NavBot::Enabled": "false", "FollowBot::Enabled": "false",
        "MovementLock": "false", "NavEngineV2::Enabled": "true",
        "NavBot::MovementVariation": "0",
    }.items():
        profile["Vars"]["Vars::Misc::Movement::" + name] = {"-1": value}
    profile["Vars"]["Vars::Visuals::Removals::AngleForcing"] = {"-1": "false"}
    control_name = "nav_realmap_control"
    control_path = CONFIGS / (control_name + ".json")
    if control_path.exists() and not control_path.read_text().startswith('{\n  "_fixture_generated": true,'):
        raise RuntimeError("Refusing to replace existing profile: " + str(control_path))
    control_path.write_text(json.dumps({"_fixture_generated": True, **profile}, indent=2) + "\n")

    dll_bytes = DLL.read_bytes()
    results = {
        "cacheVersion": 76,
        "build": {"path": str(DLL), "size": len(dll_bytes), "sha256": hashlib.sha256(dll_bytes).hexdigest(),
                  "mtime": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(DLL.stat().st_mtime))},
        "profile": control_name,
        "maps": [],
    }
    anomalies = []
    try:
        safe_query("cmd cat_cancel_path; cat_load " + control_name)
        wait_for(lambda: active_name() == control_name)
        for name in args.maps:
            bsp = MAPS / (name + ".bsp")
            cache = MAPS / (name + ".navc")
            if not bsp.exists():
                raise RuntimeError("Missing BSP: " + str(bsp))
            old_header = cache_header(cache) if cache.exists() else None
            record = {"map": name, "previousCache": old_header, "bspBytes": bsp.stat().st_size}
            results["maps"].append(record)
            try:
                # Genuine map transition from an active local server. Direct
                # repeated `map` restarts hit an unrelated TF2 CPMThink crash.
                safe_query("cmd cat_cancel_path; changelevel " + name)
                time.sleep(1.0)
                fresh_ready = wait_ready(name)
                record["freshReadyRaw"] = fresh_ready
                fresh_parse = parse_bench(fresh_ready)
                if fresh_parse.get("cacheHit") != 0:
                    raise RuntimeError(f"{name}: expected fresh bake, cacheHit={fresh_parse.get('cacheHit')}")
                record["stateFresh"] = ensure_team()
                record["fresh"] = take_phase(name, 0, None)
                anomalies += validate_phase(name, "fresh", record["fresh"], 0)

                safe_query("cmd cat_cancel_path; changelevel " + name)
                time.sleep(0.8)
                warm_ready = wait_ready(name)
                record["warmReadyRaw"] = warm_ready
                warm_parse = parse_bench(warm_ready)
                if warm_parse.get("cacheHit") != 1:
                    raise RuntimeError(f"{name}: expected warm hit, cacheHit={warm_parse.get('cacheHit')}")
                record["stateWarm"] = ensure_team()
                record["warm"] = take_phase(name, 1, record["fresh"]["cache"])
                anomalies += validate_phase(name, "warm", record["warm"], 1)
                record["cacheBytes"] = cache.stat().st_size if cache.exists() else None

                for key in ("nodes", "tris", "arcs", "links", "tiles"):
                    if record["fresh"]["settle"].get(key) != record["warm"]["settle"].get(key):
                        anomalies.append(f"{name}: active {key} fresh={record['fresh']['settle'].get(key)} warm={record['warm']['settle'].get(key)}")
                for key in ("cutGraph", "cuts", "tops", "doorCuts", "scriptCuts", "attachPads", "attachConnectedPads"):
                    if record["fresh"]["settle"].get(key) != record["warm"]["settle"].get(key):
                        anomalies.append(f"{name}: dynamic {key} fresh={record['fresh']['settle'].get(key)} warm={record['warm']['settle'].get(key)}")
                f = record["fresh"]["medians"]
                w = record["warm"]["medians"]
                print(f"{name}: fresh bake={f.get('bakeMs')}ms finalize={f.get('finalizeMs')}ms warm load={w.get('loadMs')}ms "
                      f"p95={w.get('p95Us')}us nodes={record['warm']['settle'].get('nodes')} arcs={record['warm']['settle'].get('arcs')} "
                      f"links={record['warm']['settle'].get('links')} ok={record['warm']['runs'][0]['data'].get('ok')}/",
                      flush=True)
            except Exception as error:
                record["error"] = str(error)
                anomalies.append(f"{name}: {error}")
                print(f"ERROR {name}: {error}", flush=True)
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps({**results, "anomalies": anomalies}, indent=2) + "\n")
    finally:
        try:
            safe_query("cmd cat_cancel_path; cat_load " + original_name)
            wait_for(lambda: active_name() == original_name)
        except Exception as error:
            results["restoreError"] = str(error)
        results["originalProfileUnchanged"] = original_path.read_bytes() == original_bytes
        results["restoredProfile"] = active_name()
        if control_path.exists() and control_path.read_text().startswith('{\n  "_fixture_generated": true,'):
            control_path.unlink()
        results["anomalies"] = anomalies
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(results, indent=2) + "\n")
        print(args.out, flush=True)
    print(f"anomalies={len(anomalies)}", flush=True)
    raise SystemExit(0 if not anomalies and results.get("originalProfileUnchanged") else 1)


if __name__ == "__main__":
    main()
