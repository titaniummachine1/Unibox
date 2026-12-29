"""Controlled live proof of directional door permissions across lifecycle events.

Requires a freshly loaded unibox_nav_doors map, a living RED player, and the
current Unibox DLL injected. Restores the saved profile and cancels routes.
This script is intentionally read-only for navigation; it opens/removes a
fixture door through the game console to exercise the client lifecycle hooks
while checking static directional route masks and lifecycle diagnostics.
"""
import json
import math
from pathlib import Path
import re
import sys
import time

from nav_fixture_check import parse_path, query

ROOT = Path(__file__).resolve().parent.parent
CONFIGS = Path(r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2\unibox")
OUT = ROOT / "output/nav_door_fixture/lifecycle_checks.json"
Y = -1344
A = (-320, Y, 0)
B = (320, Y, 0)
FAR = (-448, 1344, 1)


def state():
    text = query("navstate")
    if "map=unibox_nav_doors " not in text or "team=2 " not in text or "alive=1" not in text:
        raise RuntimeError("Requires living RED player on fresh unibox_nav_doors: " + text)
    if "prio=0 " not in text or "pathing=0 " not in text:
        raise RuntimeError("Ordinary job owns the player: " + text)
    return text


def stats():
    text = query("navbench 1")
    keys = ("doorWake", "doorRemoved", "doorReleased", "doorRebind", "cutWorkers", "doorLiveClear")
    values = {key: int(match.group(1)) for key in keys if (match := re.search(rf"\b{key}=(\d+)", text))}
    if set(values) != set(keys):
        raise RuntimeError("Missing lifecycle diagnostics: " + text)
    return text, values


def path(start, goal):
    response = query("navpath " + " ".join(map(str, [*start, *goal])))
    revision = int(re.search(r"\brevision=(\d+)", response).group(1))
    ok, points = parse_path(response)
    return {"ok": ok, "revision": revision, "points": points, "response": response}


def current_position():
    match = re.match(r"pos ([-\d.]+) ([-\d.]+) ([-\d.]+)", query("pos"))
    if not match:
        raise RuntimeError("Bad position response")
    return tuple(map(float, match.groups()))


def walk_into_open_door():
    query("cmd -forward; -back; -moveleft; -moveright; setpos -320 -1344 1; setang 0 0 0")
    time.sleep(0.15)
    query("cmd +forward")
    deadline = time.monotonic() + 4
    point = current_position()
    while time.monotonic() < deadline:
        point = current_position()
        if point[0] > 120:
            break
        time.sleep(0.02)
    query("cmd -forward")
    if point[0] <= 120:
        raise RuntimeError("Door did not physically open for walking trigger contact")
    _, observed = stats()
    return {"position": point, "stats": observed}


def active_name():
    try:
        return json.loads((CONFIGS / "active.cfg").read_text())["Config"]
    except (OSError, ValueError):
        return ""


def wait_for(predicate, timeout=4):
    begin = time.monotonic()
    while time.monotonic() - begin < timeout:
        value = predicate()
        if value:
            return value
        time.sleep(0.05)
    raise RuntimeError("Timed out waiting for lifecycle transition")


def wait_settled():
    # Let the entity's closed/open transform and delayed close outputs finish.
    time.sleep(1.3)


def main():
    active = json.loads((CONFIGS / "active.cfg").read_text())
    original_name = active["Config"]
    original_path = CONFIGS / (original_name + ".json")
    original = original_path.read_bytes()
    generated = json.loads(original)
    for name, value in {
        "NavBot::Enabled": "false", "FollowBot::Enabled": "false",
        "NavEngineV2::Enabled": "true", "MovementLock": "false",
        "NavBot::MovementVariation": "0",
    }.items():
        generated["Vars"]["Vars::Misc::Movement::" + name] = {"-1": value}
    generated["Vars"]["Vars::Visuals::Removals::AngleForcing"] = {"-1": "false"}
    profile_name = "nav_door_lifecycle_control"
    profile_path = CONFIGS / (profile_name + ".json")
    if profile_path.exists() and not profile_path.read_text().startswith('{\n  "_fixture_generated": true,'):
        raise RuntimeError("Refusing to replace existing profile: " + str(profile_path))
    profile_path.write_text(json.dumps({"_fixture_generated": True, **generated}, indent=2) + "\n")
    results = {"scope": "static directional door permissions observed across client lifecycle callbacks",
               "restore_profile": original_name, "steps": []}
    try:
        query("cmd cat_cancel_path; -forward; -back; -moveleft; -moveright; cat_load " + profile_name)
        wait_for(lambda: active_name() == profile_name)
        state()
        query("cmd sv_cheats 1; host_timescale 1; mp_waitingforplayers_cancel 1")
        query(f"cmd setpos {A[0]} {A[1]} 1; setang 0 0 0")
        wait_settled()

        def record(name, expected_reverse):
            route = path(B, A)
            forward = path(A, B)
            results["steps"].append({"name": name, "reverse_route": route, "forward_route": forward})
            ok = route["ok"] == expected_reverse and forward["ok"]
            print(f"{'PASS' if ok else 'FAIL'} {name}: reverse={route['ok']} forward={forward['ok']} revision={route['revision']}", flush=True)
            if not ok:
                raise RuntimeError(name + " directional access mismatch")

        record("initially closed negative-only allows forward and blocks reverse", False)
        baseline_text, baseline = stats()
        results["baseline_navbench"] = baseline_text

        # Walking through the linked trigger opens the physical door. Directional
        # permission is static: forward remains allowed, reverse stays blocked,
        # and normal door-trigger timing owns physical clearance.
        opened = walk_into_open_door()
        results["visible_opening"] = opened
        visible_text, visible_stats = stats()
        results["visible_open_navbench"] = visible_text
        record("physically open door keeps reverse blocked", False)
        if visible_stats["cutWorkers"] != baseline["cutWorkers"]:
            raise RuntimeError("Opening physical clearance launched a cut worker: " + repr((baseline, visible_stats)))
        # Return to the visible approach so the door is transmitted before leaving PVS.
        query(f"cmd setpos {A[0]} {A[1]} 1; setang 0 0 0")
        wait_settled()
        _, before_leave_stats = stats()
        before_pvs_wake = before_leave_stats["doorWake"]

        # A sealed, distant corridor puts the open door outside this client's PVS.
        started_leave = time.monotonic()
        query(f"cmd setpos {FAR[0]} {FAR[1]} {FAR[2]}; setang 0 0 0")
        dormant_text, dormant_stats = wait_for(
            lambda: (lambda pair: pair if pair[1]["doorWake"] > before_pvs_wake else None)(stats()),
            timeout=5)
        results["pvs_revocation_latency_ms"] = round((time.monotonic() - started_leave) * 1000, 1)
        results["dormant_navbench"] = dormant_text
        # Let the delayed close output finish before returning to the trigger.
        wait_settled()
        record("PVS leave keeps static directional permission", False)
        if dormant_stats["cutWorkers"] != baseline["cutWorkers"]:
            raise RuntimeError("Permission-only PVS update launched a cut worker")

        # Returning into the owner trigger rechecks the live physical door on START.
        returned = walk_into_open_door()
        results["return_opening"] = returned
        returned_text, returned_stats = stats()
        results["returned_navbench"] = returned_text
        record("PVS return keeps static directional permission", False)
        if returned_stats["cutWorkers"] != baseline["cutWorkers"]:
            raise RuntimeError("Return permission update launched a cut worker")

        # Destructive server action produces a real client Release callback.
        before_removed = returned_stats
        query("cmd ent_remove gate_negative_only")
        removed_text, removed_stats = wait_for(
            lambda: (lambda pair: pair if pair[1]["doorRemoved"] > before_removed["doorRemoved"] else None)(stats()),
            timeout=5)
        results["removed_navbench"] = removed_text
        record("entity removal preserves static opener direction and blocks reverse", False)
        if removed_stats["doorReleased"] <= before_removed["doorReleased"]:
            raise RuntimeError("Release completion was not consumed")
        if removed_stats["cutWorkers"] != baseline["cutWorkers"]:
            raise RuntimeError("Entity removal launched a cut worker")
        results["summary"] = {"baseline": baseline, "visible": visible_stats,
                              "dormant": dormant_stats, "returned": returned_stats,
                              "removed": removed_stats}
    finally:
        try:
            query("cmd cat_cancel_path; -forward; -back; -moveleft; -moveright; cat_load " + original_name)
            deadline = time.monotonic() + 2
            profile = ""
            while time.monotonic() < deadline:
                profile = active_name()
                if profile == original_name:
                    break
                time.sleep(0.05)
            results["restored_profile"] = profile
        except Exception as error:
            results["restore_error"] = str(error)
        results["saved_profile_unchanged"] = original_path.read_bytes() == original
        if profile_path.exists() and profile_path.read_text().startswith('{\n  "_fixture_generated": true,'):
            profile_path.unlink()
        OUT.parent.mkdir(parents=True, exist_ok=True)
        OUT.write_text(json.dumps(results, indent=2) + "\n")
        print(OUT, flush=True)
    restored = results.get("restored_profile") == original_name and results["saved_profile_unchanged"]
    raise SystemExit(0 if restored and len(results["steps"]) == 5 else 1)


if __name__ == "__main__":
    main()
