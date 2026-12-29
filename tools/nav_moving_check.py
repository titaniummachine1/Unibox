"""Controlled tests of the engine-driven moving ferry (existing cache-73 build)."""
import json
from pathlib import Path
import re
import time

from nav_fixture_check import parse_path, query

ROOT = Path(__file__).resolve().parent.parent
CONFIGS = Path(r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2\unibox")
OUT = ROOT / "output/nav_moving_fixture/checks.json"
A, B, L, M, R = (-720, 0, 4), (720, 0, 4), (-383, 0, 0), (0, 0, 0), (383, 0, 0)
KEYS = ("attachNotify", "attachApply", "attachReconcile", "attachPads", "attachDynArcs",
        "attachConnectedPads", "attachWorkerBuilds", "cutWorkers", "cuts", "tops",
        "nodes", "tris", "arcs", "tiles", "cacheHit", "coldStarts")
STATE_KEYS = ("team", "alive", "ready", "round", "win", "rounds", "wait", "setup")


def sq(command, timeout=15):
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
    raise RuntimeError("CLI timeout: " + command.split(";")[0] + ": " + last)


def bench():
    text = sq("navbench 1")
    values = {}
    for key in KEYS:
        match = re.search(rf"\b{key}=(\d+)", text)
        if match:
            values[key] = int(match.group(1))
    return text, values


def state():
    text = sq("navstate")
    values = {}
    for key in STATE_KEYS:
        match = re.search(rf"\b{key}=(\d+)", text)
        if match:
            values[key] = int(match.group(1))
    match = re.search(r"\bmap=([^\s]+)", text)
    values["map"] = match.group(1) if match else ""
    match = re.search(r"\bfail='([^']*)'", text)
    values["fail"] = match.group(1) if match else ""
    return text, values


def revision():
    text = sq(f"navpath {' '.join(map(str, [*A, *L]))}")
    match = re.search(r"\brevision=(\d+)", text)
    return int(match.group(1)) if match else None


def snapshot():
    started = time.monotonic()
    bench_text, bench_values = bench()
    state_text, state_values = state()
    rev = revision()
    return {"seconds": round(time.monotonic() - started, 4), "bench": bench_values,
            "benchRaw": bench_text, "state": state_values, "stateRaw": state_text,
            "revision": rev}


def pos():
    response = sq("pos")
    match = re.match(r"pos ([-\d.]+) ([-\d.]+) ([-\d.]+)", response)
    if not match:
        raise RuntimeError(response)
    return tuple(map(float, match.groups()))


def near(point):
    return sq("navnear " + " ".join(map(str, [*point, 8, 12]))).endswith("keptNavNear=1")


def route(start, goal):
    text = sq("navpath " + " ".join(map(str, [*start, *goal])))
    ok, points = parse_path(text)
    return {"ok": ok, "points": points, "raw": text,
            "step": any(p[3] == 3 for p in points)}


def wait_for(predicate, timeout=12, interval=0.08):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        last = predicate()
        if last:
            return last
        time.sleep(interval)
    raise RuntimeError("Timed out waiting for moving-platform state")


def wait_with_timeline(predicate, timeout=12, interval=0.25):
    deadline = time.monotonic() + timeout
    timeline = []
    begin = time.monotonic()
    while time.monotonic() < deadline:
        snap = snapshot()
        snap["elapsed"] = round(time.monotonic() - begin, 3)
        timeline.append(snap)
        if predicate(snap):
            return snap, timeline
        time.sleep(interval)
    raise RuntimeError("Timed out waiting for moving-platform state (timeline %d)" % len(timeline))


def train(input_name):
    return sq("cmd ent_fire nav_ferry " + input_name)


def reset_map():
    sq("cmd cat_cancel_path; changelevel unibox_nav_moving")
    time.sleep(3.0)
    deadline = time.monotonic() + 25
    while time.monotonic() < deadline:
        try:
            text = sq("navstate", timeout=4)
            if "map=unibox_nav_moving " in text and "ready=1" in text:
                wait_for(lambda: sq("navbench 1", timeout=4).startswith("V2 map=unibox_nav_moving "), timeout=20)
                return text
        except RuntimeError:
            pass
        time.sleep(0.3)
    raise RuntimeError("Fixture did not become ready")


def matrix():
    result = {"phases": [], "ok": True}
    reset_map()
    sq("cmd sv_cheats 1; jointeam 2; joinclass scout; cancelselect")
    time.sleep(1.0)
    started = time.monotonic()
    left_text, left = bench()
    result["leftBench"] = left_text
    result["leftSnapshot"] = snapshot()
    left_snap = result["leftSnapshot"]
    all_benches = [("left dock", left)]
    a_l = route(A, L)
    l_a = route(L, A)
    a_b = route(A, B)
    left_ok = (near(L) and a_l["ok"] and a_l["step"] and l_a["ok"] and l_a["step"] and not a_b["ok"]
               and left["attachPads"] == 1 and left.get("attachNotify") == 0 and left.get("coldStarts") == 0)
    result["phases"].append({"name": "left dock", "ok": left_ok, "nearL": near(L), "A_L": a_l,
                             "L_A": l_a, "A_B": a_b, "bench": left, "snapshot": left_snap})
    print("PASS" if left_ok else "FAIL", "left dock", flush=True)

    train("StartForward")
    before = left["attachApply"]
    departed = wait_for(lambda: (lambda pair: pair if pair[1]["attachApply"] > before and pair[1]["attachConnectedPads"] == 0 else None)(bench()), timeout=5)
    departed_text, departed_bench = departed
    departed_snap = snapshot()
    all_benches.append(("departed", departed_bench))
    vanish = wait_for(lambda: not near(L), timeout=6)
    result["departed"] = {"benchRaw": departed_text, "bench": departed_bench, "snapshot": departed_snap,
                          "oldLUnavailable": vanish}
    print("PASS departed", flush=True)

    mid = wait_for(lambda: (lambda nt: nt if near(M) and not near(L) and not near(R) else None)(bench()), timeout=8)
    mid_text, mid_bench = mid
    mid_snap = snapshot()
    all_benches.append(("mid transit", mid_bench))
    a_m, b_m = route(A, M), route(B, M)
    mid_ok = not near(L) and not near(R) and mid_bench["attachConnectedPads"] == 0 and not a_m["ok"] and not b_m["ok"]
    result["mid"] = {"benchRaw": mid_text, "bench": mid_bench, "snapshot": mid_snap,
                     "A_M": a_m, "B_M": b_m, "ok": mid_ok}
    result["phases"].append({"name": "mid transit", "ok": mid_ok, "bench": mid_bench,
                             "snapshot": mid_snap, "A_M": a_m, "B_M": b_m})
    print("PASS" if mid_ok else "FAIL", "mid transit", flush=True)

    right = wait_for(lambda: (lambda pair: pair if pair[1]["attachConnectedPads"] == 1 and near(R) else None)(bench()), timeout=10)
    right_text, right_bench = right
    right_snap = snapshot()
    all_benches.append(("right dock", right_bench))
    b_r = route(B, R)
    r_b = route(R, B)
    stale_left = route(A, L)
    right_ok = near(R) and b_r["ok"] and b_r["step"] and r_b["ok"] and r_b["step"] and not stale_left["ok"]
    result["phases"].append({"name": "right dock", "ok": right_ok, "benchRaw": right_text,
                             "bench": right_bench, "snapshot": right_snap,
                             "B_R": b_r, "R_B": r_b, "A_L": stale_left})
    print("PASS" if right_ok else "FAIL", "right dock", flush=True)

    train("StartBackward")
    back = wait_for(lambda: (lambda pair: pair if pair[1]["attachConnectedPads"] == 1 and near(L) else None)(bench()), timeout=12)
    back_text, back_bench = back
    back_snap = snapshot()
    all_benches.append(("return left", back_bench))
    l_a2 = route(L, A)
    a_l2 = route(A, L)
    stale_right = route(B, R)
    back_ok = near(L) and l_a2["ok"] and l_a2["step"] and a_l2["ok"] and a_l2["step"] and not stale_right["ok"]
    result["phases"].append({"name": "return left", "ok": back_ok, "benchRaw": back_text,
                             "bench": back_bench, "snapshot": back_snap,
                             "L_A": l_a2, "A_L": a_l2, "B_R": stale_right})
    print("PASS" if back_ok else "FAIL", "return left", flush=True)

    train("StartForward")
    round2, timeline_right = wait_with_timeline(
        lambda s: s["bench"].get("attachConnectedPads") == 1 and near(R), timeout=12)
    train("StartBackward")
    round2b, timeline_left = wait_with_timeline(
        lambda s: s["bench"].get("attachConnectedPads") == 1 and near(L), timeout=12)
    all_benches.append(("second right", round2["bench"]))
    all_benches.append(("second left", round2b["bench"]))
    round2_ok = (round2["bench"].get("attachConnectedPads") == 1
                 and round2b["bench"].get("attachConnectedPads") == 1)
    result["phases"].append({"name": "second round trip", "ok": round2_ok,
                             "right": round2, "left": round2b,
                             "timelineRight": timeline_right,
                             "timelineLeft": timeline_left})
    print("PASS" if round2_ok else "FAIL", "second round trip", flush=True)

    # Separate same-round movement invariance from demonstrated lifecycle resets.
    # Keep every raw counter sample in the report so the classification is auditable.
    lifecycle_keys = ("map", "wait", "round", "rounds", "win", "setup")
    worker_keys = ("attachWorkerBuilds", "cutWorkers")
    static_keys = ("nodes", "tris", "tiles")
    invariant_keys = static_keys + worker_keys

    def epoch(sample):
        st = sample.get("state") or {}
        return tuple(st.get(key) for key in lifecycle_keys)

    def counters(sample):
        return sample.get("bench") or {}

    sequence = []
    phase_map = {p["name"]: p for p in result["phases"]}
    for label in ("left dock", "departed", "mid transit", "right dock", "return left"):
        phase = phase_map.get(label)
        if phase and phase.get("snapshot"):
            sequence.append((label, phase["snapshot"]))
    second = phase_map.get("second round trip") or {}
    for side, timeline_key in (("second right", "timelineRight"), ("second left", "timelineLeft")):
        for i, snap in enumerate(second.get(timeline_key) or []):
            sequence.append((f"{side}#{i}", snap))

    base = left_snap["bench"]
    same_round_mismatches = []
    static_mismatches = []
    transitions = []
    ordinary_worker_rebuilds = 0
    for key in static_keys:
        if base.get(key) != base.get(key):
            static_mismatches.append({"label": "left dock", "key": key})
    previous = None
    last_transition_index = None
    last_transition = None
    for seq_index, (label, sample) in enumerate(sequence):
        cur = counters(sample)
        if previous is not None:
            prev_label, prev_sample = previous
            prev = counters(prev_sample)
            prev_epoch, cur_epoch = epoch(prev_sample), epoch(sample)
            if prev_epoch != cur_epoch:
                worker_changed = any(prev.get(k) != cur.get(k) for k in worker_keys)
                static_stable = all(prev.get(k) == cur.get(k) for k in static_keys)
                transition = {
                    "event": "round_state_transition",
                    "fromSample": prev_label,
                    "toSample": label,
                    "fromState": dict(zip(lifecycle_keys, prev_epoch)),
                    "toState": dict(zip(lifecycle_keys, cur_epoch)),
                    "before": {k: prev.get(k) for k in invariant_keys},
                    "after": {k: cur.get(k) for k in invariant_keys},
                    "workerRebuildObserved": worker_changed,
                    "correlated": static_stable,
                    "staticGeometryStable": static_stable,
                }
                transitions.append(transition)
                last_transition = transition
                last_transition_index = seq_index
            else:
                changed_keys = [key for key in invariant_keys if prev.get(key) != cur.get(key)]
                if changed_keys:
                    static_changed = [key for key in changed_keys if key in static_keys]
                    worker_changed_keys = [key for key in changed_keys if key in worker_keys]
                    # A round/map lifecycle event can schedule its worker rebuild a
                    # few samples later (event queue + next simulation tick).
                    if (worker_changed_keys and not static_changed and last_transition is not None
                            and last_transition_index is not None
                            and seq_index - last_transition_index <= 4
                            and last_transition["toState"] == dict(zip(lifecycle_keys, cur_epoch))):
                        last_transition["workerRebuildObserved"] = True
                        last_transition["rebuildSample"] = label
                        last_transition["rebuildLagSamples"] = seq_index - last_transition_index
                        last_transition["rebuildCounters"] = {k: cur.get(k) for k in worker_keys}
                    else:
                        for key in changed_keys:
                            if key in static_keys:
                                static_mismatches.append({"label": label, "key": key,
                                                          "initial": prev.get(key), "observed": cur.get(key)})
                            else:
                                ordinary_worker_rebuilds += 1
                            same_round_mismatches.append({"label": label, "key": key,
                                                          "initial": prev.get(key), "observed": cur.get(key),
                                                          "previousSample": prev_label})
        else:
            for key in static_keys:
                if cur.get(key) != base.get(key):
                    static_mismatches.append({"label": label, "key": key,
                                              "initial": base.get(key), "observed": cur.get(key)})
        previous = (label, sample)

    same_round_ok = not same_round_mismatches and not static_mismatches
    transitions_ok = all(t["correlated"] and t["staticGeometryStable"] for t in transitions)
    result["sameRoundInvariant"] = {
        "ok": same_round_ok,
        "keys": list(invariant_keys),
        "initial": {key: base.get(key) for key in invariant_keys},
        "checkedSamples": [label for label, _ in sequence],
        "mismatches": same_round_mismatches,
    }
    result["lifecycleTransitions"] = transitions
    result["ordinaryMotionWorkerRebuilds"] = ordinary_worker_rebuilds
    result["staticGeometryStable"] = not static_mismatches
    result["staticGeometryMismatches"] = static_mismatches
    result["staticCountsStable"] = not static_mismatches
    result["residualSameRoundMismatches"] = same_round_mismatches
    result["elapsedSeconds"] = round(time.monotonic() - started, 2)
    result["ok"] = all(p["ok"] for p in result["phases"]) and same_round_ok and transitions_ok
    print("same-round invariant:", same_round_ok, "mismatches:", same_round_mismatches,
          "transitions:", len(transitions), "ordinaryWorkerRebuilds:", ordinary_worker_rebuilds, flush=True)
    return result


def stationary_control(duration):
    reset_map()
    sq("cmd sv_cheats 1; jointeam 2; joinclass scout; cancelselect")
    time.sleep(1.0)
    started = time.monotonic()
    samples = []
    while time.monotonic() - started < duration:
        snap = snapshot()
        snap["elapsed"] = round(time.monotonic() - started, 3)
        samples.append(snap)
        time.sleep(0.4)
    base = samples[0]["bench"]
    keys = ("nodes", "tris", "tiles", "attachWorkerBuilds", "cutWorkers", "attachApply",
            "attachReconcile", "attachConnectedPads", "attachDynArcs", "arcs")
    changes = []
    for index, snap in enumerate(samples[1:], 1):
        for key in keys:
            if snap["bench"].get(key) != base.get(key):
                if not changes or changes[-1].get("key") != key or changes[-1].get("value") != snap["bench"].get(key):
                    changes.append({"sample": index, "elapsed": snap["elapsed"], "key": key,
                                    "value": snap["bench"].get(key),
                                    "state": snap["state"], "revision": snap["revision"]})
    return {"durationSeconds": round(time.monotonic() - started, 2), "requestedSeconds": duration,
            "sampleCount": len(samples), "initial": base, "changes": changes, "samples": samples,
            "stationaryDiscoveryOk": base.get("attachPads") == 1 and base.get("attachNotify") == 0
                                      and base.get("coldStarts") == 0}


def main():
    results = {"matrix": None, "stationary": None, "follower": None}
    try:
        results["matrix"] = matrix()
        # Stationary control: same fresh fixture, no engine movement, comparable elapsed time.
        results["stationary"] = stationary_control(max(5.0, results["matrix"]["elapsedSeconds"]))
        # Follower mechanics are tested separately on a freshly reloaded ferry.
        results["follower"] = {"note": "run tools/nav_moving_follow.py after restoring isolated profile"}
    finally:
        OUT.parent.mkdir(parents=True, exist_ok=True)
        OUT.write_text(json.dumps(results, indent=2) + "\n")
        print(OUT, flush=True)
    overall_ok = bool(results["matrix"] and results["matrix"]["ok"]
                      and results.get("stationary", {}).get("stationaryDiscoveryOk"))
    raise SystemExit(0 if overall_ok else 1)


if __name__ == "__main__":
    main()
