"""Follower, support, and anchored-destination trials on the moving ferry fixture."""
import json
import math
from pathlib import Path
import re
import time

from nav_fixture_check import query

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "output/nav_moving_fixture/follower.json"
A = (-720, 0)
L = (-383, 0)
B = (720, 0)


def sq(command, timeout=15):
    end = time.monotonic() + timeout
    last = ""
    while time.monotonic() < end:
        try:
            last = query(command)
            if not last.startswith("ERR timeout"):
                return last
        except OSError as error:
            last = repr(error)
        time.sleep(0.12)
    raise RuntimeError("CLI timeout: " + command.split(";")[0] + ": " + last)


def state():
    text = sq("navstate")
    def field(key, default="0"):
        match = re.search(rf"\b{key}=([^\s]+)", text)
        return match.group(1) if match else default
    p = list(map(float, field("pos").split(",")))
    d = list(map(float, field("dest").split(",")))
    return {"raw": text, "pos": p, "dest": d, "alive": int(field("alive")),
            "ground": int(field("ground")), "destHandle": int(field("destHandle")),
            "anchorWp": int(field("anchorWp")), "anchorFail": int(field("anchorFail")),
            "anchorReplans": int(field("anchorReplans")), "pathing": int(field("pathing")),
            "prio": int(field("prio")), "fail": field("fail", "")}


def click_pos(command, point, tolerance=40, timeout=5):
    sq("cmd " + command)
    deadline = time.monotonic() + timeout
    samples = []
    while time.monotonic() < deadline:
        s = state()
        samples.append(s)
        p = s["pos"]
        if s["alive"] == 1 and math.hypot(p[0] - point[0], p[1] - point[1]) <= tolerance:
            return s, samples
        time.sleep(0.04)
    raise RuntimeError("Did not arrive near " + repr(point) + ": " + samples[-1]["raw"])


def reset_fresh():
    sq("cmd cat_cancel_path; changelevel unibox_nav_moving")
    time.sleep(2.5)
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        try:
            s = state()
            if "map=unibox_nav_moving " in s["raw"] and "ready=1" in s["raw"]:
                if "team=2 " not in s["raw"] or s["alive"] != 1:
                    sq("cmd sv_cheats 1; mp_waitingforplayers_cancel 1; jointeam 2; joinclass scout; cancelselect")
                    time.sleep(0.8)
                    if state()["alive"] != 1:
                        continue
                time.sleep(5.0)  # Let the local-server round leave spawn input lock.
                return
        except RuntimeError:
            pass
        time.sleep(0.25)
    raise RuntimeError("Moving fixture did not become ready")


def teleport(x, y, z=1):
    sq(f"cmd -forward; -back; -moveleft; -moveright; cat_cancel_path; setpos {x} {y} {z}; setang 0 0 0")
    time.sleep(0.3)


def board():
    before = state()
    board_route = click_pos("cat_path_to -383 0 0", L, tolerance=38, timeout=4)
    # Capture anchored waypoint evidence during transport.
    anchors = [s for s in board_route[1] if s["destHandle"] or s["anchorWp"]]
    final = state()
    ok = bool(anchors) and final["alive"] == 1 and final["ground"] != 0 and final["ground"] != before["ground"]
    return {"ok": ok, "before": before, "during": anchors, "final": final, "samples": board_route[1]}


def ride(start_x):
    sq("cmd ent_fire nav_ferry StartForward")
    samples = []
    begin = time.monotonic()
    while time.monotonic() - begin < 9.5:
        s = state()
        samples.append({"seconds": round(time.monotonic() - begin, 3), "pos": s["pos"], "z": s["pos"][2],
                        "alive": s["alive"], "ground": s["ground"], "handle": s["destHandle"],
                        "pathing": s["pathing"]})
        time.sleep(0.07)
    grounds = {x["ground"] for x in samples if x["ground"] != 0}
    displacement = max(x["pos"][0] for x in samples) - start_x
    zrange = max(x["z"] for x in samples) - min(x["z"] for x in samples)
    ok = (all(x["alive"] == 1 for x in samples) and len(grounds) == 1
          and displacement >= 700 and zrange < 5 and min(x["pos"][2] for x in samples) > -8)
    return {"ok": ok, "startX": start_x, "endX": samples[-1]["pos"][0],
            "displacement": displacement, "zRange": zrange, "grounds": sorted(grounds), "samples": samples}


def main():
    results = {}
    try:
        # 1-3: board, ride, disembark.
        reset_fresh()
        teleport(-720, 0)
        boarding = board()
        results["board"] = boarding
        print("PASS" if boarding["ok"] else "FAIL", "board: ground=", boarding["final"]["ground"],
              "anchors=", len(boarding["during"]), flush=True)
        ride_result = ride(boarding["final"]["pos"][0])
        results["ride"] = ride_result
        print("PASS" if ride_result["ok"] else "FAIL", "ride: dx=", round(ride_result["displacement"], 1),
              "zRange=", round(ride_result["zRange"], 2), "grounds=", ride_result["grounds"], flush=True)
        disembark_start = ride_result["samples"][-1]["pos"]
        disembark_state = click_pos("cat_path_to 720 0 4", B, tolerance=40, timeout=5)
        final_disembark = state()
        disembark_ok = (final_disembark["alive"] == 1 and final_disembark["pathing"] == 0
                        and final_disembark["ground"] != 0
                        and final_disembark["ground"] != ride_result["grounds"][0]
                        and math.hypot(final_disembark["pos"][0] - 720, final_disembark["pos"][1]) <= 45)
        results["disembark"] = {"ok": disembark_ok, "start": disembark_start,
                                "during": disembark_state[1], "final": final_disembark}
        print("PASS" if disembark_ok else "FAIL", "disembark: pos=", final_disembark["pos"],
              "ground=", final_disembark["ground"], flush=True)

        # 4: lost boarding while the ferry departs.
        reset_fresh()
        teleport(-900, 0)
        before_lost = state()
        sq("cmd cat_path_to -383 0 0")
        # Require an actually owned anchored route before departure can invalidate it.
        started_lost = None
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            candidate = state()
            if candidate["pathing"] == 1 and candidate["destHandle"] != 0:
                started_lost = candidate
                break
            time.sleep(0.02)
        sq("cmd ent_fire nav_ferry StartForward")
        lost_samples = []
        begin = time.monotonic()
        while time.monotonic() - begin < 7.5:
            s = state()
            lost_samples.append({"seconds": round(time.monotonic() - begin, 3), "pos": s["pos"],
                                 "ground": s["ground"], "destHandle": s["destHandle"],
                                 "anchorReplans": s["anchorReplans"], "pathing": s["pathing"],
                                 "prio": s["prio"], "fail": s["fail"], "alive": s["alive"]})
            time.sleep(0.08)
        active_seen = started_lost is not None
        safe = all(x["alive"] == 1 and x["pos"][2] > -80 for x in lost_samples)
        replanned = active_seen and any(x["anchorReplans"] > started_lost["anchorReplans"]
                                       for x in lost_samples)
        dropped = active_seen and any(x["destHandle"] == 0 and x["pathing"] == 0
                                      for x in lost_samples)
        invalidated = replanned or dropped
        lost_ok = active_seen and safe and invalidated
        results["lostBoarding"] = {"ok": lost_ok, "activeSeen": active_seen, "safe": safe,
                                   "replanned": replanned, "dropped": dropped, "invalidated": invalidated,
                                   "before": before_lost, "started": started_lost,
                                   "samples": lost_samples}
        print("PASS" if lost_ok else "FAIL", "lost boarding: active=", active_seen,
              "replanned=", replanned, "dropped=", dropped,
              "minZ=", round(min(x["pos"][2] for x in lost_samples), 2), flush=True)

        # 5: anchored destination must translate while the ferry moves.
        reset_fresh()
        teleport(-720, 0)
        board()
        s = state()
        teleport(s["pos"][0], s["pos"][1])  # settle on deck, preserve same position
        aboard = state()
        # A far corner on the same deck gives enough travel time to observe translation.
        target = (aboard["pos"][0] + 150, aboard["pos"][1] - 40, 0)
        sq(f"cmd cat_path_to {int(target[0])} {int(target[1])} 0")
        sq("cmd ent_fire nav_ferry StartForward")
        dest_samples = []
        begin = time.monotonic()
        while time.monotonic() - begin < 2.5:
            s = state()
            dest_samples.append({"seconds": round(time.monotonic() - begin, 3), "dest": s["dest"],
                                 "pos": s["pos"], "handle": s["destHandle"], "pathing": s["pathing"],
                                 "anchorFail": s["anchorFail"], "ground": s["ground"]})
            if s["pathing"] == 0 and s["destHandle"] == 0:
                break
            time.sleep(0.04)
        anchored = [x for x in dest_samples if x["handle"] != 0]
        dx = (max(x["dest"][0] for x in anchored) - min(x["dest"][0] for x in anchored)) if len(anchored) >= 2 else 0
        anchor_ok = len(anchored) >= 2 and dx >= 8
        results["anchoredDestination"] = {"ok": anchor_ok, "aboard": aboard, "target": target,
                                          "anchored": anchored, "destShiftX": dx, "samples": dest_samples}
        print("PASS" if anchor_ok else "FAIL", "anchored destination: shiftX=", round(dx, 2),
              "samples=", len(anchored), flush=True)
    finally:
        try:
            sq("cmd cat_cancel_path; -forward; -back; -moveleft; -moveright")
        except Exception:
            pass
        OUT.parent.mkdir(parents=True, exist_ok=True)
        OUT.write_text(json.dumps(results, indent=2) + "\n")
        print(OUT, flush=True)
    ok = ("board" in results and results["board"]["ok"] and "ride" in results and results["ride"]["ok"]
          and "disembark" in results and results["disembark"]["ok"]
          and "lostBoarding" in results and results["lostBoarding"]["ok"]
          and "anchoredDestination" in results and results["anchoredDestination"]["ok"])
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
