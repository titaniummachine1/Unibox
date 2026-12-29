"""Read-only directional route checks for every compiled real-door corridor."""
import argparse
import json
from pathlib import Path

from nav_fixture_check import parse_path, query

ROOT = Path(__file__).resolve().parent.parent


def check_route(case, direction, response, team):
    if "map=unibox_nav_doors " not in response:
        return False, "wrong map", []
    try:
        ok, points = parse_path(response)
    except ValueError as error:
        return False, str(error), []
    allowed = bool(case["direction_mask"] & direction) if team == 2 else False
    expected = allowed or case["has_detour"]
    if ok != expected or (not ok and points):
        return False, f"route={ok} expected={expected}", points
    if not ok:
        return True, "correctly disconnected", points
    start = case["start"] if direction == 1 else case["goal"]
    goal = case["goal"] if direction == 1 else case["start"]
    if not points or any(abs(points[-1][i] - goal[i]) > (6 if i == 2 else 1) for i in range(3)):
        return False, "did not reach requested endpoint", points
    # Known jump, drop and duck-jump action types are not ordinary doorway walking.
    if any(point[3] in (1, 2, 4) for point in points):
        return False, "unexpected jump/drop action", points
    segments = []
    previous = start
    for point in points:
        segments.append((previous, point[:3]))
        previous = point[:3]
        if point[3]:
            segments.append((previous, point[5:8]))
            previous = point[5:8]
    crossings = []
    cy = start[1]
    for a, b in segments:
        if a[0] == b[0] or a[0] * b[0] > 0:
            continue
        t = -a[0] / (b[0] - a[0])
        crossing = [a[i] + (b[i] - a[i]) * t for i in range(3)]
        # Duplicated waypoints on x=0 can report a crossing twice; both must be legal.
        direct = abs(crossing[1] - cy) <= 24.1 and -4 <= crossing[2] <= 6
        # Widened detour opening starts 48hu from center; the 48hu hull needs 24hu clearance.
        detour = case["has_detour"] and 71.9 <= crossing[1] - cy <= 168.1 and -4 <= crossing[2] <= 6
        travel = 1 if b[0] > a[0] else 2
        legal_direct = bool(case["direction_mask"] & travel) if team == 2 else False
        if not ((direct and legal_direct) or detour):
            return False, f"forbidden crossing {crossing} direction={travel}", points
        crossings.append({"position": crossing, "direct": direct, "direction": travel})
    if not crossings:
        return False, "no measured divider crossing", points
    if allowed and not any(crossing["direct"] for crossing in crossings):
        return False, "legal direct passage replaced by detour", points
    return True, crossings, points


def main(output):
    cases = json.loads((ROOT / "output/nav_door_fixture/unibox_nav_doors.json").read_text())
    state = query("navstate")
    if "map=unibox_nav_doors " not in state or "ready=1" not in state:
        raise RuntimeError("Door fixture not ready: " + state)
    team = 2 if "team=2 " in state else 3 if "team=3 " in state else 0
    if not team:
        raise RuntimeError("Requires RED or BLU: " + state)
    results = {"state_before": state, "team": team, "cases": []}
    try:
        for case in cases:
            # Opposing requests use the same published graph, with no teleport or cut refresh.
            for direction in (1, 2):
                start = case["start"] if direction == 1 else case["goal"]
                goal = case["goal"] if direction == 1 else case["start"]
                response = query("navpath " + " ".join(map(str, [*start, *goal])))
                passed, detail, points = check_route(case, direction, response, team)
                results["cases"].append({"name": case["name"], "direction": direction, "passed": passed,
                                         "response": response, "detail": detail, "points": points})
                print(f"{'PASS' if passed else 'FAIL'} {case['name']} dir={direction}: {detail}", flush=True)
        results["state_after"] = query("navstate")
        results["navbench"] = query("navbench 1")
    finally:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(results, indent=2) + "\n")
        print(output, flush=True)
    passed = sum(case["passed"] for case in results["cases"])
    print(f"{passed}/{len(cases)*2} passed")
    raise SystemExit(0 if passed == len(cases) * 2 else 1)


def self_test():
    case = {"direction_mask": 1, "has_detour": False, "start": [-320, 0, 0], "goal": [320, 0, 0]}

    def response(points, ok=True):
        rows = ";".join(",".join(map(str, [*point, 0, 0, 0, 0, 0])) for point in points)
        return f"map=unibox_nav_doors revision=1 ok={int(ok)} count={len(points)} points=[{rows}]"

    assert check_route(case, 1, response([[320, 0, 4]]), 2)[0]
    assert check_route(case, 2, response([], False), 2)[0]
    assert not check_route(case, 2, response([[-320, 0, 4]]), 2)[0]
    assert not check_route(case, 1, response([[-100, 0, 4]]), 2)[0]
    assert not check_route(case, 1, response([[320, 80, 4]]), 2)[0]
    assert not check_route(case, 1, response([[320, 0, 4]]).replace("320", "nan"), 2)[0]
    assert not check_route(case, 2, response([], False).replace("count=0", "count=1"), 2)[0]
    assert not check_route(case, 1, response([[320, 0, 4]]), 3)[0]
    detour = {**case, "has_detour": True}
    routed = response([[100, 120, 4], [-100, 120, 4], [-320, 0, 4]])
    assert check_route(detour, 2, routed, 2)[0]
    assert check_route(detour, 2, routed, 3)[0]
    assert not check_route(detour, 2, response([[-320, 0, 4]]), 2)[0]
    assert not check_route(detour, 1, response([[-100, 120, 4], [100, 120, 4], [320, 0, 4]]), 2)[0]
    print("PASS route checker: direct direction, disconnect, requested endpoint, finite/count parsing, team restriction, legal/illegal detours")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "output/nav_door_fixture/directional_checks.json")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    self_test() if args.self_test else main(args.out)
