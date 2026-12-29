"""Bounded follower trials in the local test map; records actual positions."""
import json
import math
from pathlib import Path
import re
import time

from nav_fixture_check import query


def position():
    response = query("pos")
    match = re.match(r"pos ([\d.+-]+) ([\d.+-]+) ([\d.+-]+)", response)
    if not match:
        raise RuntimeError(response)
    return tuple(map(float, match.groups()))


def main():
    state = query("navstate")
    if "map=unibox_nav_fundamentals " not in state or "alive=1" not in state:
        raise RuntimeError("Requires a living local player on the controlled fixture: " + state)
    cases = [
        ("door left to right", (-700, 0, 1), (700, 0, 0)),
        ("door right to left", (700, 0, 1), (-700, 0, 0)),
        ("stairs up", (-930, 480, 1), (-450, 480, 108)),
        ("stairs down", (-450, 480, 109), (-930, 480, 0)),
        ("ramp up", (-930, -480, 1), (-450, -480, 128)),
        ("ramp down", (-450, -480, 129), (-930, -480, 0)),
    ]
    results = []
    try:
        for name, start, goal in cases:
            query("cmd cat_cancel_path; sv_cheats 1; setpos " + " ".join(map(str, start)))
            # Let the server process teleport before submitting a client-side route.
            until = time.monotonic() + 0.5
            while time.monotonic() < until:
                actual = position()
                if math.dist(actual, start) < 16:
                    break
                time.sleep(0.02)
            else:
                raise RuntimeError(f"Teleport did not reach {start}; observed {actual}")
            query("cmd cat_path_to " + " ".join(map(str, goal)))
            samples = []
            begin = time.monotonic()
            best = float("inf")
            passed = False
            while time.monotonic() - begin < 8:
                actual = position()
                distance = math.dist(actual, goal)
                best = min(best, distance)
                samples.append({"seconds": round(time.monotonic() - begin, 3), "position": actual, "distance": round(distance, 3)})
                if distance <= 40:
                    passed = True
                    break
                time.sleep(0.05)  # Fixed-rate measurement of this bounded movement trial.
            state = query("navstate")
            results.append({"name": name, "passed": passed, "start": start, "goal": goal, "best_distance": best, "samples": samples, "state": state})
            print(f"{'PASS' if passed else 'FAIL'} {name}: nearest={best:.2f}hu samples={len(samples)}", flush=True)
    finally:
        query("cmd cat_cancel_path")
        out = Path(__file__).resolve().parent.parent / "output/nav_fixture/movement_checks.json"
        out.write_text(json.dumps(results, indent=2) + "\n")
        print(out)
    raise SystemExit(0 if len(results) == len(cases) and all(r["passed"] for r in results) else 1)


if __name__ == "__main__":
    main()
