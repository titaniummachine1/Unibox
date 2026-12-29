"""Exact read-only checks against the live unibox_nav_fundamentals map."""
import json
import errno
import math
from pathlib import Path
import re
import time


def query(command):
    deadline = time.monotonic() + 1
    while True:
        try:
            pipe = open(r"\\.\pipe\amalgam_cli", "r+b", buffering=0)
            break
        except OSError as error:
            if error.errno not in (errno.ENOENT, errno.EACCES, errno.EINVAL) or time.monotonic() >= deadline:
                raise
            time.sleep(0.02)  # The server recreates its single pipe between requests.
    with pipe:
        pipe.write((command + "\n").encode())
        return pipe.readline().decode("utf-8", "replace").strip()


def parse_path(response):
    match = re.search(r"\bok=([01]) count=(\d+) points=\[(.*)\]$", response)
    if not match:
        raise ValueError("Malformed path response")
    points = [list(map(float, p.split(","))) for p in match[3].split(";")] if match[3] else []
    if len(points) != int(match[2]) or any(len(p) != 8 or not all(map(math.isfinite, p)) for p in points):
        raise ValueError("Malformed path waypoints")
    return bool(int(match[1])), points


def main():
    results = []

    def record(name, command, check):
        response = query(command)
        passed = check(response)
        results.append({"name": name, "command": command, "passed": passed, "response": response})
        print(f"{'PASS' if passed else 'FAIL'} {name}: {response}")

    def near(name, point, expected, z_tolerance=4):
        command = "navnear " + " ".join(map(str, [*point, 6, z_tolerance]))
        record(name, command, lambda s: f"keptNavNear={int(expected)}" in s and "map=unibox_nav_fundamentals " in s)

    def path(name, start, goal, expected=True, door=False, crouch=False):
        command = "navpath " + " ".join(map(str, [*start, *goal]))

        def check(response):
            if "map=unibox_nav_fundamentals " not in response or f"ok={int(expected)} " not in response:
                return False
            if not expected:
                return True
            try:
                ok, points = parse_path(response)
            except ValueError:
                return False
            if not ok or not points:
                return False
            if any(abs(points[-1][i] - goal[i]) > (6 if i == 2 else 1) for i in range(3)):
                return False
            if any(p[3] != 0 for p in points):
                return False
            if crouch and not any(p[4] == 1 for p in points):
                return False
            if door:
                crossed = False
                for a, b in zip([start] + points, points):
                    if max(a[0], b[0]) < -16 or min(a[0], b[0]) > 16:
                        continue
                    if a[0] == b[0]:
                        interval = (0, 1)
                    else:
                        enter, leave = sorted(((-16 - a[0]) / (b[0] - a[0]), (16 - a[0]) / (b[0] - a[0])))
                        interval = (max(0, enter), min(1, leave))
                    for t in interval:
                        y = a[1] + (b[1] - a[1]) * t
                        z = a[2] + (b[2] - a[2]) * t
                        if abs(y) > 8.1 or not -4 <= z <= 4:
                            return False
                    crossed |= a[0] != b[0] and a[0] * b[0] <= 0
                if not crossed:
                    return False
            return True

        record(name, command, check)

    near("flat floor", (-700, 0, 0), True)
    near("door center", (0, 0, 0), True)
    near("wall interior", (0, 200, 0), False)
    # Sloped detail interpolation allows 4hu error plus the 2hu voxel height.
    near("ramp midpoint", (-736, -480, 64), True, z_tolerance=6)
    near("stair landing", (-450, 480, 108), True)
    near("crouch floor", (624, 480, 0), True)
    near("unseeded platform pruned", (624, -432, 100), False)
    path("flat across tile seam", (-700, 200, 0), (-300, 200, 0))
    path("flat reverse across tile seam", (-300, 200, 0), (-700, 200, 0))
    path("door left to right", (-700, 0, 0), (700, 0, 0), door=True)
    path("door right to left", (700, 0, 0), (-700, 0, 0), door=True)
    path("stairs up", (-930, 480, 0), (-450, 480, 108))
    path("stairs down", (-450, 480, 108), (-930, 480, 0))
    path("ramp up", (-930, -480, 0), (-450, -480, 128))
    path("ramp down", (-450, -480, 128), (-930, -480, 0))
    path("crouch approach", (300, 480, 0), (624, 480, 0), crouch=True)
    path("platform inaccessible", (624, -200, 0), (624, -432, 100), expected=False)
    for malformed in ("navpath 1 2 3", "navpath 1 2 3 4 5 6 7", "navnear 0 0 0 -1 4", "navnear 0 0 nan 6 4"):
        record("reject malformed " + malformed, malformed, lambda s: s.startswith("ERR usage:"))
    out = Path(__file__).resolve().parent.parent / "output/nav_fixture/live_checks.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(results, indent=2) + "\n")
    passed = sum(r["passed"] for r in results)
    print(f"{passed}/{len(results)} passed; {out}")
    raise SystemExit(0 if passed == len(results) else 1)


if __name__ == "__main__":
    main()
