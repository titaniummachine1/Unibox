"""Single-command offline regression runner for NavEngine V2.

Usage:
    python tools/run_nav_tests.py
    python tools/run_nav_tests.py --fast   # skip the 20-test door suite
    python tools/run_nav_tests.py --bench  # also run 20k-tri pathfinder benchmark
"""
import argparse
import subprocess
import sys
import time
from pathlib import Path

TOOLS = Path(__file__).resolve().parent

FAST_TESTS = [
    "nav_fundamentals_test.py",
    "nav_visual_test.py",
    "nav_partial_edge_test.py",
    "nav_routing_extras_test.py",
    "nav_degroot_scenario_test.py",
    "nav_reach_preempt_test.py",
]

FULL_ONLY = [
    "nav_door_test.py",
]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--fast", action="store_true", help="Skip nav_door_test.py")
    parser.add_argument("--bench", action="store_true", help="Run nav_path_bench.py at the end")
    args = parser.parse_args()

    scripts = list(FAST_TESTS)
    if not args.fast:
        scripts.extend(FULL_ONLY)
    if args.bench:
        scripts.append("nav_path_bench.py")

    results = []
    failed = False
    for name in scripts:
        path = TOOLS / name
        print(f"\n=== Running {name} ===", flush=True)
        t0 = time.perf_counter()
        rc = subprocess.run([sys.executable, str(path)]).returncode
        dt = time.perf_counter() - t0
        results.append((name, rc, dt))
        if rc != 0:
            failed = True

    print("\n=== Summary ===")
    for name, rc, dt in results:
        status = "PASS" if rc == 0 else f"FAIL({rc})"
        print(f"  {status:8s} {dt:6.1f}s  {name}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
