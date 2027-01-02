# See LICENSE for the license information
## @file run_demo.py
# @brief Runs the shipped constraint manifold examples (smoke test).
# @author OpenSourceRoboticsRepos
"""Run the examples of examples/example_constraint_manifold as they are shipped.

Each example runs with all its methods, and its own benchmark rows are printed
beside Table I of the ICRA 2023 paper and Table 3.1 of the dissertation. The last
line is a SMOKE TEST: it says only whether every example ran and gave finite
numbers, not whether the numbers agree with the tables. For the comparison with
the published results see historical_2023/.

Output: a new folder examples_NNN in OSRR_OUT (default /out). Nothing is deleted.
Exit codes: 0 smoke test OK, 1 smoke test BROKEN, 2 wrong use or no output folder.
"""
import argparse
import csv
import math
import os
import subprocess
import sys
from pathlib import Path

from common import METHODS, new_folder, print_scenario

ROOT = Path("/opt/GTDynamics")
EXAMPLES = ROOT / "build/examples/example_constraint_manifold"
TARGETS = {
    "connected": "connected_poses",
    "range": "range_constraint",
    "cartpole": "cart_pole",
    "cable": "cable_kinodynamics",
    "quadruped": "quadruped_mp",
}
LABELS = {
    "Soft Constraint": "soft",
    "Penalty Method": "penalty",
    "Augmented Lagrangian": "alm",
    "Constraint Manifold (F)": "cmf",
    "Constraint Manifold (I)": "cmi",
}


def read_benchmark(path):
    """Benchmark rows of an example, as method: (size, cost, violation, time)."""
    results = {}
    if path.exists():
        with open(path, newline="", encoding="utf-8") as handle:
            for row in csv.DictReader(handle):
                label = row["method"].replace("\\textbf{", "").rstrip("}")
                results[LABELS[label]] = (
                    (int(row["f_dim"]), int(row["v_dim"])),
                    float(row["cost"]),
                    float(row["constraint_l2"]),
                    float(row["time_s"]),
                )
    return results


def run_example(folder, scenario):
    """Run one example; returns its results and what is wrong with them, if any."""
    target = f"example_constraint_manifold_{TARGETS[scenario]}"
    table = folder / f"{scenario}_benchmark.csv"
    with open(folder / f"{scenario}_console.txt", "w", encoding="utf-8") as log:
        try:
            code = subprocess.run(
                [EXAMPLES / target, "--methods", "all", "--benchmark-csv", table],
                stdout=log,
                stderr=subprocess.STDOUT,
                check=False,
                timeout=1500,
            ).returncode
        except (OSError, subprocess.TimeoutExpired) as error:
            return {}, str(error)
    results = read_benchmark(table)
    missing = [m for m in METHODS if m not in results]
    if code or missing:
        return results, f"exit code {code}, no result for {missing}"
    if not all(math.isfinite(x) for r in results.values() for x in r[1:]):
        return results, "a result is not finite"
    return results, ""


def main():
    """Run the examples and print the smoke test result."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "scenarios",
        nargs="*",
        metavar="SCENARIO",
        help=f"subset of: {' '.join(TARGETS)} (default: all)",
    )
    chosen = parser.parse_args().scenarios or list(TARGETS)
    if not set(chosen) <= set(TARGETS):
        parser.error(f"scenarios are: {' '.join(TARGETS)}")
    folder = new_folder(Path(os.environ.get("OSRR_OUT", "/out")), "examples")
    print(
        "Shipped examples, all numbers as the examples print them (at 6f635d2b the "
        "quadruped\nviolation is scaled to a tenth of its value in SI units). "
        f"Output: {folder}"
    )
    broken = 0
    for scenario in chosen:
        results, problem = run_example(folder, scenario)
        print_scenario(scenario, results)
        if problem:
            broken += 1
            print(f"  BROKEN: {problem}; see {scenario}_console.txt")
    print(
        f"\nSMOKE TEST: {'BROKEN' if broken else 'OK'} "
        f"({len(chosen) - broken} of {len(chosen)} examples ran with all methods). "
        "This is not a replication verdict."
    )
    return 1 if broken else 0


if __name__ == "__main__":
    sys.exit(main())
