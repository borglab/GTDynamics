# See LICENSE for the license information
## @file run.py
# @brief Compares a reconstruction of the 2023 solvers with the published tables.
# @author OpenSourceRoboticsRepos
"""Historical comparison: 2023 solver settings against the published tables.

This is not a benchmark of the current GTDynamics. driver.cpp runs the problems of
the examples with the solver settings of June 2023 (commit a9622650), and this
script compares the results with Table I of the ICRA 2023 paper and with Table 3.1
of the dissertation.

Checks of a scenario, for one variant of CM-Opt:
  a  problem sizes equal to the table
  b  cost within 1 % of the table
  c  violation at most 1e-6, and below soft, penalty and AugL
  d  cost not above penalty and AugL (margin 0.1 %)
  e  faster than penalty and AugL
Criterion: at least 4 of the 5 scenarios pass all their checks. A failed check alone
does not decide the verdict.

Output: a new folder historical_2023_NNN in OSRR_OUT (default /out). Nothing is
deleted.
Exit codes: 0 everything ran and every printed verdict is MET (or there is none,
because not all five scenarios were run); 3 everything ran, but a verdict is NOT
MET; 1 a run failed, or the recomputation disagrees; 2 wrong use or no output folder.
"""
import argparse
import csv
import json
import os
import statistics
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common import (  # noqa: E402
    ICRA,
    METHODS,
    NAMES,
    SIZES,
    THESIS,
    new_folder,
    print_scenario,
)
from recompute import recompute  # noqa: E402

NEEDED = 4
# The variant judged in our first evaluation, where the table has only one.
FIRST_VARIANT = {
    "connected": "cmf",
    "range": "cmf",
    "cartpole": "cmi",
    "cable": "cmf",
    "quadruped": "cmi",
}


def find_driver(scenario):
    """Path of the driver in the build tree."""
    build = Path("/opt/GTDynamics/build")
    return next(p for p in build.rglob(f"osrr_{scenario}") if p.is_file())


def run_driver(folder, scenario, settings):
    """Run one scenario; returns True if it ended well."""
    env = dict(os.environ, OSRR_HEADING=settings["heading"])
    env.pop("OSRR_NOISE", None)
    if settings["noise"] != "default":
        env["OSRR_NOISE"] = settings["noise"]
    command = [find_driver(scenario), folder, str(settings["repeats"])]
    with open(folder / f"{scenario}_console.txt", "w", encoding="utf-8") as log:
        try:
            done = subprocess.run(
                command + [",".join(METHODS)],
                stdout=log,
                stderr=subprocess.STDOUT,
                env=env,
                check=False,
                timeout=3000,
            )
        except subprocess.TimeoutExpired:
            return False
    return done.returncode == 0


def load(folder, scenario):
    """Results as method: (size, cost, violation, median time)."""
    rows = {}
    path = folder / f"{scenario}_results.csv"
    if path.exists():
        with open(path, newline="", encoding="utf-8") as handle:
            for row in csv.DictReader(handle):
                rows.setdefault(row["method"], []).append(row)
    return {
        method: (
            (int(runs[0]["f_dim"]), int(runs[0]["v_dim"])),
            float(runs[0]["cost"]),
            float(runs[0]["raw_l2"]),
            statistics.median(float(r["time_s"]) for r in runs),
        )
        for method, runs in rows.items()
    }


def failed_checks(scenario, results, reference_cost, variant):
    """Letters of the checks that do not hold."""
    size, cost, violation, seconds = results[variant]
    others = [results[m] for m in ("penalty", "alm")]
    passed = {
        "a": (results["soft"][0], size) == SIZES[scenario],
        "b": abs(cost / reference_cost - 1) <= 0.01,
        "c": violation <= 1e-6
        and violation < min(results[m][2] for m in ("soft", "penalty", "alm")),
        "d": cost <= 1.001 * min(x[1] for x in others),
        "e": seconds < min(x[3] for x in others),
    }
    return [letter for letter, holds in passed.items() if not holds]


def evaluate(title, results, table, variants):
    """Print the checks of every scenario and the verdict; returns the verdict."""
    print(f"\n{title}")
    passed = 0
    holding = dict.fromkeys("abcde", len(variants))
    for scenario, variant in variants.items():
        reference = table[scenario].get(variant, table[scenario]["cmf"])[0]
        failed = failed_checks(scenario, results[scenario], reference, variant)
        passed += not failed
        for letter in failed:
            holding[letter] -= 1
        cost = results[scenario][variant][1]
        print(
            f"  {scenario:10s}{NAMES[variant]}  cost {cost:7.2f}, table "
            f"{reference:7.2f} ({100 * (cost / reference - 1):+6.2f} %)  "
            + (f"checks that do not hold: {' '.join(failed)}" if failed else "all hold")
        )
    met = passed >= NEEDED
    counts = ", ".join(f"{letter} {n}" for letter, n in holding.items())
    print(f"  scenarios in which each check holds: {counts}")
    print(
        f"  VERDICT: {passed} of {len(variants)} scenarios pass all checks, {NEEDED} "
        f"needed: {'MET' if met else 'NOT MET'}"
    )
    return met


def verdicts(results, settings):
    """The evaluation fixed in advance, and the later ones against Table I."""
    first = settings["noise"] == "default" and settings["heading"] == "2023"
    label = "criterion fixed before the first run" if first else "made afterwards"
    met = [
        evaluate(
            f"Dissertation, Table 3.1 ({label}; variant as in our log)",
            results,
            THESIS,
            FIRST_VARIANT,
        )
    ]
    for variant in ("cmf", "cmi"):
        met.append(
            evaluate(
                f"ICRA 2023, Table I, {NAMES[variant]} (same checks, made afterwards)",
                results,
                ICRA,
                dict.fromkeys(SIZES, variant),
            )
        )
        # The same checks on the printed numbers show what the table itself allows.
        printed = {
            s: {m: (SIZES[s][m.startswith("cm")], *v) for m, v in ICRA[s].items()}
            for s in SIZES
        }
        failed = {
            s: failed_checks(s, printed[s], ICRA[s][variant][0], variant) for s in SIZES
        }
        notes = ", ".join(f"{s} {' '.join(f)}" for s, f in failed.items() if f)
        print(
            f"  For comparison, the numbers printed in Table I pass in "
            f"{sum(not f for f in failed.values())} of {len(SIZES)} (not: {notes})"
        )
    return all(met)


def main():
    """Run the driver or read an earlier run, then compare."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--noise",
        choices=("default", "libcxx"),
        default="default",
        help="libcxx: the random numbers that libc++ (macOS) draws from the same seed",
    )
    parser.add_argument(
        "--heading",
        choices=("2023", "repository"),
        default="2023",
        help="true heading of vehicle B: of 2023, or of the compiled revision",
    )
    parser.add_argument("--repeats", type=int, default=3, help="runs per method")
    parser.add_argument("--scenarios", nargs="+", choices=SIZES, default=list(SIZES))
    parser.add_argument("--check", type=Path, help="only evaluate this earlier folder")
    args = parser.parse_args()

    errors = 0
    if args.check:
        folder = args.check
        try:
            settings = json.loads((folder / "settings.json").read_text("utf-8"))
        except OSError as error:
            parser.error(str(error))
    else:
        if args.repeats < 1:
            parser.error("--repeats must be at least 1")
        folder = new_folder(Path(os.environ.get("OSRR_OUT", "/out")), "historical_2023")
        settings = {
            "noise": args.noise,
            "heading": args.heading,
            "repeats": args.repeats,
            "scenarios": args.scenarios,
            "load_average_at_start": os.getloadavg(),
        }
        (folder / "settings.json").write_text(json.dumps(settings) + "\n", "utf-8")
        for scenario in settings["scenarios"]:
            if not run_driver(folder, scenario, settings):
                errors += 1
                print(f"ERROR: {scenario} did not finish, see {scenario}_console.txt")
    print(f"2023 solver settings, {settings}\nFolder: {folder}")

    results = {}
    for scenario in settings["scenarios"]:
        results[scenario] = load(folder, scenario)
        print_scenario(scenario, results[scenario])
        if set(results[scenario]) < set(METHODS):
            errors += 1
            print("  ERROR: results are missing")
        else:
            errors += recompute(folder, scenario, results[scenario])
    if errors:
        print(f"\nNO VERDICT: {errors} errors in the run or in the recomputation")
        return 1
    if set(results) != set(SIZES):
        print("\nNO VERDICT: it needs all five scenarios")
        return 0
    return 0 if verdicts(results, settings) else 3


if __name__ == "__main__":
    sys.exit(main())
