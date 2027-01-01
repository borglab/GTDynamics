# See LICENSE for the license information
## @file common.py
# @brief Published tables, and the output shared by the two scripts.
# @author OpenSourceRoboticsRepos
"""Reference values, typed from the two documents.

ICRA: Table I of Zhang et al., "Constraint Manifolds for Robotic Inference and
Planning", ICRA 2023, page 6. https://gerry-chen.com/publications/
Zhang23icra_constraint_manifolds_robotics/Zhang23icra_constraint_manifolds_robotics.pdf
THESIS: Table 3.1 of the dissertation of Yetong Zhang, Georgia Tech, 2024. It has
one CM-Opt row, the feasible variant (F). Its SQP rows are left out.
Each entry is (cost, violation, time in seconds). Both tables also list quadruped
state estimation, which is not in this repository.
"""
import sys

METHODS = ("soft", "penalty", "alm", "cmf", "cmi")
NAMES = {
    "soft": "Soft",
    "penalty": "Penalty",
    "alm": "AugL",
    "cmf": "CM(F)",
    "cmi": "CM(I)",
}
# scenario: size of the first three methods, size of CM-Opt (both tables)
SIZES = {
    "connected": ((909, 606), (606, 303)),
    "range": ((707, 606), (606, 505)),
    "cartpole": ((17293, 17286), (1006, 1000)),
    "cable": ((68000, 62000), (21988, 15988)),
    "quadruped": ((14266, 13950), (874, 558)),
}
ICRA = {
    "connected": {
        "soft": (141.43, 1.61e-02, 0.0263),
        "penalty": (142.43, 9.90e-03, 0.1578),
        "alm": (143.72, 2.70e-03, 0.1126),
        "cmf": (144.06, 1.45e-09, 0.0237),
        "cmi": (144.06, 5.58e-13, 0.0145),
    },
    "range": {
        "soft": (40.96, 8.13e-03, 0.0907),
        "penalty": (38.40, 5.04e-03, 0.2302),
        "alm": (40.29, 6.57e-03, 0.6959),
        "cmf": (41.63, 1.26e-11, 0.0698),
        "cmi": (41.63, 1.26e-11, 0.0650),
    },
    "cartpole": {
        "soft": (782.7, 1.91e-03, 6.1404),
        "penalty": (769.0, 7.74e-06, 29.3833),
        "alm": (771.6, 4.63e-06, 23.3063),
        "cmf": (761.1, 3.22e-13, 3.9304),
        "cmi": (761.1, 1.77e-11, 2.6053),
    },
    "cable": {
        "soft": (1.63, 1.80e-02, 3.5738),
        "penalty": (1.66, 1.12e-04, 11.1374),
        "alm": (1.66, 1.63e-04, 7.6237),
        "cmf": (1.66, 1.34e-12, 2.5850),
        "cmi": (1.66, 3.06e-12, 2.4474),
    },
    "quadruped": {
        "soft": (105.72, 2.84e-05, 6.0160),
        "penalty": (48.53, 9.35e-08, 90.5319),
        "alm": (47.16, 3.69e-06, 74.3907),
        "cmf": (47.09, 7.19e-11, 6.1469),
        "cmi": (37.83, 3.56e-08, 5.4528),
    },
}
THESIS = {
    "connected": {
        "soft": (146.50, 1.66e-03, 0.008),
        "penalty": (146.51, 1.01e-03, 0.152),
        "alm": (146.53, 3.67e-06, 0.109),
        "cmf": (146.52, 5.23e-10, 0.017),
    },
    "range": {
        "soft": (61.37, 1.01e-05, 0.138),
        "penalty": (39.53, 5.45e-04, 0.517),
        "alm": (39.52, 1.33e-04, 0.449),
        "cmf": (39.53, 8.52e-12, 0.086),
    },
    "cartpole": {
        "soft": (782.73, 1.91e-03, 5.82),
        "penalty": (769.03, 7.74e-06, 27.40),
        "alm": (771.59, 4.63e-06, 22.01),
        "cmf": (761.14, 3.06e-13, 3.53),
    },
    "cable": {
        "soft": (1.63, 1.80e-02, 3.574),
        "penalty": (1.66, 1.12e-04, 11.14),
        "alm": (1.66, 1.63e-04, 7.624),
        "cmf": (1.66, 1.34e-12, 2.585),
    },
    "quadruped": {
        "soft": (105.72, 2.84e-05, 5.495),
        "penalty": (48.53, 9.35e-08, 86.19),
        "alm": (47.16, 3.69e-06, 69.06),
        "cmf": (44.76, 1.77e-14, 5.182),
    },
}


def print_scenario(scenario, results):
    """Print our results (method: size, cost, violation, time) beside the tables."""
    sizes = {m: SIZES[scenario][m.startswith("cm")] for m in METHODS}
    print(
        f"\n{scenario}\n  {'method':8s}{'size':>12s} {'same':>4s}"
        f" |{'cost':>9s}{'ICRA':>9s}{'thesis':>9s}"
        f" |{'violation':>10s}{'ICRA':>9s}{'thesis':>9s}"
        f" |{'time s':>8s}{'ICRA':>9s}{'thesis':>8s}"
    )
    for method in (m for m in METHODS if m in results):
        size, cost, violation, seconds = results[method]
        icra = ICRA[scenario][method]
        thesis = THESIS[scenario].get(method)
        old = "---"  # the dissertation has no CM(I)
        if thesis:
            old = [f"{x:{f}}" for x, f in zip(thesis, (".2f", ".2e", ".3f"))]
        print(
            f"  {NAMES[method]:8s}{size[0]:>6d}x{size[1]:<5d}"
            f" {'yes' if size == sizes[method] else 'NO':>4s}"
            f" |{cost:9.2f}{icra[0]:9g}{old[0]:>9s}"
            f" |{violation:10.2e}{icra[1]:9.2e}{old[1]:>9s}"
            f" |{seconds:8.3f}{icra[2]:9.4f}{old[2]:>8s}"
        )
    sys.stdout.flush()


def new_folder(base, name):
    """Create the next free folder base/name_001, ...; nothing is ever deleted."""
    for number in range(1, 1000):
        folder = base / f"{name}_{number:03d}"
        try:
            folder.mkdir()
            return folder
        except FileExistsError:
            continue
        except OSError as error:
            print(f"cannot create {folder}: {error}")
            break
    sys.exit(2)
