# See LICENSE for the license information
## @file recompute.py
# @brief Recomputes cost and violation from the exported trajectories.
# @author OpenSourceRoboticsRepos
"""Independent recomputation for connected poses, range constraint and cart-pole."""
import csv
import math


def rows(path):
    """Rows of a CSV file; every column except "vehicle" is a number."""
    with open(path, newline="", encoding="utf-8") as handle:
        return [
            {k: v if k == "vehicle" else float(v) for k, v in row.items()}
            for row in csv.DictReader(handle)
        ]


def wrap(angle):
    """Angle between -pi and pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def between(p, q):
    """SE(2) pose q in the frame of p."""
    dx, dy = q[0] - p[0], q[1] - p[1]
    c, s = math.cos(p[2]), math.sin(p[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(q[2] - p[2])


def error2(p, q):
    """Squared norm of the SE(2) logarithm of p^-1 q."""
    x, y, angle = between(p, q)
    half = 0.5 * angle
    a = half / math.tan(half) if abs(half) > 1e-9 else 1.0
    return (a * x + half * y) ** 2 + (a * y - half * x) ** 2 + angle**2


def vehicles(path):
    """Poses of the two vehicles."""
    data = rows(path)
    return tuple([(r[v + "x"], r[v + "y"], r[v + "th"]) for r in data] for v in "ab")


def ground_truth(path):
    """Ground truth by our own formula; the exported one only selects which.

    The heading of B is either -0.1 k, or constant for k >= 1 where the examples
    compute "-k * 0.1" with an unsigned 64-bit k.
    """
    exported = vehicles(path)
    for name, heading in (
        ("constant for k >= 1 (unsigned k, as in 2023)", lambda k: (-k) % 2**64 * 0.1),
        ("-0.1 k (corrected)", lambda k: -0.1 * k),
    ):
        steps = range(len(exported[0]))
        truth = (
            [(0.1 * k, 5.0, wrap(0.1 * k)) for k in steps],
            [(0.1 * k, -5.0, wrap(heading(k))) for k in steps],
        )
        if all(
            error2(p, q) < 1e-18
            for mine, theirs in zip(truth, exported)
            for p, q in zip(mine, theirs)
        ):
            return name, truth
    raise ValueError("the exported ground truth has an unknown heading of vehicle B")


def two_vehicles(folder, scenario, method, truth):
    """Cost and violation (L2) of a solution, from its poses."""
    tracks = vehicles(folder / f"{scenario}_{method}_traj17.csv")
    violation = 0.0
    for pa, pb, ta, tb in zip(*tracks, *truth):
        if scenario == "connected":
            violation += error2(between(ta, tb), between(pa, pb))
        else:
            violation += (math.dist(pa[:2], pb[:2]) - math.dist(ta[:2], tb[:2])) ** 2
    cost = sum(error2(truth[i][0], tracks[i][0]) for i in (0, 1))
    for r in rows(folder / f"{scenario}_odometry.csv"):
        k, track = int(r["k"]), tracks["ab".index(r["vehicle"])]
        cost += error2((r["dx"], r["dy"], r["dth"]), between(track[k], track[k + 1]))
    return 0.5 * cost / 0.1**2, math.sqrt(violation)


def cartpole(folder, method):
    """Cost, and largest residual of the closed-form equations of motion."""
    big_m, m, length, inertia, g, dt = 20.0, 0.3, 0.15, 0.00225, 9.8, 0.01
    data = rows(folder / f"cartpole_{method}_traj17.csv")
    worst = max(abs(data[0][k]) for k in ("x", "xd", "xdd", "th", "thd"))
    cost = 0.0
    for r in data:
        c, s = math.cos(r["th"]), math.sin(r["th"])
        force = (big_m + m) * r["xdd"] + m * length * (
            r["thdd"] * c - r["thd"] ** 2 * s
        )
        torque = (inertia + m * length**2) * r["thdd"] + m * length * (
            r["xdd"] * c + g * s
        )
        worst = max(worst, abs(force - r["force"]), abs(torque), abs(r["torque"]))
        cost += (r["force"] / 20.0) ** 2
    for p, q in zip(data, data[1:]):
        for x, v in (("x", "xd"), ("th", "thd"), ("xd", "xdd"), ("thd", "thdd")):
            cost += ((q[x] - p[x] - 0.5 * dt * (p[v] + q[v])) / 1e-3) ** 2
    last = data[-1]
    cost += ((last["x"] - 1) / 1e-5) ** 2 + ((last["th"] - math.pi) / 1e-5) ** 2
    cost += sum((last[k] / 5e-3) ** 2 for k in ("xd", "xdd", "thd", "thdd"))
    return 0.5 * cost, worst


def recompute(folder, scenario, results):
    """Compare with the values of the driver; returns the number of errors."""
    if scenario not in ("connected", "range", "cartpole"):
        print("  recomputed: no (only the three scenarios above)")
        return 0
    errors, truth = 0, None
    try:
        if scenario != "cartpole":
            heading, truth = ground_truth(folder / f"{scenario}_truth.csv")
            print(f"  true heading of vehicle B: {heading}")
        for method, (_, cost, violation, _) in results.items():
            if truth:
                own, other = two_vehicles(folder, scenario, method, truth)
                same = abs(other - violation) <= 1e-9 + 1e-6 * violation
            else:
                # Another scaling than that of the constraint factors, so only the
                # size is compared, for the two CM-Opt variants.
                own, other = cartpole(folder, method)
                same = not method.startswith("cm") or other <= 1e-5
            if abs(own / cost - 1) > 1e-6 or not same:
                errors += 1
                print(f"  ERROR: {method} recomputed: cost {own}, violation {other}")
    except (OSError, ValueError) as error:
        errors += 1
        print(f"  ERROR: cannot recompute: {error}")
    if not errors:
        print("  recomputed from the trajectories: agrees for every method")
    return errors
