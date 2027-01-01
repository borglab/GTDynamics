---
venue: ICRA
year: 2023
repo: borglab__GTDynamics
url: https://github.com/borglab/GTDynamics
commit: 6f635d2b
paper: Constraint Manifolds for Robotic Inference and Planning
languages: C++, Python
ros: none
upstream_docker: "docker/Dockerfile (Ubuntu bionic), older than the code, not tried"
replication_files: "docker/Dockerfile.demo, docker/Dockerfile.demo.dockerignore, docker/demo/{driver.cpp,run_demo.py,hook.cmake,targets.cmake}"
base_image: ubuntu:24.04
gpu_required: "no"
data: bundled (robot models) and synthetic (seeded noise)
demo: "Connected poses, range constraint and cart-pole planning with soft, penalty, augmented Lagrangian and constraint manifold optimization, with independent recomputation of violation and cost"
run_command: "docker build -f docker/Dockerfile.demo -t osrr/borglab__gtdynamics:demo . && docker run --rm osrr/borglab__gtdynamics:demo"
result: partial
result_detail: "CM-Opt strictly feasible in 5 of 5 scenarios (violation 1e-14 to 3e-8) and problem sizes equal the dissertation table; all checks hold for cart-pole and cable robot (costs 761.14 and 1.66 as in the table); quadruped cost 38.61 (table 44.76); with the noise drawn here CM-Opt ends at a worse local minimum in the range problem (53.9 against 34.2)"
fixes: "GTSAM pinned as in .github/gtsam-revision.txt; output directory data/ created; own driver with the June 2023 solver schedules"
image_size: 1.52 GB
build_minutes: 28
work_minutes: 85
date: "2026-12-31"
---

## Summary
GTDynamics holds the authors' implementation of constraint manifold optimization (CM-Opt). It builds on CPU, and five of the six scenarios are in `examples/example_constraint_manifold`.
CM-Opt gives feasible results in all five. The cart-pole and cable robot results match the reference. The result is **partial**: only 2 of 5 scenarios pass every check, and the rule fixed before the first run asked for 4.

**Source of the reference numbers.** The ICRA paper is closed access; only its abstract was read ("generates strictly feasible results with increased efficiency as compared to state-of-the-art constrained optimization methods"). The numbers are from Table 3.1 of the first author's dissertation (Y. Zhang, Georgia Tech, 2024, Chapter 3, same method). We do not know which rows are in the ICRA paper.

## Repository
C++17 library on GTSAM, licence file with BSD-style terms (Georgia Tech). Method: `gtdynamics/cmopt`; benchmark: `gtdynamics/constrained_optimizer`. Quadruped state estimation, the sixth scenario, was not found in the current tree or in the June 2023 tree (a9622650).

## Steps
1. Criterion written before the build. Three dated amendments followed: the first before any run, the other two after seeing results (noise variant, augmented Lagrangian loop). The label rule was not changed.
2. Recipe of the Linux CI (GTSAM 8806b336, sdformat 15, TBB off), limited to the library and these examples. First attempts failed on our side: a missing Boost component and a CMake hook path. GTSAM took 13 min and the rest 13 min with 2 jobs.
3. **Setting E**: shipped examples with `--methods all`. **Setting D (judged)**: our driver runs the authors' problems and optimizers with the schedules of the June 2023 examples, which explain the iteration counts of the table (450 = 15 x 30, 1200 = 12 x 100).
4. The augmented Lagrangian (AugL) of the pinned GTSAM does not follow that schedule (cart-pole 794.2), so for D we transcribed the 2023 loop. It then gave 771.59 and 47.16, exactly as in the table.
5. `testConstraintManifold` and `testManifoldOptimizer_rot2` pass.

## Result
Setting D, three runs, medians; load average 1 to 2 on 8 threads. Reference in parentheses. Violation is the L2 norm of the unweighted constraint errors, computed by our driver.

| Scenario | CM-Opt size | CM-Opt cost | Soft cost | Penalty cost | AugL cost | CM-Opt violation | Best other |
|---|---|---|---|---|---|---|---|
| Connected poses | 606x303 (same) | 174.78 (146.52) | 171.67 (146.50) | 172.86 (146.51) | 173.49 (146.53) | 1.3e-14 (5.2e-10) | 9.3e-3 |
| Range constraint | 606x505 (same) | 53.89 (39.53) | 46.52 (61.37) | 34.25 (39.53) | 34.33 (39.52) | 3.4e-8 (8.5e-12) | 4.6e-3 |
| Cart-pole | 1006x1000 (same) | 761.14 (761.14) | 782.73 (782.73) | 769.03 (769.03) | 771.59 (771.59) | 6.8e-12 (3.1e-13) | 4.6e-6 |
| Cable robot | 21988x15988 (same) | 1.66 (1.66) | 1.63 (1.63) | 1.66 (1.66) | 1.66 (1.66) | 5.1e-13 (1.3e-12) | 1.1e-4 |
| Quadruped planning | 874x558 (same) | 38.61 (44.76) | 105.72 (105.72) | 48.53 (48.53) | 47.16 (47.16) | 4.7e-9 (1.8e-14) | 9.4e-7 |

Time of the other method divided by the time of CM-Opt (reference in parentheses; below 1 means CM-Opt is slower):

| Scenario | Soft | Penalty | AugL | Checks a b c d e |
|---|---|---|---|---|
| Connected poses | 0.56 (0.47) | 5.2 (8.9) | 4.4 (6.4) | a c e hold; b d do not |
| Range constraint | 0.56 (1.6) | 0.88 (6.0) | 1.95 (5.2) | a c hold; b d e do not |
| Cart-pole | 0.98 (1.6) | 4.6 (7.8) | 3.8 (6.2) | all hold |
| Cable robot | 0.29 (1.4) | 2.5 (4.3) | 1.7 (2.9) | all hold |
| Quadruped planning | 1.3 (1.1) | 20 (17) | 17 (13) | a c d e hold; b does not |

Checks: a sizes; b CM-Opt cost within 1 %; c violation at most 1e-6 and below the others; d cost not above penalty and AugL (0.1 % margin); e faster than penalty and AugL. As in the authors' benchmark, the CM-Opt time leaves out the first projection onto the manifolds (0.007 s, 0.005 s, 0.12 s, 1.1 s, 0.20 s).
- **Noise-dependent costs.** The first two scenarios use random odometry. Another standard library draws other values from the same seed; with our emulation of libc++ (macOS) the CM-Opt costs are 143.7 and 41.6, also not the table's. The noise of the table is unknown. In connected poses the other methods are lower by up to 1.8 % while violating the constraints.
- **Range constraint.** CM-Opt stops at a local minimum with a higher cost than penalty and AugL (53.9 against 34.2 and 34.3). With the emulated noise it is also higher than penalty (41.6 against 38.4).
- **Independent check.** Our Python recomputed cost and violation of the first two scenarios from the poses, and checked the cart-pole against its closed-form equations of motion. Costs agree within 1e-6 (relative) for every method, and all are the original cost without penalty terms. Cart-pole residual of CM-Opt: 2.7e-10. The cable robot and quadruped were checked only by evaluating the constraint factors again in our driver.
- **SQP** (shipped optimizer, default parameters, not judged): 22.88, 1.14, 782.63 and 101.89 for connected, range, cart-pole and quadruped, with violations 4.8, 1.7, 1.9e-3 and 4.0e-3. It does not reproduce the table (146.53, 39.52, 769.48, 53.20), whose parameters are unknown.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/borglab__GTDynamics.git
cd borglab__GTDynamics
docker build -f docker/Dockerfile.demo -t osrr/borglab__gtdynamics:demo .
docker run --rm osrr/borglab__gtdynamics:demo          # about 2 min, ends with [demo] RESULT: PASS
mkdir -p out && docker run --rm --user "$(id -u)" -v "$PWD/out:/out" osrr/borglab__gtdynamics:demo full   # about 25 min
```
The demo prints the cost and time checks of the two noise-dependent scenarios as INFO, because they do not hold here. `full` applies every check and therefore ends with FAIL (6 checks).

## Limitations / notes
Defects seen in the current code:
- `main_range_constraint.cpp:232`: on a fresh clone the example stops with "Failed to open trajectory file", because `data/` does not exist yet. Running another example first, or `mkdir data`, avoids it.
- `main_connected_poses.cpp:182`, `main_range_constraint.cpp:125`: `-k * 0.1` with an unsigned `k` wraps around, so the true heading of vehicle B is constant (-0.332 rad) for all k >= 1 instead of -0.1 k. The 2022 and 2023 versions have the same line.
- `main_quadruped.cpp:51`: the violation is scaled by 1e-3, but the constraint sigma is 1e-2 (`QuadrupedUtils.h:102`), so it is printed 10 times too small. The table has the same factor (soft 2.84e-5, ours 2.84e-4 in SI units).
- `ConstrainedOptBenchmark.cpp:554,580,607`: the iteration count is written as 0 for penalty, augmented Lagrangian and CM-Opt.
- Shipped quadruped example (setting E): CM(I) ends at cost 2673 and CM(F) at a printed violation of 0.42 (about 4 in SI units). With the 2023 settings, including the projection retractor, both are feasible, with costs 38.6 and 51.4. We did not isolate which changed setting is responsible.
- Shipped cart-pole example (E): the augmented Lagrangian ends at cost 1538 with violation 2e-3.

## Reviewer note (2026-12-31)
- Cost and violation of connected poses and range constraint were recomputed from the exported poses with separate code and agree for soft, penalty, AugL and CM(F). The unsigned `-k * 0.1` and its heading of -0.332 rad were confirmed.
- Connected poses: an own refinement (least squares with a strong constraint weight) ends at cost 174.781 and violation 2e-6, both from the penalty solution and from the CM-Opt solution. So CM-Opt found the constrained minimum, and check d fails there only because penalty and AugL violate the constraints.
- Range constraint: the same refinement from the penalty solution gives a feasible trajectory with cost 34.60, so the CM-Opt cost of 53.89 is a real loss of optimality. Refined from the CM-Opt solution, the cost only falls to 51.5.
- With the augmented Lagrangian of the pinned GTSAM instead of the transcribed 2023 loop (amendment 3), check e would also fail for cart-pole (2.4 s against 8.3 s, but at cost 794.2 and violation 2e-3). The label would be the same.

## Test of this branch
Done on 2027-01-01 on a second computer (16 threads, shared with other jobs; 3 CPU cores and 16 GB for the container, no GPU), from a fresh clone. The upstream `master` was still at the tested commit 6f635d2b. The build took 15 min with 3 jobs.

Changes of the Docker files since the replication: the image name `gtdynamics:demo`, file headers and formatting with the settings of the repository (clang-format 20.1.8, Black 24.10.0), the last line of the demo also counts the INFO checks that do not hold, and `/out` and `data/` are writable for every user. Without the last change, `full` with `--user` failed for the two upstream examples if the user ID was not that of the image.

Results:
- Costs, violations and problem sizes of the five scenarios are the same as in the table above, to the digits given there.
- Demo: PASS, with 4 or 5 INFO checks that do not hold (cost and time of the two estimation scenarios).
- `full`, final run: FAIL with 6 failed checks, the same 6 as in the replication. The first run, with the older files, ended with 9 failed checks: 7 of the criterion (the 6 of the replication, and the time of the cable robot, 5.1 s against 4.4 s for AugL) and the 2 upstream examples that could not write. In the final run the cable robot took 2.7 s, and AugL 4.6 s. The computer is shared, so the times vary.
- `testConstraintManifold` and `testManifoldOptimizer_rot2` pass. The shipped examples (setting E) and SQP give the values of the log.
- **Own recomputation** with separate code (matrices of SE(2), Lagrange equations of the cart-pole): the cost of connected poses, range constraint and cart-pole agrees within 1e-12 (relative) for all methods, and the violation of the two estimation problems to the digits given.

Further tests, each on a copy inside a container:
- **Heading of vehicle B** (`k * -0.1` instead of `-k * 0.1`), default noise. Range constraint: CM-Opt 38.43, penalty 39.06, AugL 39.33, soft 42.08. Connected poses: CM-Opt 165.73, penalty 163.94, AugL 164.46, soft 162.84. With the emulated libc++ noise CM-Opt gives 40.20 and 155.43. None of these are the values of the table.
- **Other noise**, 30 seeds (1 to 30), range constraint: median costs of CM-Opt, penalty and AugL 44.21, 43.16 and 42.56 as released, and 43.17, 42.50 and 43.10 with the corrected heading. CM-Opt ends more than 2 % above the better of the other two in 14 of 30 cases as released, and in 4 of 30 with the corrected heading; more than 10 % above in 8 and 2. The default seed (57 % above) is worse than all 30. In the connected poses CM-Opt is always about 1 % above. The violation of CM-Opt is below 1e-7 in all cases.
- **`data/` directory**: with `std::filesystem::create_directories(kDataPath);` before the first export, the range example runs on a fresh clone. `main_arm_kinematic_planning.cpp` stops in the same way as the range example.
- **Quadruped as shipped** (setting E; printed violations, to be multiplied by 10 for SI units). The example creates `BasisRetractor`, which does not read the `sigma` and `useBasisKeys` that the example sets; `ProjectionRetractor` reads them, and the 2023 version used the projection.

| Change in the shipped quadruped example | CM(F) cost, violation | CM(I) cost, violation |
|---|---|---|
| none | 29.93, 4.2e-1 | 2673.3, 1.5e-9 |
| `ProjectionRetractorCreator` | 39.34, 5.8e-6 | 76.71, 6.3e-11 |
| outer solver settings of 2023 | 29.40, 4.0e-1 | 277.05, 3.5e-9 |
| 10 retraction iterations for CM(I) | 29.93, 4.2e-1 | 906.77, 3.2e-9 |
| projection, and 10 iterations for CM(I) | 39.34, 5.8e-6 | 39.34, 4.0e-10 |
| projection, and outer solver settings of 2023 | 38.61, 1.7e-6 | 55.54, 2.6e-14 |

So the retractor is the setting that matters most for the feasibility of CM(F).
- **Unit scale**: the violation that the benchmark computes before scaling is 1000 times the SI value in the cart-pole and 100 times in the quadruped, so the factor 1e-3 gives SI units only in the cart-pole.
- **ICRA paper**: no public author copy was found (arXiv, NSF public access repository, OpenAlex, pages of the authors).
