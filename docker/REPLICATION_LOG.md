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
replication_files: "docker/Dockerfile.demo, docker/Dockerfile.demo.dockerignore, docker/demo/{run_demo.py,common.py}, docker/demo/historical_2023/{run.py,recompute.py,driver.cpp,hook.cmake,targets.cmake}"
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

**Correction (2027-01-01):** this was our mistake in the search, not a closed paper. Frank Dellaert pointed us to the [public copy on Gerry Chen's page](https://gerry-chen.com/publications/Zhang23icra_constraint_manifolds_robotics/Zhang23icra_constraint_manifolds_robotics.pdf#page=6). We have now read it, and its Table I is the primary reference, see "Update" at the end. Everything between here and that section was written before, with the dissertation as the only reference.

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
These are the commands of the first version. For the present files see "Update" at the end.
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
- **ICRA paper**: no public author copy was found (arXiv, NSF public access repository, OpenAlex, pages of the authors). Corrected on the same day: there is one, see "Update".

## Update after the reply of the authors (2027-01-01)
Thanks to Frank Dellaert for the public copy of the paper, for running our driver on his side, and for the four requests in [#488](https://github.com/borglab/GTDynamics/pull/488).

**What changed in the files, and why**
1. *Reference.* Every result is now printed beside Table I of the ICRA paper (CM(F) and CM(I) separately) and beside Table 3.1 of the dissertation: size, cost, violation, time. Table I has six scenarios. Quadruped state estimation is still missing here: we searched the current tree and the history of all branches again and found only a hybrid contact state estimator (`feature/contact-state-estimator`), which is another problem.
2. *Verdict.* The old script returned FAIL as soon as one check failed, also when four of five scenarios passed. Now the failed checks are listed, and the verdict only counts the scenarios. The smoke test of the default image has its own word and never speaks about replication.
3. *Files.* The old script deleted `*_results.csv` in the output folder, also files of others. Now nothing is deleted or overwritten: every run creates a new folder (`examples_001`, `historical_2023_001`, ...), so old results cannot be judged as new.
4. *Separation.* The default image runs only the shipped examples. The driver with the solver settings of June 2023 is a second, optional image, in `docker/demo/historical_2023/`.

```
docker build -f docker/Dockerfile.demo -t gtdynamics:demo .
docker run --rm gtdynamics:demo                                   # SMOKE TEST, about 3 min
docker build -f docker/Dockerfile.demo --target historical-2023 -t gtdynamics:historical-2023 .
docker run --rm gtdynamics:historical-2023                        # VERDICT, 12 to 25 min
docker run --rm gtdynamics:historical-2023 --noise libcxx
```

| Exit code | `gtdynamics:demo` | `gtdynamics:historical-2023` |
|---|---|---|
| 0 | smoke test OK | everything ran, every printed verdict is MET (or no verdict, because only some scenarios were run) |
| 1 | smoke test BROKEN | a run failed, or the recomputation disagrees |
| 2 | wrong use, or no output folder | the same |
| 3 | - | everything ran, at least one verdict is NOT MET |

**Results against Table I**, settings of 2023, commit 6f635d2b, three runs. "libc++" means our emulation of the random numbers that this library (macOS) draws from the same seed. It changes only the two estimation problems. The machine of the paper is not known.

| Scenario | Method | Cost, default noise | Cost, libc++ noise | Table I | Dissertation | Violation, default / libc++ | Table I |
|---|---|---|---|---|---|---|---|
| Connected poses | Soft | 171.67 | 141.13 | 141.43 | 146.50 | 1.8e-2 / 1.6e-2 | 1.6e-2 |
| | Penalty | 172.86 | 142.12 | 142.43 | 146.51 | 1.1e-2 / 9.9e-3 | 9.9e-3 |
| | AugL | 173.49 | 142.36 | 143.72 | 146.53 | 9.3e-3 / 1.0e-2 | 2.7e-3 |
| | CM(F) | 174.78 | 143.73 | 144.06 | 146.52 | 1.3e-14 / 1.2e-14 | 1.5e-9 |
| | CM(I) | 174.78 | **9738.18** | 144.06 | - | 2.9e-3 / **53** | 5.6e-13 |
| Range constraint | Soft | 46.52 | 40.94 | 40.96 | 61.37 | 8.2e-3 / 8.1e-3 | 8.1e-3 |
| | Penalty | 34.25 | 38.38 | 38.40 | 39.53 | 4.6e-3 / 5.0e-3 | 5.0e-3 |
| | AugL | 34.33 | 40.22 | 40.29 | 39.52 | 9.7e-3 / 1.0e-2 | 6.6e-3 |
| | CM(F) | 53.89 | 41.60 | 41.63 | 39.53 | 3.4e-8 / 4.9e-11 | 1.3e-11 |
| | CM(I) | 53.89 | 41.60 | 41.63 | - | 6.2e-7 / 4.9e-11 | 1.3e-11 |
| Cart-pole | Soft | 782.73 | same | 782.7 | 782.73 | 1.9e-3 | 1.9e-3 |
| | Penalty | 769.03 | same | 769.0 | 769.03 | 7.7e-6 | 7.7e-6 |
| | AugL | 771.59 | same | 771.6 | 771.59 | 4.6e-6 | 4.6e-6 |
| | CM(F) | 761.14 | same | 761.1 | 761.14 | 1.6e-5 | 3.2e-13 |
| | CM(I) | 761.14 | same | 761.1 | - | 6.8e-12 | 1.8e-11 |
| Cable robot | Soft | 1.63 | same | 1.63 | 1.63 | 1.8e-2 | 1.8e-2 |
| | Penalty | 1.66 | same | 1.66 | 1.66 | 1.1e-4 | 1.1e-4 |
| | AugL | 1.66 | same | 1.66 | 1.66 | 2.5e-4 | 1.6e-4 |
| | CM(F) | 1.66 | same | 1.66 | 1.66 | 5.1e-13 | 1.3e-12 |
| | CM(I) | 1.66 | same | 1.66 | - | 5.2e-13 | 3.1e-12 |
| Quadruped planning | Soft | 105.72 | same | 105.72 | 105.72 | 2.8e-4 | 2.8e-5 |
| | Penalty | 48.53 | same | 48.53 | 48.53 | 9.35e-7 | 9.35e-8 |
| | AugL | 47.16 | same | 47.16 | 47.16 | 3.7e-5 | 3.7e-6 |
| | CM(F) | 51.38 | same | 47.09 | 44.76 | 3.5e-7 | 7.2e-11 |
| | CM(I) | 38.61 | same | 37.83 | - | 4.7e-9 | 3.6e-8 |

All problem sizes are equal to both tables. In the quadruped problem, our violations of soft, penalty and AugL are ten times the values of both tables: this is the unit scale described above.

**Verdicts.** Checks as above (a size, b cost within 1 %, c violation, d cost not above penalty and AugL, e time). The checks that do not hold are in parentheses.

| | Dissertation, default noise | Table I, CM(F), default / libc++ | Table I, CM(I), default / libc++ | Numbers printed in Table I |
|---|---|---|---|---|
| Made | **criterion fixed before the first run** | afterwards | afterwards | afterwards |
| Connected poses | no (b d) | no (b d) / no (d) | no (b c d e) / no (b c d) | no (d) |
| Range constraint | no (b d e) | no (b d e) / no (d) | no (b d e) / no (d) | no (d) |
| Cart-pole | yes, CM(I) | no (c) / no (c) | yes / yes | yes |
| Cable robot | yes, CM(F) | yes / yes | yes / yes | yes |
| Quadruped planning | no (b), CM(I) | no (b d) / no (b d) | no (b) / no (b) | yes |
| Scenarios that pass | **2 of 5, not met** | 1 / 1 of 5, not met | 2 / 2 of 5, not met | 3 of 5 |

- The verdict of the criterion stays as it was: 2 of 5. The other columns use the same checks and limits, but were made when all results were known.
- The numbers printed in Table I would not reach 4 of 5 either, because there the penalty method also has a lower cost than CM-Opt in connected poses (142.43 against 144.06) and range constraint (38.40 against 41.63). Check d came from the dissertation, where these costs are almost equal. So the failed d of these two scenarios agrees with the paper.
- With the libc++ noise the cost of CM(F) is within 1 % of Table I in four of the five scenarios, and the costs of soft, penalty and AugL in all five. What differs then: CM(F) in the quadruped (51.38 against 47.09) and its violation in the cart-pole (1.6e-5 against 3.2e-13), CM(I) in the quadruped (2.1 % above) and in connected poses.
- **CM(I) in connected poses** diverges with the libc++ noise and the settings of 2023 (one retraction iteration). With two iterations or more it gives 143.73 and a violation of 1e-14. The shipped example, compiled with the same noise, also ends badly with CM(I) (cost 47118.7, violation 1.8e-6), while its CM(F) gives 143.733. We did not look for the reason.
- The times come from one computer shared with other jobs (load average 5 to 11 on 16 threads, 3 cores for the container; for part of the first run one of our own builds ran too). We do not draw conclusions from small time differences.

**With the fixes of [#489](https://github.com/borglab/GTDynamics/pull/489)** (head 796c4000, built and run in the same way). The smoke test is OK on both revisions. The shipped examples give there, beside the table in the description of #489:

| Scenario | Method | Cost, here / #489 | Violation, here / #489 |
|---|---|---|---|
| Connected poses | CM(F) | 165.729 / 165.729 | 1.42e-14 / 1.42e-14 |
| Range constraint | CM(F) | 38.432 / 38.432 | 3.22e-10 / 3.22e-10 |
| Quadruped planning | Soft | 105.720 / 105.720 | 2.84e-4 / 2.84e-4 |
| Quadruped planning | CM(F) | 51.775 / 51.775 | 3.07e-7 / 3.07e-7 |
| Quadruped planning | CM(I) | 39.236 / 39.214 | 3.26e-9 / 5.74e-10 |

- The historical image keeps the heading of vehicle B of 2023 on every revision, so the comparison with Table I does not change when #489 is merged: on its head it gives the same costs, violations and verdicts as on 6f635d2b. `--heading repository` takes the heading of the compiled revision instead (there: CM(F) 165.73 and 38.43).
- The recomputation reads the exported ground truth only to recognise which of the two headings was used, prints it, and stops with an error if it is neither. Tested with a changed heading: error, no verdict, code 1.
- CM(I) in connected poses, shipped example compiled with the libc++ noise: also on #489 no step is accepted (cost 44531, violation 1.8e-6), while CM(F) gives 155.43. With the default noise it is fine (165.73).

**Tests of the scripts**
- Foreign files (`x_results.csv`, and files with the names of our own results in the output folder and in `examples_001` and `historical_2023_001`) have the same checksum after both images ran.
- An example or driver replaced by a program that fails ends with code 1, although good results of earlier runs are in the output folder.
- Constructed results in which five, four and three scenarios pass give MET, MET and NOT MET (codes 0, 0 and 3). With four, the failed checks of the fifth are still listed.
- Wrong arguments, or an output folder that is not writable: code 2. A subset of scenarios: no verdict, code 0.
