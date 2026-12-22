# Recursive Newton–Euler in GTDynamics

This English, interactive companion to Prof. Marco Gabiccini’s
[RNEA passo per passo](https://marcogabiccini.github.io/RobotMechanicsLab/presentazione_RNEA.html#s1)
uses the presentation’s three-revolute-joint example, trajectory and load.
The original credits Eugeniu Grabovic and Marco Gabiccini © 2026.

![RNEA elimination with the active wrench balance and sparse matrix](docs/rnea.png)

## Run the lesson

From `apps`, use Node 22 or newer and run the following commands.

```sh
npm ci
npm run dev
```

Open <http://localhost:3000/rnea/#s1> or select RNEA in the [launcher](../README.md).
Direct URLs support `#s1` through `#s10`. Old elimination links `#s17` through
`#s26` map to these ten steps. Arrow keys step
through the explanation. M starts or pauses the prescribed motion. Keys 1–3
change playback speed without changing the dynamics. Drag the arm view to
orbit and scroll to zoom.

Select a labeled square to inspect the constraint, its variables and the GTDynamics
builder call. **All 31 factors** opens the complete one-slice graph.

## From the model to the algorithm

Start with [Arm Physics](../arm-physics/README.md) for the frame conventions
and 18 physical factors. The [ABA tutorial](../aba/README.md) uses the same
system with a different choice of root variables.

- Steps 1–2 fix angles, rates, poses, twists and the applied load.
  The 13 remaining constraints relate 13 unknown blocks to three free
  joint acceleration inputs.
- Step 3 eliminates the three motor torques, the paired reaction and incoming
  wrenches from base to tip, then the twist derivatives from tip to base.
  Each variable touches one remaining square with an invertible frontal block.
  Rearranging that equation gives a deterministic assignment and leaves no constraint on its inputs.
- Step 4 shows the complete directed acyclic graph before evaluation.
- Steps 5–6 evaluate the assignments in reverse order and compare the
  torques against a direct C++ QR solve. Steps 7–10 explore applications.

In steps 3 and 5, **Play steps** animates one phase and stops at its end.
The variable buttons and arrow keys let you inspect individual operations.
The separate motion controls change the prescribed sample. In step 5,
edit any purple joint acceleration to evaluate the same DAG with a different
input. Changing the sample or leaving the step restores the prescribed motion.

### Reading the matrix

In steps 2–6, **Matrix** and **Robot** switch the view beside the graph.
**Original** groups variables by quantity in the native system. **Follow steps**
moves each constraint row and the matching variable column to the next diagonal
position during elimination. **RNEA** previews the final permutation.

The common system has 63 rows and 66 columns. The first 13 column
blocks contain the 63 unknown scalars. Purple columns on the right contain
the coefficients of the three inputs. In the ordered view, each of the 13
teal pivots and 17 dependency blocks contains dots for its nonzero entries.
Blocks occupy equal space for readability. Hover over a block to locate its
constraint or assignment in the graph, or select it to see its dimensions,
coefficients and the corresponding right-hand side. The full RNEA permutation
leaves every block below the diagonal empty. Back-substitution starts at A₀
in the bottom row and finishes with the torques at the top. Select a DAG node
to highlight its direct parents, incoming arrows and corresponding matrix row.

## How the comparison works

[The C++ example](native/export.cpp) builds and solves a GTDynamics graph
independently at each of 241 times for each of four gravity/load combinations.
It uses a fixed base, prescribed joint angles, rates and accelerations, and
a known external wrench on link 2. The fixed base pose, twist and acceleration,
nine joint inputs and prescribed wrench give 13 unary equality constraints.
Six other factor families contribute three factors each.

| Graph label | Factor | Builder |
| --- | --- | --- |
| P | PoseFactor | Kinematics::graph |
| V | TwistFactor | Kinematics::twistObjectives |
| A | TwistAccelFactor | Dynamics::aFactors |
| W | WrenchFactor | Dynamics::wrenchBalanceFactors |
| E | WrenchEquivalenceFactor | Mechanics::wrenchEquivalenceFactors |
| τ | TorqueFactor | Mechanics::torqueFactors |

The exporter uses `ConstVarGraph` to substitute 18 known blocks. Every
remaining equation is linear in the unknowns. Four twist derivatives and
six wrenches have six components each, and the three torques are scalars.
The 63 independent scalar equalities fix all 63 components.

The reference stacks the linear constraints `Aᵢx = bᵢ` in graph order.
Evaluating each constraint at zero gives the constant term `−bᵢ` and the
unscaled Jacobian blocks of `Aᵢ`. Eigen’s column-pivoted Householder QR solves
the square system independently of the RNEA ordering. The exporter requires
rank 63 and checks that the infinity norm of `Ax − b` is at most 1e-10.
It also checks every component of the 31 original constraints to a tolerance
of 1e-9 in physical units.

[The browser walkthrough](src/elimination.js) builds each assignment from
the remaining factor scopes, then evaluates the completed DAG in reverse
elimination order. It reads the saved values only for comparison.
The browser also has a separate [world-coordinate recursion](src/dynamics.js).
Its moment is about each hinge. GTDynamics uses body-coordinate twists and
wrenches at the centers of mass (COM), ordered angular then linear. Gravity
acts at each COM. The fixed world force of 30 N is applied 0.22 m from the
shoulder, giving a 0.07 m lever arm from the upper arm COM. The four-second
figure eight starts at the reference phase of 3.85 s. Joint rates and
accelerations come from centered differences of closed-form IK with a
0.1 ms step. The load is off initially so that the traces show free motion.
Turn it on to reproduce the loaded opening example.

The [URDF](native/arm.urdf) expresses the presentation’s dimensions, masses
and inertias in hinge-centered frames with parallel home axes. Joint 1
rotates about +Z and joints 2 and 3 about local −Y. The tool point is
(0.257, −0.057, 0) m in the forearm frame. The fixed base inertia and
joint limits are placeholders and do not affect the inverse dynamics.
The original page generates geometry directly and does not supply a URDF.

The default arm uses independently generated tapered sweeps. A local
development checkout can also show a private mesh cache in
`.cache/links.json`. The cache contains one array per link in URDF order.
Each part contains flat XYZ positions `v` in metres, triangle indices `f`
and a finish name `color`. The source presentation reserves all rights.
The local cache is ignored by Git and excluded from production builds.

## Reproduce the native results

From the repository root, with GTDynamics dependencies installed, run

```sh
cmake -S . -B build
cmake --build build --target rnea_export -j 4
node apps/rnea/native/record.mjs
cd apps
npm test --workspace rnea --workspace aba
npm run build
```

The exporter reads gravity magnitude, load magnitude and three triples of
joint angle, rate and acceleration from standard input. With `--forward`,
the third number of each triple is the applied torque. The recording script
writes the exact prescribed joint samples to `src/motion.json` and the
comparison torques to `src/torques.json` in case-major order. The sparse
coefficient matrix and right-hand sides are saved in `src/matrix.json`.
The script combines the torque and acceleration columns from the two
native systems, verifies their shared spatial columns and uses the zero-drive
right-hand side to recover the system before either input is bound.
It also saves the forward QR results in `../aba/src/accelerations.json`.
The recorder matches equation blocks to graph factors by their variable
scopes. Entries of magnitude at most 1e-12 are omitted from the display
matrix only. Constant coefficients are stored once, varying coefficients
per frame, and varying right-hand sides per load case and frame. Both solvers
use the same samples because numerical differentiation can amplify small
differences between JavaScript engines. The browser computes the DAG solution
and mass matrix columns locally. The static site requires no native server.

After the full workspace build, run the browser check from `apps` with
the same Playwright installation used by the shared site checks.

```sh
PLAYWRIGHT_MODULE=/absolute/path/to/playwright/index.mjs node rnea/tests/browser.mjs
```
