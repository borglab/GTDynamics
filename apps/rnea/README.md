# Recursive Newton–Euler in GTDynamics

This English, interactive companion to Prof. Marco Gabiccini’s
[RNEA passo per passo](https://marcogabiccini.github.io/RobotMechanicsLab/presentazione_RNEA.html#s1)
uses the presentation’s three-revolute-joint example, trajectory and load.
The original credits Eugeniu Grabovic and Marco Gabiccini © 2026.

## Run the lesson

From `apps`, use Node 22 or newer and run the following commands.

```sh
npm ci
npm run dev --workspace rnea
```

Open <http://127.0.0.1:3011/#s1> or use the [shared launcher](../README.md)
and select RNEA. Direct URLs support `#s1` through `#s26`. Arrow keys step
through the explanation. M starts or pauses the prescribed motion. Keys 1–3
change playback speed without changing the dynamics. Drag the arm view to
orbit and scroll to zoom.

Select a labeled square to inspect the variables, residual and GTDynamics
builder call. **All 31 factors** opens the complete one-slice graph.

## From the model to the algorithm

- Steps 1–16 introduce the 18 physical factors, the prescribed values and frame conventions.
- Steps 17–18 fix the joint inputs, poses, twists and applied load. The remaining
  graph contains 13 linear equality constraints over 13 variable blocks.
- Step 19 eliminates the three motor torques, the paired reaction and incoming
  wrenches from base to tip, then the twist derivatives from tip to base.
  Each variable touches one remaining square with an invertible frontal block.
  Rearranging that equation gives a deterministic assignment and leaves no constraint on its inputs.
- Step 20 shows the complete directed acyclic graph before evaluation.
- Steps 21–22 evaluate the assignments in reverse order and compare the
  torques against the C++ constraint manifold solution. Steps 23–26 explore applications.

In steps 19 and 21, **Play steps** animates one phase and stops at its end.
The variable buttons and arrow keys let you inspect individual operations.
The separate motion controls change the prescribed sample.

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

The saved comparison comes from `ConstraintManifold`. GTSAM’s
`NonlinearEqualityConstraints::FromCostGraph` wraps each residual as an
equality. There is no objective on the arm. The initial projection recovers
the unique feasible point, leaving no tangent coordinates to optimize.
The default retractor uses Levenberg–Marquardt internally to reduce constraint
violations. The exporter checks the unscaled residuals of all 31 original
equations and cross-checks all 13 solution blocks by ordered QR elimination.
GTSAM’s Gaussian factor and Bayes net classes provide the linear algebra
for that check. No probability distribution is assumed.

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
npm test --workspace rnea
npm run build --workspace rnea
```

The exporter reads gravity magnitude, load magnitude and three triples of
joint angle, rate and acceleration from standard input. The recording script
writes the exact prescribed joint samples to `src/motion.json` and the
comparison torques to `src/torques.json` in case-major order. Both solvers
use the same samples because numerical differentiation can amplify small
differences between JavaScript engines. The browser computes the DAG solution
and mass matrix columns locally. The static site requires no native server.

After the full workspace build, run the browser check from `apps` with
the same Playwright installation used by the shared site checks.

```sh
PLAYWRIGHT_MODULE=/absolute/path/to/playwright/index.mjs node rnea/tests/browser.mjs
```
