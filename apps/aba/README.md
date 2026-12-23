# Articulated-Body Algorithm

Run `npm run dev` from `apps` and open [ABA](http://localhost:3000/aba/#s1).
[Arm Physics](../arm-physics/README.md) introduces the shared GTDynamics
constraints. [RNEA](../rnea/README.md) solves the inverse problem.

![ABA back-substitution with torque inputs and the skipped wrenches dimmed](docs/aba.png)

## Eliminate once and evaluate with different commands

Steps 1–2 condition the equations on angles, rates, poses, twists and load.
The linear system has 63 equations and 66 scalar columns. The three motor
torques remain as root variables. The other 63 scalars are the four spatial
accelerations, six wrenches and three joint accelerations.

Steps 3–5 show how to eliminate a subtree. At each joint, substitute the
incoming wrench and the twist derivative into the torque constraint.
The joint acceleration now has a nonzero scalar pivot equal to the joint
inertia. Eliminate that acceleration and transfer the resulting reaction to
the parent. The parent balance acquires the reduced articulated inertia and
a bias that depends on downstream motor commands.

Step 6 repeats the [block elimination](src/elimination.js) from tip to base.
The matrix shows the actual row updates. Step 7 displays the complete DAG
before evaluation. Select a node to highlight its direct parents and incoming
arrows. Select it again to clear the highlight.

Step 8 skips the three incoming wrenches Fᵢ and the three reactions Rᵢ.
They have no outgoing arrows in the completed DAG. The seven remaining
assignments give the base, joint and link accelerations. Edit any motor torque
to reuse the DAG at the same time sample. **Restore** returns to the preset.
Changing the sample, changing Drive or leaving this lesson clears the edits.

Step 9 compares the preset commands with direct QR. Drive uses the unloaded
inverse dynamics torques with gravity on. Turning Drive off sets all three
torques to zero. The motion slider selects instantaneous positions and rates.
The app does not integrate the resulting accelerations into a new trajectory.

## Verification

The [recorder](../rnea/native/record.mjs) runs the [C++ solver](../rnea/native/export.cpp)
with `--forward` for both drive settings, four gravity/load settings and 241
time samples. See [the build instructions](../rnea/README.md#reproduce-the-native-results).
Run `npm test --workspace aba` from `apps` to check every elimination prefix,
compare the 1,928 direct solves and verify arbitrary inputs by inverse dynamics.
