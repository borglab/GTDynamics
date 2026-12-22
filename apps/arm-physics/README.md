# Arm Physics and Factor Graphs

Run `npm run dev` from `apps` and open [Arm Physics](http://localhost:3000/arm-physics/#s1).

![Three-joint arm and its 18 physical factors](docs/arm-physics.png)

The 16 steps introduce a three-joint arm, twists and accelerations in moving
frames, wrench balance, action–reaction and torque projection. Select a
square to inspect the equality that the GTDynamics factor imposes on its variables.

The opening graph has 18 physical factors. The second step adds 13 unary
constraints to illustrate one choice of boundary and input values. Both
algorithms then use the same physical model.

- [RNEA](../rnea/README.md) takes joint accelerations as inputs and computes torques.
- [ABA](../aba/README.md) takes motor torques as inputs and computes joint accelerations.

The tutorials share the [arm viewer](../rnea/src/App.vue), [graph](../rnea/src/graph.js)
and [model](../rnea/native/arm.urdf). See the [RNEA notes](../rnea/README.md)
for the source presentation, geometry, native solver and verification steps.
