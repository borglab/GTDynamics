export const chapters = ['The model', 'Motion factors', 'Wrench factors', 'Conditioning', 'Elimination', 'Evaluate DAG', 'Applications'];

// A step selects a drawing, an equation, and one group in the native graph.
function step(title, text, equation, factor, view, link = 2) {
  return { title, text, equation, factor, view, link };
}

export const sections = [
  [
    { ...step('One graph for the whole arm', 'Each circle is a variable. Each square connects quantities that must satisfy one equation. The six families of GTDynamics factors describe the physics of all three links. Nothing in these connections says which variable to compute first.', 'physics', 'balance', 'path', 0), phase: 'physics' },
    { ...step('What makes this inverse dynamics?', 'Given a desired motion and applied forces, what torques must the motors supply? The small gray squares specify data for this example. We’ll inspect the physical factors, then condition on the known quantities and derive RNEA by elimination.', 'inverse', 'torque', 'path', 0), phase: 'model' },
    step('Attach a frame to each link', 'Place the origin at the center of mass (COM). Its axes rotate with the link. The pose T maps these local coordinates into the world. Red, green and blue mark x, y and z.', 'frame', 'pose', 'frame'),
    step('Find the joint screw', 'The shoulder turns about its hinge. The COM also translates because it is offset from that hinge. The screw S stacks the unit axis and the linear velocity at the COM for a unit joint rate. Here r points from hinge to COM.', 'screw', 'pose', 'screw'),
    step('Compose local poses', 'The home transform M connects parent and child COM frames at zero angle. Multiply by the exponential of the child-frame screw to get the relative pose at angle q. Repeat along the chain.', 'poe', 'pose', 'frames'),
    step('Move between frames', 'X carries the parent twist into the child frame. Its transpose takes a child wrench back to the parent. This pairing preserves power, including the moment from shifting the origin.', 'adjoint', 'equivalence', 'frames'),
  ],
  [
    step('Transport the parent twist', 'A body twist V stacks angular velocity and COM velocity in body coordinates. Even with the shoulder locked, motion of the column carries the upper arm along. X includes the change of origin.', 'carry', 'twist', 'carry'),
    step('Add joint motion', 'The shoulder contributes its own rotation and the corresponding COM velocity. Scale the screw by the joint rate. The two arrows show the angular and linear contributions in world axes.', 'relative', 'twist', 'relative'),
    step('Combine the velocities', 'Add the carried and relative twists in the same frame. The result becomes the parent twist for the next joint. The blue arrow shows COM velocity and the gold arrow shows angular velocity.', 'velocity', 'twist', 'velocity'),
    step('Differentiate the twist', 'A is the time derivative of the components of V in the moving frame. Its linear part differs from world COM acceleration by a rotation term. The arrows show the twist whose components we differentiate.', 'derivative', 'acceleration', 'velocity'),
    step('Account for the moving frame', 'The velocity transform X changes as the joint turns. Differentiating it produces a Lie bracket. For two twists, ad takes the cross products of their angular and linear parts.', 'bracket', 'acceleration', 'velocity'),
    step('Relate the accelerations', 'The factor ties the child derivative to the transported parent derivative, the joint acceleration and a velocity bracket. The arrows show only the prescribed joint contribution S q̈. The bracket vanishes at zero joint rate.', 'acceleration', 'acceleration', 'joint-acceleration'),
  ],
  [
    step('Compute the inertial wrench', 'Spatial inertia G converts the twist to momentum. Differentiate momentum in the moving frame to find the wrench D required by the motion. The upper three entries are moment, the lower three are force.', 'inertia', 'balance', 'velocity'),
    step('Balance a single link', 'The incoming joint wrench, the reaction Rᵢ₊₁ from the next joint, gravity and any applied load must sum to D. At the tip R₄ is zero. Switch on the 30 N load to see where the push acts on link 2. We’ll recover its effect on torque when we evaluate the DAG.', 'balance', 'balance', 'gravity'),
    step('Connect the two wrenches', 'At joint i, the child feels Fᵢ and the parent feels the reaction Rᵢ. Their COM frames differ. Express the wrenches at the same point and in the same axes and they sum to zero.', 'r-equivalence', 'equivalence', 'frames'),
    step('Project onto the joint', 'Only the component that does work along the allowed motion reaches the motor. At the hinge this is the axial moment. In the COM frame the linear part of S also picks up the force lever arm.', 'torque', 'torque', 'screw'),
  ],
  [
    { ...step('Choose the known variables', 'Fix the nine joint inputs and the load on link 2. Forward kinematics gives four poses and four twists, including the fixed base. These 18 known blocks are shaded blue. The joint accelerations are given, but each link’s twist derivative A is still unknown.', 'known', 'twist', 'path', 0), phase: 'known' },
    { ...step('Condition the graph', 'Substitute the known values. Factors with no unknowns drop out. The 13 remaining factors are affine in four link accelerations, six wrenches and three torques. This Gaussian factor graph still has no arrows. The small square anchors A₀ to zero.', 'conditioned', 'acceleration', 'path', 0), phase: 'conditioned' },
  ],
  [
    { ...step('Eliminate one variable at a time', 'Start with the torques, continue through the wrenches and leave accelerations until last. At each turn the chosen variable touches just one remaining factor. Solve that equation symbolically for the variable and keep the resulting conditional.', 'ordering', 'torque', 'path', 0), phase: 'build' },
    { ...step('The complete DAG', 'Each arrow points from a parent to the variable that depends on it. All 13 conditionals now form a directed acyclic graph (DAG). A₀ has no parents. The torques were eliminated first, so they will be evaluated last. No numerical values have been computed for these 13 variables yet.', 'dag', 'acceleration', 'path', 0), phase: 'ready' },
  ],
  [
    { ...step('Evaluate in reverse order', 'Back-substitute through the completed DAG. Start at the base and propagate accelerations to the tip. Then bring wrenches back to the base and project each child wrench onto its joint screw. This is RNEA.', 'evaluation', 'acceleration', 'path', 0), phase: 'run' },
    { ...step('Check the motor torques', 'The DAG has supplied all three torques. Change the time, gravity or the load and compare with saved results from GTSAM’s C++ Gauss–Newton solver on the original 31-factor graph. A push on link 2 changes the upstream torques and leaves the elbow torque unchanged.', 'torque', 'torque', 'path', 0), phase: 'solved' },
  ],
  [
    step('Follow the tool path', 'The gripper traces a figure eight in four seconds. Inverse kinematics picks the elbow-up branch. Centered differences of the joint angles give rates and accelerations. Scrub through one cycle to compare the motors.', 'path', 'pose', 'path', 0),
    step('Separate the torques', 'At fixed configuration, evaluate the recursion with one input at a time. Inertia, velocity effects, gravity and the applied load add up to the motor torque. The table uses N·m.', 'terms', 'balance', 'terms', 0),
    step('Build the mass matrix', 'Set rates, gravity and applied load to zero. Give joint j unit acceleration and leave the others at zero. The resulting torque vector is column j of the mass matrix, in kg·m². Select a column to inspect it.', 'mass', 'acceleration', 'mass', 0),
    step('Recover acceleration', 'With zero acceleration and no applied load, RNEA returns velocity bias plus gravity. Zero the rates too to isolate gravity. Subtract these terms and the load torque from the motor torque, then solve for acceleration.', 'direct', 'torque', 'terms', 0),
  ],
];
export const steps = sections.flatMap((part, chapter) => part.map(item => ({ ...item, chapter })));

export const factors = {
  pose: {
    name: 'PoseFactor', call: 'kin.graph(slice, robot)', keys: ['Tₚ', 'qᵢ', 'Tᵢ'],
    text: 'Kinematics connects two COM poses through the joint angle. A base pose prior anchors the chain. Each prescribed angle gets its own scalar prior.',
  },
  twist: {
    name: 'TwistFactor', call: 'kin.twistObjectives(slice, robot)', keys: ['Vₚ', 'qᵢ', 'q̇ᵢ', 'Vᵢ'],
    text: 'The factor compares the child twist with the transported parent twist plus joint motion. A zero base twist and joint rate priors determine the chain.',
  },
  acceleration: {
    name: 'TwistAccelFactor', call: 'dyn.aFactors(slice, robot)', keys: ['Aₚ', 'qᵢ', 'q̇ᵢ', 'q̈ᵢ', 'Vᵢ', 'Aᵢ'],
    text: 'Dynamics adds a zero base acceleration prior and one six-component residual per joint. Each residual subtracts the child derivative from the predicted derivative.',
  },
  balance: {
    name: 'WrenchFactor', call: 'dyn.wrenchBalanceFactors(slice, robot, loads)', keys: ['Tᵢ', 'Vᵢ', 'Aᵢ', 'Fᵢ', 'Rᵢ₊₁', 'Fₑ'],
    text: 'Dynamics sums joint wrenches and gravity, then subtracts inertial demand. Only link 2 has an external wrench key. The forearm has no downstream reaction.',
  },
  equivalence: {
    name: 'WrenchEquivalenceFactor', call: 'mech.wrenchEquivalenceFactors(slice, robot)', keys: ['Rᵢ', 'qᵢ', 'Fᵢ'],
    text: 'Mechanics stores one wrench on each side of a joint. The parent reaction and the child wrench must cancel once expressed at the same point in the same frame.',
  },
  torque: {
    name: 'TorqueFactor', call: 'mech.torqueFactors(slice, robot)', keys: ['Fᵢ', 'τᵢ'],
    text: 'Mechanics projects the wrench on the child onto its screw axis and subtracts the motor torque. This example has zero rotor inertia. Each torque touches only this projection factor.',
  },
};
