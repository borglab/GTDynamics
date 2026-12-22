const chapters = ['The model', 'Motion factors', 'Wrench factors', 'Conditioning', 'Elimination', 'Evaluate DAG', 'Applications'];

// A step selects a drawing, an equation, and one group in the native graph.
function step(title, text, equation, factor, view, link = 2) {
  return { title, text, equation, factor, view, link };
}

const sections = [
  [
    { ...step('One graph for the whole arm', 'Each circle is a variable. Each square enforces an equation that must hold exactly. Together the six families of GTDynamics factors describe the arm’s physics. The graph leaves the choice of inputs, outputs and computation order open.', 'physics', 'balance', 'path', 0), phase: 'physics' },
    { ...step('Which quantities do we know?', 'The same 18 physical equations support two questions. Prescribe joint accelerations to find torques with RNEA, or prescribe torques to find accelerations with ABA. The gray squares here show the inverse dynamics choice.', 'choices', 'torque', 'path', 0), phase: 'model' },
    step('Attach a frame to each link', 'The origin of frame i is the link’s center of mass (COM). Its world position is cᵢ. The rotation ℛᵢ maps vectors from link axes to world axes. Together they form the pose Tᵢ.', 'frame', 'pose', 'frame'),
    step('Find the joint screw', 'The shoulder turns about its hinge. The COM also translates because it is offset from that hinge. The screw S stacks the unit axis and the linear velocity at the COM for a unit joint rate. Here r points from hinge to COM.', 'screw', 'pose', 'screw'),
    step('Compose local poses', 'The home transform M connects parent and child COM frames at zero angle. Multiply by the exponential of the child-frame screw to get the relative pose at angle q. Repeat along the chain.', 'poe', 'pose', 'frames'),
    step('Move between frames', 'X carries the parent twist into the child frame. Its transpose takes a child wrench back to the parent. This pairing preserves power, including the moment from shifting the origin.', 'adjoint', 'equivalence', 'frames'),
  ],
  [
    step('Transport the parent twist', 'The parent twist Vₚ stacks angular velocity ωₚ and COM velocity vₚ, both expressed in the parent frame. Xᵢ shifts the reference point to the child’s COM and expresses the motion in the child frame.', 'carry', 'twist', 'carry'),
    step('Add joint motion', 'The shoulder contributes its own rotation and the corresponding COM velocity. Scale the screw by the joint rate. The two arrows show the angular and linear contributions in world axes.', 'relative', 'twist', 'relative'),
    step('Combine the velocities', 'Add the carried and relative twists in link i’s frame. The gold arrow shows angular velocity ωᵢ. The blue arrow shows COM velocity. Its world components are ċᵢ and its link-frame components are vᵢ.', 'velocity', 'twist', 'velocity'),
    step('Differentiate the twist', 'The lower half of Aᵢ is the time derivative of the COM velocity components vᵢ in the rotating link frame. To recover world COM acceleration, add the term due to rotation of the axes, then rotate the result into world coordinates.', 'derivative', 'acceleration', 'velocity'),
    step('Account for the moving frame', 'As the joint turns, Xᵢ changes. Differentiating the transported twist gives a Lie bracket. The matrix below uses both parts of Vᵢ to compute it. Each block [a]× maps a vector b to a × b.', 'bracket', 'acceleration', 'velocity'),
    step('Relate the accelerations', 'The factor ties the child derivative to the transported parent derivative, the joint acceleration and a velocity bracket. The arrows show only the prescribed joint contribution S q̈. The bracket vanishes at zero joint rate.', 'acceleration', 'acceleration', 'joint-acceleration'),
  ],
  [
    step('Compute the inertial wrench', 'Spatial inertia G converts the twist to momentum. Differentiate momentum in the moving frame to find the wrench D required by the motion. The upper three entries are moment, the lower three are force.', 'inertia', 'balance', 'velocity'),
    step('Balance a single link', 'The incoming joint wrench, the reaction Rᵢ₊₁ from the next joint, gravity and any applied load must sum to D. At the tip R₄ is zero. Switch on the 30 N load to see where the push acts on link 2. Both algorithms use this same balance equation.', 'balance', 'balance', 'gravity'),
    step('Connect the two wrenches', 'At joint i, the child feels Fᵢ and the parent feels the reaction Rᵢ. Their COM frames differ. Express the wrenches at the same point and in the same axes and they sum to zero.', 'r-equivalence', 'equivalence', 'frames'),
    step('Project onto the joint', 'Only the component that does work along the allowed motion reaches the motor. At the hinge this is the axial moment. In the COM frame the linear part of S also picks up the force lever arm.', 'torque', 'torque', 'screw'),
  ],
  [
    { ...step('Choose the known variables', 'Fix joint angles, rates and the load. Kinematics gives the four poses and four twists. Substitute these 15 blue variables. Keep the three purple joint accelerations as inputs to the algorithm. Each link’s twist derivative A remains unknown.', 'known', 'twist', 'path', 0), phase: 'known' },
    { ...step('Condition the graph', 'For any joint accelerations u, we have 63 linear equations for 63 unknowns. The three purple columns multiply u. They stay on the right as we move each teal pivot onto the diagonal. Compare Original and RNEA to see the same equations in two orders.', 'conditioned', 'acceleration', 'path', 0), phase: 'conditioned' },
  ],
  [
    { ...step('Eliminate one variable at a time', 'Eliminate torques, then wrench pairs, then accelerations. At each step the chosen variable occurs in just one remaining equation. Move that row and column together onto the diagonal. Watch the zeros accumulate below each pivot.', 'ordering', 'torque', 'path', 0), phase: 'build' },
    { ...step('The complete DAG', 'Permuting rows with P and columns with Q makes the matrix block upper triangular. Each nonzero block to the right of a pivot gives an arrow in the DAG. The purple roots supply joint accelerations. All 13 assignments are ready. Evaluation starts with A₀.', 'dag', 'acceleration', 'path', 0), phase: 'ready' },
  ],
  [
    { ...step('Evaluate in reverse order', 'Back-substitute from the bottom row up. First propagate accelerations to the tip. Then bring wrenches back to the base and project them onto the joint screws. Switch to Robot to see the vectors on the arm.', 'evaluation', 'acceleration', 'path', 0), phase: 'run' },
    { ...step('Check the motor torques', 'Compare the DAG with an independent direct solve of the original 63 × 63 system. Eigen’s column-pivoted QR verifies full rank and chooses its own pivots. Change the load or gravity to see the torques change while the matrix structure stays fixed.', 'torque', 'torque', 'path', 0), phase: 'solved' },
  ],
  [
    step('Follow the tool path', 'The gripper traces a figure eight in four seconds. Inverse kinematics picks the elbow-up branch. Centered differences of the joint angles give rates and accelerations. Scrub through one cycle to compare the motors.', 'path', 'pose', 'path', 0),
    step('Separate the torques', 'At fixed configuration, evaluate the recursion with one input at a time. Inertia, velocity effects, gravity and the applied load add up to the motor torque. The table uses N·m.', 'terms', 'balance', 'terms', 0),
    step('Build the mass matrix', 'Set rates, gravity and applied load to zero. Give joint j unit acceleration and leave the others at zero. The resulting torque vector is column j of the mass matrix, in kg·m². Select a column to inspect it.', 'mass', 'acceleration', 'mass', 0),
    step('Recover acceleration', 'With zero acceleration and no applied load, RNEA returns velocity bias plus gravity. Zero the rates too to isolate gravity. Subtract these terms and the load torque from the motor torque, then solve for acceleration.', 'direct', 'torque', 'terms', 0),
  ],
];
export function tutorial(names, groups) {
  return { chapters: names, sections: groups,
    steps: groups.flatMap((part, chapter) => part.map(item => ({ ...item, chapter }))) };
}
export const physics = tutorial(chapters.slice(0, 3), sections.slice(0, 3));
export const inverse = tutorial(chapters.slice(3), sections.slice(3));

export const factors = {
  pose: {
    name: 'PoseFactor', call: 'kin.graph(slice, robot)', keys: ['Tₚ', 'qᵢ', 'Tᵢ'],
    text: 'Kinematics connects two COM poses through the joint angle. The base pose and each prescribed joint angle are fixed by exact equalities.',
  },
  twist: {
    name: 'TwistFactor', call: 'kin.twistObjectives(slice, robot)', keys: ['Vₚ', 'qᵢ', 'q̇ᵢ', 'Vᵢ'],
    text: 'The factor compares the child twist with the transported parent twist plus joint motion. A fixed base twist and the prescribed joint rates determine the chain.',
  },
  acceleration: {
    name: 'TwistAccelFactor', call: 'dyn.aFactors(slice, robot)', keys: ['Aₚ', 'qᵢ', 'q̇ᵢ', 'q̈ᵢ', 'Vᵢ', 'Aᵢ'],
    text: 'Dynamics fixes the base acceleration at zero and adds one six-component residual per joint. Each residual subtracts the child derivative from the predicted derivative.',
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
