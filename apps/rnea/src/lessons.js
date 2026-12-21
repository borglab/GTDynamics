export const chapters = ['The model', 'Motion factors', 'Wrench factors', 'Conditioning', 'Elimination', 'Evaluate DAG', 'Applications'];

// A step selects a drawing, an equation, and one group in the native graph.
function step(title, text, equation, factor, view, link = 2) {
  return { title, text, equation, factor, view, link };
}

export const sections = [
  [
    { ...step('One graph for the whole arm', 'Each circle is a variable. Each square enforces an equation that must hold exactly. Together the six families of GTDynamics factors describe the arm’s physics. The graph leaves the choice of inputs, outputs and computation order open.', 'physics', 'balance', 'path', 0), phase: 'physics' },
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
    { ...step('Choose the known variables', 'Prescribe joint angles, rates and accelerations and the load on link 2. Forward kinematics supplies four poses and four twists. Conditioning means substituting these 18 known blocks, shaded blue, into every equation. Each link’s twist derivative A remains unknown.', 'known', 'twist', 'path', 0), phase: 'known' },
    { ...step('Condition the graph', 'Every remaining factor is a linear equality constraint. Four twist derivatives and six wrenches each have six components, plus three scalar torques. That gives 63 equations for 63 unknowns, with no cost function. The small square fixes A₀ at zero.', 'conditioned', 'acceleration', 'path', 0), phase: 'conditioned' },
  ],
  [
    { ...step('Eliminate one variable at a time', 'Eliminate torques first, then wrench pairs, then accelerations. Each chosen variable appears in just one remaining constraint. Rearrange that equation to isolate the variable. Store the resulting assignment and its input dependencies for later evaluation.', 'ordering', 'torque', 'path', 0), phase: 'build' },
    { ...step('The complete DAG', 'The 13 assignments form a directed acyclic graph (DAG). Each arrow runs from an input to a variable that uses it. The graph records how to compute every value. A₀ needs no inputs, and the torques will be evaluated last.', 'dag', 'acceleration', 'path', 0), phase: 'ready' },
  ],
  [
    { ...step('Evaluate in reverse order', 'Back-substitute through the completed DAG. Start at the base and propagate accelerations to the tip. Then bring wrenches back to the base and project each child wrench onto its joint screw. This is RNEA.', 'evaluation', 'acceleration', 'path', 0), phase: 'run' },
    { ...step('Check the motor torques', 'Compare the browser’s DAG with GTDynamics’ C++ constraint manifold solver. Both solve the same 63 linear equalities. The feasible set is a single point. Try the 30 N push on link 2 and watch which torques change.', 'torque', 'torque', 'path', 0), phase: 'solved' },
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
