export const chapters = ['Foundations', 'Forward pass', 'Backward pass', 'Three-link example', 'Equations of motion'];

// A step selects a drawing, an equation, and one group in the native graph.
function step(title, text, equation, factor, view, link = 2) {
  return { title, text, equation, factor, view, link };
}

export const sections = [
  [
    step('From motion to torque', 'What torque must each motor supply to trace the dashed path? Start with the joint angles, velocities and accelerations. Carry motion out to the gripper, then bring forces and moments back to the base.', 'inverse', 'torque', 'path', 0),
    step('Attach a frame to each link', 'Place the origin at the center of mass (COM). Its axes rotate with the link. The pose T maps these local coordinates into the world. Red, green and blue mark x, y and z.', 'frame', 'pose', 'frame'),
    step('Find the joint screw', 'The shoulder turns about its hinge. The COM also translates because it is offset from that hinge. The screw S stacks the unit axis and the linear velocity at the COM for a unit joint rate. Here r points from hinge to COM.', 'screw', 'pose', 'screw'),
    step('Compose local poses', 'The home transform M connects parent and child COM frames at zero angle. Multiply by the exponential of the child-frame screw to get the relative pose at angle q. Repeat along the chain.', 'poe', 'pose', 'frames'),
    step('Move between frames', 'X carries the parent twist into the child frame. Its transpose takes a child wrench back to the parent. This pairing preserves power, including the moment from shifting the origin.', 'adjoint', 'equivalence', 'frames'),
  ],
  [
    step('Transport the parent twist', 'A body twist V stacks angular velocity and COM velocity in body coordinates. Even with the shoulder locked, motion of the column carries the upper arm along. X includes the change of origin.', 'carry', 'twist', 'carry'),
    step('Add joint motion', 'The shoulder contributes its own rotation and the corresponding COM velocity. Scale the screw by the joint rate. The two arrows show the angular and linear contributions in world axes.', 'relative', 'twist', 'relative'),
    step('Combine the velocities', 'Add the carried and relative twists in the same frame. The result becomes the parent twist for the next joint. The blue arrow shows COM velocity and the gold arrow shows angular velocity.', 'velocity', 'twist', 'velocity'),
    step('Differentiate the twist', 'A is the time derivative of the components of V in the moving frame. Its linear part differs from world COM acceleration by a rotation term. The blue vector shows physical COM acceleration.', 'derivative', 'acceleration', 'acceleration'),
    step('Account for the moving frame', 'The velocity transform X changes as the joint turns. Differentiating it produces a Lie bracket. For two twists, ad takes the cross products of their angular and linear parts.', 'bracket', 'acceleration', 'velocity'),
    step('Propagate acceleration', 'Carry the parent derivative, add the prescribed joint acceleration and include the bracket. The bracket vanishes when the relative joint rate is zero, even if the parent moves.', 'acceleration', 'acceleration', 'acceleration'),
  ],
  [
    step('Compute the inertial wrench', 'Spatial inertia G converts the twist to momentum. Differentiate momentum in the moving frame to find the wrench D required by the motion. The upper three entries are moment, the lower three are force.', 'inertia', 'balance', 'inertia'),
    step('Balance a single link', 'The incoming joint wrench, the reaction from the child, gravity and any applied load must sum to D. Switch on the 30 N load to see how an oblique push on link 2 changes the shoulder torque.', 'balance', 'balance', 'force'),
    step('Pass the wrench upstream', 'The forearm feels F from its parent. The parent feels the opposite wrench about its own COM. Move that reaction to the other side of the balance equation to recover the plus sign in the backward recursion.', 'wrench', 'equivalence', 'reaction'),
    step('Project onto the joint', 'Only the component that does work along the allowed motion reaches the motor. At the hinge this is the axial moment. In the COM frame the linear part of S also picks up the force lever arm.', 'torque', 'torque', 'torque'),
  ],
  [
    step('Initialize the fixed base', 'The base has zero velocity and acceleration. We apply gravity as a force at each COM. An equivalent RNEA convention starts the base at −g and omits explicit gravity wrenches. Use only one convention.', 'base', 'acceleration', 'gravity', 0),
    ...[1, 2, 3].map((i) => step(['Turn the column', 'Lift the upper arm', 'Move the forearm'][i-1],
      ['Joint 1 rotates about world z. Its offset COM traces a small circle about the axis. Its rotation will move the next two links.',
        'Joint 2 carries the yaw of the column and adds shoulder pitch. The offset to the upper arm COM turns both rotations into linear motion.',
        'Joint 3 inherits both upstream rotations. Add elbow motion to finish the forward pass. We now know all three inertial wrenches.'][i-1],
      'forward', 'acceleration', 'forward', i)),
    ...[3, 2, 1].map((i) => step(['Return to the base', 'Include the elbow reaction', 'Start at the gripper'][i-1],
      ['The column receives the entire downstream wrench. Project onto the vertical axis to get yaw torque. The sideways component of the applied force changes this torque.',
        'Shift the forearm wrench to the upper arm COM. Add local inertial demand and subtract gravity and the applied wrench. A push on this link leaves the distal elbow torque unchanged.',
        'The gripper is unloaded, so the distal wrench is zero. The elbow supplies the forearm’s inertial demand minus its gravity wrench. Project that wrench onto joint 3.'][i-1],
      'backward', i === 2 ? 'balance' : 'torque', 'backward', i)),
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
    name: 'WrenchFactor', call: 'dyn.wrenchBalanceFactors(slice, robot, loads)', keys: ['Tᵢ', 'Vᵢ', 'Aᵢ', 'Fᵢ', 'Fᵣ', 'Fₑ'],
    text: 'Dynamics sums joint wrenches and gravity, then subtracts inertial demand. Only link 2 has an external wrench key. The forearm has no downstream reaction.',
  },
  equivalence: {
    name: 'WrenchEquivalenceFactor', call: 'mech.wrenchEquivalenceFactors(slice, robot)', keys: ['Fᵣ', 'qᵢ', 'Fᵢ'],
    text: 'Mechanics stores one wrench on each side of a joint. The parent reaction and the child wrench must cancel once expressed at the same point in the same frame.',
  },
  torque: {
    name: 'TorqueFactor', call: 'mech.torqueFactors(slice, robot)', keys: ['Fᵢ', 'τᵢ'],
    text: 'Mechanics projects the wrench on the child onto its screw axis and subtracts the motor torque. This example has zero rotor inertia. The graph solves all three torques together.',
  },
};
