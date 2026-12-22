const chapters = ['The model', 'Motion factors', 'Wrench factors', 'Conditioning', 'Elimination', 'Back-substitution', 'Applications'];

// A step selects a drawing, an equation, and one group in the native graph.
function step(title, text, equation, factor, view, link = 2) {
  return { title, text, equation, factor, view, link };
}

const sections = [
  [
    { ...step('The arm’s factor graph', 'Each factor (square) imposes an equality on the variables connected to it (circles). For example, the torque factor requires the projection of the joint wrench Fᵢ onto the screw Sᵢ to equal the motor torque τᵢ.', 'torque', 'torque', 'path', 0), phase: 'physics' },
    { ...step('Prescribed joint variables', 'For given angles q, rates q̇ and load, prescribing the accelerations q̈ determines the motor torques τ. The gray squares show these prescribed values. In forward dynamics we prescribe τ instead of q̈.', 'choices', 'torque', 'path', 0), phase: 'model' },
    step('Link coordinates', 'We attach a frame to each link at its center of mass (COM). The pose Tᵢ maps a point to world coordinates by rotating it with ℛᵢ and adding the COM position cᵢ.', 'frame', 'pose', 'frame'),
    step('The joint screw', 'Let rᵢ point from the hinge to the COM. For a unit rotation rate about the axis zᵢ, the COM velocity is zᵢ × rᵢ. These angular and linear velocities form the screw Sᵢ.', 'screw', 'pose', 'screw'),
    step('The pose constraint', 'The transform Mᵢ gives the child pose relative to its parent at zero joint angle. Composing Mᵢ with the rotation about Sᵢ gives the relative pose that the factor requires at angle qᵢ.', 'pose', 'pose', 'frames'),
    step('The twist transform', 'The parent and child twists refer to different points and axes. The transform Xᵢ expresses the parent’s motion at the child COM in child coordinates, so the two contributions can be added.', 'adjoint', 'twist', 'frames'),
  ],
  [
    step('Motion due to the parent', 'The parent twist Vₚ contains angular velocity ωₚ and COM velocity vₚ in parent coordinates. If the joint is locked, the child’s entire twist is XᵢVₚ.', 'carry', 'twist', 'carry'),
    step('Relative motion at the joint', 'As the joint turns at rate q̇ᵢ, the child acquires an additional twist Sᵢq̇ᵢ relative to its parent. The arrows show the angular and linear parts of this term.', 'relative', 'twist', 'relative'),
    step('The twist constraint', 'Adding the two twists gives the angular velocity ωᵢ (gold) and COM velocity (blue) of the child. The COM velocity has coordinates ċᵢ in the world frame and vᵢ in the link frame.', 'velocity', 'twist', 'velocity'),
    step('The twist derivative', 'The lower half of Aᵢ is the derivative of vᵢ in rotating coordinates. The cross product accounts for rotation of the axes when we compute the world acceleration of the COM.', 'derivative', 'acceleration', 'velocity'),
    step('The velocity bracket', 'Since Xᵢ varies with joint angle, differentiating XᵢVₚ introduces a Lie bracket. We compute it by applying the matrix below to the relative twist Sᵢq̇ᵢ, where [a]× b means a × b.', 'bracket', 'acceleration', 'velocity'),
    step('The acceleration constraint', 'Differentiating the twist constraint gives the equation for Aᵢ. The arrows show the contribution Sᵢq̈ᵢ, which can be nonzero even when the joint rate and the velocity bracket vanish.', 'acceleration', 'acceleration', 'joint-acceleration'),
  ],
  [
    step('The inertial wrench', 'The wrench Dᵢ required by the motion is the rate of change of momentum GᵢVᵢ. The second term accounts for expressing momentum in the moving link frame.', 'inertia', 'balance', 'velocity'),
    step('Link wrench balance', 'The joint wrench Fᵢ, reaction Rᵢ₊₁, gravity and applied load must sum to Dᵢ. Only link 2 has an applied load variable, and the free tip has no child reaction.', 'balance', 'balance', 'gravity'),
    step('The reaction at a joint', 'The child wrench Fᵢ and parent reaction Rᵢ cancel when expressed at the same point in the same frame. We use Xᵢᵀ to transform Fᵢ because the power must be independent of the frame.', 'pair', 'equivalence', 'frames'),
    step('Motor torque', 'Projecting the child wrench Fᵢ onto the joint screw Sᵢ gives the moment about the hinge axis. The linear part of Sᵢ accounts for the offset between the hinge and the COM.', 'torque', 'torque', 'screw'),
  ],
  [
    { ...step('Inverse dynamics inputs', 'We seek the motor torques for prescribed joint accelerations u. The known set K includes the joint angles and rates, the poses and twists computed by forward kinematics, and the applied wrench Fₑ.', 'known', 'twist', 'path', 0), phase: 'known' },
    { ...step('Linear constraints', 'Substituting K leaves 63 linear equations for 63 unknowns x. The last three columns multiply the input accelerations u, so changing u changes the right-hand side b − Bu of the system for x.', 'conditioned', 'acceleration', 'path', 0), phase: 'conditioned' },
  ],
  [
    { ...step('RNEA elimination order', 'We eliminate torques first, then wrench pairs, then twist derivatives. In this order each variable occurs in just one remaining factor, so we can record its equation as an assignment without updating other rows.', 'ordering', 'torque', 'path', 0), phase: 'build' },
    { ...step('Dependencies in the DAG', 'The 13 assignments form a directed acyclic graph (DAG). In the reordered matrix, each nonzero block to the right of a pivot corresponds to an arrow into the variable determined by that row.', 'dag', 'acceleration', 'path', 0), phase: 'ready' },
  ],
  [
    { ...step('Back-substitution', 'Evaluating the assignments in reverse order gives the twist derivatives from base to tip. The return pass computes the joint wrenches, whose projections onto the joint screws give the motor torques.', 'evaluation', 'acceleration', 'path', 0), phase: 'run' },
    { ...step('Motor torques and direct QR', 'The table compares each torque with the result of solving the original 63 × 63 system by QR factorization. Changing gravity or the applied load changes the required torques for the same motion.', 'torque', 'torque', 'path', 0), phase: 'solved' },
  ],
  [
    step('Motion along the tool path', 'The tool traces a figure eight in four seconds. Inverse kinematics gives the elbow-up joint angles along the path, and centered differences approximate the joint rates and accelerations used by RNEA.', 'path', 'pose', 'path', 0),
    step('Contributions to motor torque', 'At a fixed configuration, separate evaluations of RNEA isolate the contributions of inertia, velocity, gravity and the applied load. Each row of the table gives their sum for one motor.', 'terms', 'balance', 'terms', 0),
    step('Columns of the mass matrix', 'With joint rates, gravity and load set to zero, the torque equation reduces to τ = Bq̈. Giving joint j unit acceleration while holding the others at zero therefore yields column j of B.', 'mass', 'acceleration', 'mass', 0),
    step('Joint accelerations', 'Evaluating RNEA at zero joint acceleration gives the torque due to velocity, gravity and load. Subtracting this from the motor torque leaves the linear system for q̈ shown below.', 'direct', 'torque', 'terms', 0),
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
    text: 'The child pose Tᵢ must equal the parent pose Tₚ composed with the relative transform at joint angle qᵢ. The home transform Mᵢ and joint screw Sᵢ are fixed by the arm geometry.',
  },
  twist: {
    name: 'TwistFactor', call: 'kin.twistObjectives(slice, robot)', keys: ['Vₚ', 'qᵢ', 'q̇ᵢ', 'Vᵢ'],
    text: 'The child twist Vᵢ equals the sum of the parent and joint twists in child coordinates. The joint angle determines the transform Xᵢ.',
  },
  acceleration: {
    name: 'TwistAccelFactor', call: 'dyn.aFactors(slice, robot)', keys: ['Aₚ', 'qᵢ', 'q̇ᵢ', 'q̈ᵢ', 'Vᵢ', 'Aᵢ'],
    text: 'Differentiating the twist constraint relates Aᵢ to the parent twist derivative Aₚ and the joint acceleration q̈ᵢ. The bracket accounts for the moving frame.',
  },
  balance: {
    name: 'WrenchFactor', call: 'dyn.wrenchBalanceFactors(slice, robot, loads)', keys: ['Tᵢ', 'Vᵢ', 'Aᵢ', 'Fᵢ', 'Rᵢ₊₁', 'Fₑ'],
    text: 'The wrenches acting on the link must sum to the inertial wrench Dᵢ. Only link 2 has an applied load Fₑ, and the tip has no child reaction.',
  },
  equivalence: {
    name: 'WrenchEquivalenceFactor', call: 'mech.wrenchEquivalenceFactors(slice, robot)', keys: ['Rᵢ', 'qᵢ', 'Fᵢ'],
    text: 'The reaction Rᵢ is equal and opposite to the child wrench Fᵢ once both are expressed at the parent’s center of mass in parent coordinates.',
  },
  torque: {
    name: 'TorqueFactor', call: 'mech.torqueFactors(slice, robot)', keys: ['Fᵢ', 'τᵢ'],
    text: 'Since we neglect rotor inertia, the motor torque τᵢ equals the moment of Fᵢ about the hinge axis. The joint screw Sᵢ is fixed in the child frame.',
  },
};
