const chapters = ['The model', 'Motion factors', 'Wrench factors', 'Conditioning', 'Elimination', 'Evaluate DAG', 'Applications'];

// A step selects a drawing, an equation, and one group in the native graph.
function step(title, text, equation, factor, view, link = 2) {
  return { title, text, equation, factor, view, link };
}

const sections = [
  [
    { ...step('One graph for the whole arm', 'Each square represents a factor. The circles connected to it are the variables in its equation. All 18 residuals must vanish. Select a square to inspect its equation.', 'physics', 'balance', 'path', 0), phase: 'physics' },
    { ...step('What do we prescribe?', 'Given joint angles q, rates q̇ and the load, we can prescribe accelerations q̈ to find torques τ, or vice versa. The gray squares show the first choice.', 'choices', 'torque', 'path', 0), phase: 'model' },
    step('Define the link pose', 'The pose factor relates two link frames. Each frame has its origin at the link’s center of mass (COM). The pose Tᵢ maps local points to world coordinates using rotation ℛᵢ and COM position cᵢ.', 'frame', 'pose', 'frame'),
    step('Describe the hinge motion', 'How does the joint angle change the pose? The screw Sᵢ gives the motion per unit joint rate. Its upper half is the hinge axis zᵢ. Its lower half accounts for the offset rᵢ from hinge to COM.', 'screw', 'pose', 'screw'),
    step('Relate the two poses', 'At zero joint angle, Mᵢ gives the child pose relative to its parent. Applying the joint rotation gives the pose Tᵢ that the factor requires for parent pose Tₚ and angle qᵢ.', 'poe', 'pose', 'frames'),
    step('Change the reference frame', 'To compare velocities, the twist factor needs both in the same frame. The relative pose determines Xᵢ, which shifts the reference point from the parent COM to the child COM and rotates the axes.', 'adjoint', 'twist', 'frames'),
  ],
  [
    step('Carry the parent’s motion', 'The parent twist Vₚ stacks angular velocity ωₚ and COM velocity vₚ in parent coordinates. The first term in the twist factor gives the motion the child inherits even with its joint locked.', 'carry', 'twist', 'carry'),
    step('Add the joint’s motion', 'The second term gives the child’s motion relative to its parent. Multiply the joint screw Sᵢ by the joint rate q̇ᵢ to obtain the angular and linear velocities shown here.', 'relative', 'twist', 'relative'),
    step('Constrain the child twist', 'The twist factor requires Vᵢ to equal the sum of both contributions. Gold shows angular velocity ωᵢ. Blue shows COM velocity, with world components ċᵢ and link-frame components vᵢ.', 'velocity', 'twist', 'velocity'),
    step('Differentiate the twist', 'The lower half of the twist derivative Aᵢ measures how vᵢ changes in rotating axes. For world COM acceleration, add the rotation term and express the result in world axes.', 'derivative', 'acceleration', 'velocity'),
    step('Account for the moving frame', 'Differentiating XᵢVₚ introduces a Lie bracket because Xᵢ changes with the joint angle. The matrix below acts on the relative twist. Each block [a]× maps b to a × b.', 'bracket', 'acceleration', 'velocity'),
    step('Constrain the twist derivative', 'The acceleration factor combines the parent contribution, joint acceleration and Lie bracket. The arrows show the joint term Sᵢq̈ᵢ. When the joint rate is zero, the bracket vanishes.', 'acceleration', 'acceleration', 'joint-acceleration'),
  ],
  [
    step('Find the required wrench', 'The wrench factor balances moments and forces about the COM. Spatial inertia Gᵢ maps twist to momentum. Differentiating that momentum in the moving frame gives the required wrench Dᵢ, with moment above force.', 'inertia', 'balance', 'velocity'),
    step('Balance the link', 'The incoming wrench Fᵢ, child reaction Rᵢ₊₁, gravity and applied load must sum to Dᵢ. The tip has no child reaction. Toggle the 30 N load to see where it acts on link 2.', 'balance', 'balance', 'gravity'),
    step('Pair action and reaction', 'At joint i, Fᵢ acts on the child and Rᵢ on the parent. The factor uses Xᵢᵀ to express both at the parent COM. They must cancel. The transpose preserves power.', 'pair', 'equivalence', 'frames'),
    step('Project onto the joint screw', 'The torque factor equates motor torque τᵢ with the projection of Fᵢ onto Sᵢ. The screw’s linear part accounts for the moment of the force about the hinge.', 'torque', 'torque', 'screw'),
  ],
  [
    { ...step('Choose the inputs', 'Which torques produce the prescribed joint accelerations? Forward kinematics gives the poses T and twists V from joint angles and rates. These quantities and the load Fₑ form the known set K. The accelerations remain inputs in purple.', 'known', 'twist', 'path', 0), phase: 'known' },
    { ...step('Condition the graph', 'Substituting the known values leaves 63 linear equations for 63 unknowns at any input u. The last three columns multiply u. Compare Original and RNEA to see how the row and column order changes.', 'conditioned', 'acceleration', 'path', 0), phase: 'conditioned' },
  ],
  [
    { ...step('Eliminate one variable at a time', 'Eliminate torques first, then wrench pairs, then twist derivatives. At each step, only one remaining factor contains the chosen variable. Solve for it and record the assignment without evaluating it.', 'ordering', 'torque', 'path', 0), phase: 'build' },
    { ...step('Read the completed DAG', 'The 13 assignments form a directed acyclic graph (DAG). Reordering rows and columns gives a block upper triangular matrix. Each nonzero block to the right of a pivot identifies an input to that assignment.', 'dag', 'acceleration', 'path', 0), phase: 'ready' },
  ],
  [
    { ...step('Evaluate in reverse order', 'Start at the fixed base. Propagate twist derivatives to the tip, then compute wrenches back toward the base. Project each wrench onto its joint screw to obtain the motor torques.', 'evaluation', 'acceleration', 'path', 0), phase: 'run' },
    { ...step('Check the motor torques', 'Compare the torques from the DAG with a direct QR solve of the original 63 × 63 system. Change gravity or the load to see how the torques change for the same motion.', 'torque', 'torque', 'path', 0), phase: 'solved' },
  ],
  [
    step('Follow the tool path', 'The tool traces a figure eight in four seconds. Inverse kinematics gives the elbow-up joint angles. Centered differences give their rates and accelerations, which RNEA uses to compute torque.', 'path', 'pose', 'path', 0),
    step('Separate the torque contributions', 'At a fixed pose, evaluate RNEA separately for inertia, velocity effects, gravity and the applied load. The four contributions sum to the motor torque at each joint.', 'terms', 'balance', 'terms', 0),
    step('Build the mass matrix', 'Set rates, gravity and load to zero. Give only joint j unit acceleration. The torque vector gives column j of the mass matrix B in kg·m². Select a column to inspect it.', 'mass', 'acceleration', 'mass', 0),
    step('Recover joint accelerations', 'RNEA at zero acceleration gives the torque due to velocity, gravity and load. Subtract it from the applied torque and solve the mass matrix equation for joint accelerations.', 'direct', 'torque', 'terms', 0),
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
    text: 'Given the parent pose and joint angle, the pose factor predicts the child pose. The residual is the six-component pose error between this prediction and Tᵢ.',
  },
  twist: {
    name: 'TwistFactor', call: 'kin.twistObjectives(slice, robot)', keys: ['Vₚ', 'qᵢ', 'q̇ᵢ', 'Vᵢ'],
    text: 'The joint angle sets the transform Xᵢ. The factor adds the parent and joint contributions in the child frame and subtracts the child twist Vᵢ.',
  },
  acceleration: {
    name: 'TwistAccelFactor', call: 'dyn.aFactors(slice, robot)', keys: ['Aₚ', 'qᵢ', 'q̇ᵢ', 'q̈ᵢ', 'Vᵢ', 'Aᵢ'],
    text: 'The factor subtracts Aᵢ from the predicted twist derivative. The bracket accounts for the moving frame. A separate constraint fixes the base derivative A₀ at zero.',
  },
  balance: {
    name: 'WrenchFactor', call: 'dyn.wrenchBalanceFactors(slice, robot, loads)', keys: ['Tᵢ', 'Vᵢ', 'Aᵢ', 'Fᵢ', 'Rᵢ₊₁', 'Fₑ'],
    text: 'The residual is the sum of the applied wrenches minus the wrench required by the motion. Only link 2 has an external load variable. Link 3 has no child reaction.',
  },
  equivalence: {
    name: 'WrenchEquivalenceFactor', call: 'mech.wrenchEquivalenceFactors(slice, robot)', keys: ['Rᵢ', 'qᵢ', 'Fᵢ'],
    text: 'The factor transforms the child wrench into the parent frame and adds the parent reaction. The residual vanishes when the two wrenches cancel.',
  },
  torque: {
    name: 'TorqueFactor', call: 'mech.torqueFactors(slice, robot)', keys: ['Fᵢ', 'τᵢ'],
    text: 'The residual is the moment about the hinge minus the motor torque. With zero rotor inertia, only Fᵢ and τᵢ enter this factor.',
  },
};
