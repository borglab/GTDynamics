import { tutorial } from '../../rnea/src/lessons.js';
import reference from './accelerations.json' with { type: 'json' };
import { condition, order, pivotRows } from './graph.js';

export { order, reference };
export { eliminate, evaluate, matrixData } from './elimination.js';
const model = condition();
export const pivots = order.map((key, j) => ({
  key, factor: model.factors.find(f => f.id === pivotRows[j]),
}));

const step = (phase, title, text, equation, factor = 'acceleration') =>
  ({ phase, title, text, equation, factor, view: 'path', link: 0 });

export const lessons = tutorial(['Conditioning', 'Articulated inertia', 'Elimination', 'Evaluate DAG'], [
  [
    step('known', 'From torques to accelerations', 'Fix the angles, rates, poses, twists and load in blue. Keep the motor torques as inputs in purple. Drive replays the RNEA torques for gravity on and no load. Turn it off to apply zero torque.', 'aba-known', 'torque'),
    step('conditioned', 'Why reordering falls short', 'The 63 linear equations now include joint accelerations among the unknowns x. Each torque equation initially has zero coefficient for its joint acceleration. We need to substitute other equations to obtain that pivot.', 'aba-system', 'torque'),
  ],
  [
    step('inertia', 'Combine the downstream links', 'The incoming wrench Fᵢ depends on the twist derivative Aᵢ through the articulated inertia Iᵢᴬ. At the tip this is just the link inertia G₃. The bias wrench pᵢᴬ includes velocity effects, gravity and loads.', 'aba-inertia', 'balance'),
    step('pivot', 'Find the joint inertia', 'Substitute the wrench and twist derivative into the torque equation. The coefficient dᵢ of joint acceleration is the inertia about the joint screw Sᵢ. The effective torque τ̃ᵢ accounts for the bias wrench.', 'aba-pivot', 'torque'),
    step('transfer', 'Pass inertia to the parent', 'Substitute the joint acceleration into the reaction Rᵢ. The rank-one correction to inertia accounts for the joint’s freedom to accelerate. The parent’s balance now includes this reduced inertia and its bias.', 'aba-reduce', 'equivalence'),
  ],
  [
    step('build', 'Eliminate from tip to base', 'At each joint, solve in turn for the wrench Fᵢ, twist derivative Aᵢ, joint acceleration q̈ᵢ and reaction Rᵢ. Record each assignment and substitute it into the remaining equations. Keep the torque columns last.', 'aba-order', 'balance'),
    step('ready', 'Read the completed DAG', 'The 13 assignments form a directed acyclic graph (DAG) rooted at the torque inputs and fixed base. No acceleration depends on the six dimmed wrench assignments, so we can skip them during evaluation.', 'aba-rule'),
  ],
  [
    step('run', 'Back-substitute toward the tip', 'Starting at the fixed base, compute each joint acceleration and then the child’s twist derivative. These seven assignments give all accelerations. Edit a torque to evaluate the same graph with a new input.', 'aba-evaluate'),
    step('solved', 'Check the accelerations', 'Compare the DAG with a direct QR solve. With Drive and Gravity on and no load, ABA recovers the joint accelerations used by RNEA. Changing a torque changes the instantaneous acceleration at the same angles and rates.', 'aba-system'),
  ],
]);

export function explain({ key, factor }, running) {
  const i = factor.i, p = i - 1;
  if (key === 'A0') return ['base', running
    ? 'The fixed base gives A₀ = 0. Joint 1 uses this value in the next assignment.'
    : 'The last constraint fixes A₀ at zero. All 13 assignments are now ready for back-substitution.'];
  switch (key[0]) {
    case 'F': return ['aba-inertia',
      'Solve the balance of link ' + i + ' for its incoming wrench. Substitute it into the torque and reaction equations. ' +
      (i === 3 ? 'At the tip, only the forearm contributes inertia.' : 'This balance includes the downstream links through their articulated inertia and bias.')];
    case 'A': return ['aba-motion', running
      ? 'Transport the twist derivative from link ' + p + ' to link ' + i + '. Add the velocity bracket and the contribution from the joint acceleration we just computed.'
      : 'Substitute the twist derivative into the torque and reaction equations. The torque equation now has a nonzero coefficient dᵢ for joint acceleration.'];
    case 'a': return ['aba-rule', running
      ? 'Use the known parent twist derivative to compute the acceleration of joint ' + i + '. ' +
        ['The effective torque τ̃₁ includes τ₂ and τ₃ through the bias wrench, so all three commands enter this assignment.',
         'The bias wrench carries the effect of τ₃ into τ̃₂. Both τ₂ and τ₃ enter this assignment directly.',
         'At the tip, τ₃ is the only direct torque input. The other torques affect this joint through the parent motion.'][i - 1]
      : 'Divide by the joint inertia dᵢ to isolate joint acceleration. Substitute this assignment into the reaction equation, keeping the torque inputs symbolic.'];
    case 'R': return ['aba-reduce', i === 1
      ? 'Record the reaction on the fixed base. There is no further link balance to update.'
      : 'Substitute the reaction into the balance of link ' + p + '. The reduced inertia and bias now account for the motion and loading of all links beyond it.'];
  }
}
