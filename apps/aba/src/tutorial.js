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
    step('known', 'From torque to acceleration', 'Fix the 15 blue variables, including the poses and twists from kinematics. Keep the three purple motor torques as inputs. Joint accelerations are now unknown. Drive replays the unloaded RNEA torques with gravity. Turn it off for zero torque.', 'aba-known', 'torque'),
    step('conditioned', 'A different linear system', 'The same 63 equations now have three torque inputs u. Their purple columns stay on the right. We need a pivot for each joint acceleration, but its coefficient in the torque row starts at zero. Reordering alone cannot create that pivot.', 'aba-system', 'torque'),
  ],
  [
    step('inertia', 'Fold a subtree into one link', 'At the tip, the incoming wrench is the link inertia times its twist derivative plus a bias wrench. Farther up the chain, the same relation includes every moving descendant. Its matrix is the articulated-body inertia. The bias includes velocity effects, gravity and external forces.', 'aba-inertia', 'balance'),
    step('pivot', 'Expose the joint inertia', 'Substitute the wrench and acceleration equations into the torque constraint. The coefficient of joint acceleration is now d, the apparent inertia about this joint. Dividing by d gives an assignment in terms of the parent acceleration and motor commands.', 'aba-pivot', 'torque'),
    step('transfer', 'Pass the reduced inertia inward', 'Substitute the joint assignment into the reaction equation. The rank-one subtraction accounts for the joint’s freedom to accelerate. Transform this reduced inertia and its bias to the parent and add them to the parent balance. Repeat toward the base.', 'aba-reduce', 'equivalence'),
  ],
  [
    step('build', 'Eliminate from tip to base', 'At each joint eliminate F, A, q̈ and R in that order. Each pivot gives an assignment. Substitute it into the remaining rows. The torque columns stay last because the motors supply those values when we run the DAG.', 'aba-order', 'balance'),
    step('ready', 'The complete forward DAG', 'The purple roots are motor commands. Follow the dashed arrows from τ₃ to see how the elbow affects the other joints. The 13 assignments are ready. No command has been substituted and no joint acceleration has been evaluated.', 'aba-rule'),
  ],
  [
    step('run', 'Back-substitute toward the tip', 'Supply the three torques and start at the fixed base. Evaluate each reaction, joint acceleration, link acceleration and incoming wrench in turn. Toggle Drive to reuse the same DAG with different commands.', 'aba-evaluate'),
    step('solved', 'Check the accelerations', 'Compare the DAG against direct QR. With Drive and Gravity on and no load, ABA recovers the prescribed RNEA accelerations. Change one input to explore the instantaneous response at the same angles and rates.', 'aba-system'),
  ],
]);

export function explain({ key, factor }, running) {
  const i = factor.i, p = i - 1;
  if (key === 'A0') return ['base', running
    ? 'The base is fixed. Its zero acceleration starts back-substitution.'
    : 'The last remaining equation fixes the base. All inward inertia and bias updates are complete. The DAG is ready to evaluate.'];
  switch (key[0]) {
    case 'F': return ['aba-inertia', running
      ? 'Apply the stored articulated inertia and bias to link ' + i + '’s acceleration to recover its incoming wrench.'
      : 'Isolate the incoming wrench at link ' + i + '. Substitute this balance into the torque and action–reaction rows. ' + (i === 3 ? 'Here the articulated inertia is just the forearm inertia.' : 'The balance already includes the downstream articulated inertia.')];
    case 'A': return ['aba-motion', running
      ? 'Combine the motion inherited from link ' + p + ', the velocity bracket and the joint acceleration to recover the twist derivative of link ' + i + '.'
      : 'Substitute the acceleration constraint into the torque and reaction rows. The torque row now contains the scalar pivot d = Sᵀ Iᴬ S. Select the new diagonal candidate in the matrix to inspect it.'];
    case 'a': return ['aba-rule', running
      ? 'Use the stored joint equation and the known parent acceleration to obtain the acceleration of joint ' + i + '.'
      : 'Divide the torque equation by the joint inertia d. Keep the parent acceleration and torque inputs as dependencies. Substituting this assignment into the reaction removes one direction of inertia.'];
    case 'R': return ['aba-reduce', running
      ? 'The reduced reaction equation already accounts for joint ' + i + '’s motion. Evaluate it from the parent acceleration and motor commands.'
      : i === 1 ? 'Keep the base reaction as an output. There is no parent balance to update above the fixed base.'
      : 'Substitute the reaction into the balance of link ' + p + '. The updated inertia and bias replace the entire distal subtree in that equation.'];
  }
}
