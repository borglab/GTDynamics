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

export const lessons = tutorial(['Conditioning', 'Articulated inertia', 'Elimination', 'Back-substitution'], [
  [
    step('known', 'Forward dynamics inputs', 'We seek the joint accelerations for prescribed motor torques u. With Drive enabled, the inputs are the RNEA torques for the unloaded arm under gravity. Disabling Drive sets all three torques to zero.', 'aba-known', 'torque'),
    step('conditioned', 'The torque equations', 'The torque equation τᵢ = SᵢᵀFᵢ contains no joint acceleration, so reordering the 63 equations cannot produce a pivot for q̈ᵢ in this row. We first substitute for Fᵢ and Aᵢ.', 'aba-system', 'torque'),
  ],
  [
    step('inertia', 'Articulated inertia', 'The articulated inertia Iᵢᴬ relates the wrench Fᵢ to the twist derivative Aᵢ after we eliminate the downstream joints. At the tip it equals the forearm inertia G₃. The bias pᵢᴬ includes velocity effects, gravity and loads.', 'aba-inertia', 'balance'),
    step('pivot', 'Joint inertia', 'After substitution, the coefficient of q̈ᵢ is the joint inertia dᵢ. Projecting the bias wrench onto the joint screw gives the torque we subtract from τᵢ to obtain the effective torque τ̃ᵢ.', 'aba-pivot', 'torque'),
    step('transfer', 'Inertia at the parent link', 'Eliminating q̈ᵢ from the reaction equation reduces the inertia transmitted to the parent because the joint can accelerate. The reaction also depends on τᵢ through the updated bias wrench.', 'aba-reduce', 'equivalence'),
  ],
  [
    step('build', 'ABA elimination order', 'Starting at the tip, we eliminate Fᵢ, Aᵢ, q̈ᵢ and Rᵢ at each joint. Substituting each assignment into the remaining equations keeps the torque inputs explicit in the last three columns.', 'aba-order', 'balance'),
    step('ready', 'Acceleration dependencies', 'The directed acyclic graph (DAG) contains 13 assignments. Since none of the accelerations depend on the six dimmed wrench assignments, evaluating the other seven suffices.', 'aba-rule'),
  ],
  [
    step('run', 'Back-substitution', 'Given the parent’s twist derivative, we can compute the joint acceleration and then the child’s twist derivative. This recursion starts at the fixed base and ends at the tip.', 'aba-evaluate'),
    step('solved', 'Joint accelerations and direct QR', 'The table compares ABA with a direct QR solve at the selected angles and rates. With Drive and Gravity enabled and the load off, ABA recovers the accelerations prescribed in RNEA.', 'aba-system'),
  ],
]);

export function explain({ key, factor }, running) {
  const i = factor.i, p = i - 1;
  if (key === 'A0') return ['base', running
    ? 'Since the base is fixed, the parent twist derivative in the equation for joint 1 is A₀ = 0.'
    : 'The last constraint fixes the base derivative A₀ at zero. This assignment has no inputs, so back-substitution begins here.'];
  switch (key[0]) {
    case 'F': return ['aba-inertia',
      'The balance of link ' + i + ' gives an expression for the incoming wrench that we substitute into the torque and reaction equations. ' +
      (i === 3 ? 'At the tip, only the forearm contributes inertia.' : 'The articulated inertia and bias include the links beyond this joint.')];
    case 'A': return ['aba-motion', running
      ? 'The twist derivative of link ' + i + ' combines the motion of link ' + p + ' with the velocity bracket and the contribution from the joint acceleration we just computed.'
      : 'Substituting the twist derivative into the torque and reaction equations gives the torque equation a nonzero coefficient dᵢ for joint acceleration.'];
    case 'a': return ['aba-rule', running
      ? ['The bias wrench at joint 1 depends on τ₂ and τ₃. Its projection enters the effective torque τ̃₁, which explains the three torque inputs to this assignment.',
         'At joint 2, the effective torque τ̃₂ depends on τ₂ and on the contribution of τ₃ to the bias wrench. The parent motion enters through A₁.',
         'At the tip, τ₃ is the only direct torque input. The other torques affect the acceleration of joint 3 through the parent twist derivative A₂.'][i - 1]
      : 'Dividing the torque equation by dᵢ gives an expression for joint acceleration in terms of the parent motion and motor torques. We substitute this expression into the reaction equation.'];
    case 'R': return ['aba-reduce', i === 1
      ? 'The reaction at joint 1 acts on the fixed base, so there is no parent link balance to update.'
      : 'Substituting the reaction into the balance of link ' + p + ' adds the reduced inertia and bias of the downstream links to that equation.'];
  }
}
