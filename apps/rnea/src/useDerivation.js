import { computed, onBeforeUnmount, ref, watch } from 'vue';
import { eliminate as inversePlan, order as inverseOrder } from './elimination.js';

export function useDerivation(lesson, forward, sampleIndex) {
  const order = forward?.order ?? inverseOrder;
  const eliminate = count => forward ? forward.eliminate(sampleIndex.value, count) : inversePlan(count);
  const phase = computed(() => lesson.value.phase);
  const running = computed(() => phase.value === 'run');
  const interactive = computed(() => running.value || phase.value === 'build');
  const cursor = ref(0), auto = ref(false);
  const plan = computed(() => {
    switch (phase.value) {
      case 'conditioned': return eliminate(0);
      case 'inertia': return eliminate(1);
      case 'pivot': return eliminate(2);
      case 'transfer': return eliminate(4);
      case 'build': return eliminate(cursor.value);
      case 'ready': case 'run': case 'solved': return eliminate();
      default: return null;
    }
  });
  const sequence = computed(() => {
    if (!running.value) return order;
    return forward ? plan.value.evaluation.map(a => a.key) : order.slice().reverse();
  });
  const current = computed(() => {
    if (['inertia','pivot','transfer'].includes(phase.value)) return plan.value.dag.at(-1);
    return interactive.value && cursor.value
      ? plan.value.dag.find(c => c.key === sequence.value[cursor.value - 1]) : null;
  });
  const label = key => plan.value.nodes[key].label;
  const assignment = computed(() => {
    const { key, parents } = current.value;
    return (parents.length ? parents.map(label).join(', ') : '0') + ' → ' + label(key);
  });
  const equationId = computed(() => {
    if (!current.value || !interactive.value) return lesson.value.equation;
    if (forward) return forward.explain(current.value, running.value)[0];
    const { kind, i } = current.value.factor;
    if (kind === 'balance') return i === 3 ? 'distal' : 'incoming';
    if (kind === 'torque') return 'assign-torque';
    return kind === 'prior' ? 'base' : kind;
  });
  const explanation = computed(() => {
    if (!current.value || !interactive.value) return lesson.value.text;
    if (forward) return forward.explain(current.value, running.value)[1];
    const { key, factor: { kind, i } } = current.value;
    const name = label(key);
    if (running.value) {
      switch (kind) {
        case 'prior': return 'The fixed base has zero twist derivative. We account for gravity through the gravitational wrench on each link.';
        case 'acceleration': return 'To compute ' + name + ', we express ' + label('A'+(i-1)) + ' in the frame of link ' + i + ' and add the joint acceleration along the screw and the velocity bracket. The Robot view shows angular and COM accelerations.';
        case 'balance': return i === 3
          ? 'Since the tip is free, only the elbow and gravity exert wrenches on the forearm. Their sum must equal the inertial wrench D₃.'
          : 'The joint must supply the part of the inertial wrench on link ' + i + ' that remains after subtracting the reaction ' + label('R'+(i+1)) + (i === 2 ? ', gravity and the external load.' : ' and gravity.');
        case 'equivalence': return 'Once we express ' + label('F'+i) + ' in the parent frame at its center of mass, the reaction ' + name + ' is its negative.';
        case 'torque': return 'Projecting ' + label('F'+i) + ' onto the joint screw gives ' + name + ', including the moment due to the offset between the hinge and the center of mass.';
      }
    }
    switch (kind) {
      case 'torque': return 'Since ' + name + ' occurs only in the torque factor, we can express it in terms of ' + label('F'+i) + ' without changing any other equation.';
      case 'equivalence': return 'The action–reaction constraint is the only remaining equation for ' + name + '. It relates this reaction to the child wrench ' + label('F'+i) + ' through the transpose of the twist transform.';
      case 'balance': return 'The balance of link ' + i + ' determines ' + name + ' from ' + label('A'+i) + (i === 3 ? ' alone because the tip is free.' : ' and the reaction ' + label('R'+(i+1)) + ' at the next joint.');
      case 'acceleration': return 'Once the wrenches are eliminated, only the acceleration factor contains ' + name + '. The resulting assignment depends on the parent twist derivative ' + label('A'+(i-1)) + ' and the prescribed joint acceleration ' + label('a'+i) + '.';
      case 'prior': return 'The last row fixes A₀ at zero. Since this assignment has no inputs, it is the first one we evaluate during back-substitution.';
    }
  });

  let timer;
  function seekStep(n) {
    auto.value = false;
    cursor.value = n;
  }
  function playSteps() {
    if (cursor.value === sequence.value.length) cursor.value = 0;
    auto.value = !auto.value;
  }
  watch(auto, on => {
    clearInterval(timer);
    if (on) timer = setInterval(() => {
      if (++cursor.value === sequence.value.length) auto.value = false;
    }, 1300);
  });
  watch(lesson, () => seekStep(0));
  onBeforeUnmount(() => clearInterval(timer));
  return { phase, running, interactive, cursor, auto, sequence, plan, current, label,
    assignment, equationId, explanation, seekStep, playSteps };
}
