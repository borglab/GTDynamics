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
    return { balance: i === 3 ? 'distal' : 'incoming', equivalence: 'reaction',
      prior: 'base', torque: 'torque', acceleration: 'acceleration' }[kind];
  });
  const explanation = computed(() => {
    if (!current.value || !interactive.value) return lesson.value.text;
    if (forward) return forward.explain(current.value, running.value)[1];
    const { key, factor: { kind, i } } = current.value;
    const name = label(key);
    if (running.value) {
      switch (kind) {
        case 'prior': return 'The base is fixed, so A₀ is zero. Gravity enters each link’s wrench balance as a force.';
        case 'acceleration': return 'Transport ' + label('A'+(i-1)) + ' to link ' + i + '. Add the joint acceleration along the screw and the velocity bracket to obtain ' + name + '. Robot shows the angular and COM accelerations.';
        case 'balance': return i === 3 ? 'The tip is free, so there is no child reaction. Subtract the gravitational wrench from the wrench required to accelerate the forearm.' :
          'To find ' + name + ', subtract the reaction ' + label('R'+(i+1)) + ' and the gravitational wrench from the wrench required by link ' + i + '.' + (i === 2 ? ' Also subtract the external load on this link.' : '');
        case 'equivalence': return 'Express the wrench on link ' + i + ' at the parent’s center of mass in parent coordinates. Reverse its sign to obtain the reaction ' + name + '.';
        case 'torque': return 'Project ' + label('F'+i) + ' onto the joint screw to obtain ' + name + '. The linear part of the screw accounts for the offset from the hinge to the center of mass.';
      }
    }
    switch (kind) {
      case 'torque': return 'Only the torque factor contains ' + name + '. Solving for it gives an assignment with one input, ' + label('F'+i) + '. The arrow records this dependency.';
      case 'equivalence': return 'Only the action–reaction constraint still contains ' + name + '. Its assignment transforms the child wrench into the parent frame and reverses the sign.';
      case 'balance': return 'The link balance now determines ' + name + ' from the twist derivative' + (i === 3 ? ' alone because the tip has no child reaction.' : ' and the next joint’s reaction. Both become parents in the graph.');
      case 'acceleration': return 'With the wrenches eliminated, only the acceleration factor still contains ' + name + '. Its two inputs are the parent twist derivative ' + label('A'+(i-1)) + ' and the prescribed joint acceleration ' + label('a'+i) + '.';
      case 'prior': return 'The last row fixes A₀ at zero. This completes the graph. Since the assignment has no inputs, we can evaluate it first.';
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
