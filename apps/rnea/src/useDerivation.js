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
        case 'prior': return 'The joint accelerations are inputs. The base is fixed, so its twist derivative is zero. Gravity enters each link balance as a force.';
        case 'acceleration': return 'Carry ' + label('A'+(i-1)) + ' into link ' + i + ' and add the joint acceleration and velocity bracket. The Robot view shows physical COM and angular acceleration.';
        case 'balance': return i === 3 ? 'Begin the backward pass at the free tip. The elbow supplies the forearm’s inertial demand minus gravity.' :
          'Subtract the child reaction ' + label('R'+(i+1)) + ' and gravity from link ' + i + '’s inertial demand.' + (i === 2 ? ' Subtract the applied wrench here too.' : '');
        case 'equivalence': return 'Transfer the wrench on link ' + i + ' to its parent’s center of mass and reverse its sign. This is the reaction ' + name + '.';
        case 'torque': return 'Project ' + label('F'+i) + ' onto the joint screw to obtain ' + name + '. The linear part of the screw accounts for the offset between hinge and center of mass.';
      }
    }
    switch (kind) {
      case 'torque': return 'Only the torque factor touches ' + name + '. Move its row and the torque column to the next pivot. The other block in that row gives the arrow from ' + label('F'+i) + '.';
      case 'equivalence': return 'Only the action–reaction factor still touches ' + name + '. The assignment will transform the child wrench into the parent frame and reverse its sign.';
      case 'balance': return 'The remaining balance factor determines ' + name + ' from the link acceleration' + (i === 3 ? ' alone. There is no distal reaction at the free tip.' : ' and the next joint’s reaction. Each becomes a parent in the DAG.');
      case 'acceleration': return 'With the wrenches eliminated, the acceleration factor is the only square touching ' + name + '. Keep the dependence on ' + label('A'+(i-1)) + ' and the root input ' + label('a'+i) + '.';
      case 'prior': return 'The fixed-base constraint gives A₀ ← 0. This last pivot has no input blocks to its right, so back-substitution will begin here. The directed graph is complete.';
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
