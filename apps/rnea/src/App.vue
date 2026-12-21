<script setup>
import { computed, defineAsyncComponent, onBeforeUnmount, onMounted, ref, watch } from 'vue';
import AppAbstract from '../../shared/paper/AppAbstract.vue';
import AppPaper from '../../shared/paper/AppPaper.vue';
import { cases, decompose, intervals, period, kinematics, rnea } from './dynamics.js';
import { physics, inverse, factors } from './lessons.js';
import { evaluate, eliminate, order as inverseOrder } from './elimination.js';
import { useDerivation } from './useDerivation.js';
import { createScene } from './scene.js';
import Factor from './Factor.vue';
import ChainGraph from './ChainGraph.vue';
import math from './steps.math.html?math';
import frames from './motion.json';
import native from './torques.json';
import source from '../native/export.cpp?raw';

// The recorded matrix is only needed from the conditioning chapter onward.
const SparseMatrix = defineAsyncComponent(() => import('./SparseMatrix.vue'));
const { app, forward } = defineProps({ app: String, forward: Object });
const isPhysics = app === 'arm-physics';
const { chapters, sections, steps } = isPhysics ? physics : forward?.lessons ?? inverse;
const order = forward?.order ?? inverseOrder;
const tutorials = { 'arm-physics': 'Arm Physics', rnea: 'RNEA', aba: 'ABA' };
const appUrl = id => window.top === window.self ? '../' + id + '/' : '../#' + id;
const equations = new DOMParser().parseFromString(math, 'text/html');
const equation = id => equations.getElementById(id).innerHTML;
const colors = ['#63dfcc', '#ffaf63', '#b39cff'];
const pad = n => String(n).padStart(2, '0');
const format = n => (Math.abs(n) < .005 ? 0 : n).toFixed(2).replace('-', '−');
function fromHash() {
  let step = Number(location.hash.match(/^#s(\d+)$/)?.[1] || 1);
  // Keep links to the elimination chapters in the original tutorial working.
  if (app === 'rnea' && step >= 17 && step <= 26) step -= 16;
  return Math.max(0, Math.min(steps.length - 1, step - 1));
}
const index = ref(fromHash()), frame = ref(0), speed = ref(1), playing = ref(false);
const gravity = ref(true), loaded = ref(false), showFactors = ref(false), column = ref(0);
const lesson = computed(() => steps[index.value]);
const applications = computed(() => app === 'rnea' && !lesson.value.phase);
const drive = ref(true);
const caseIndex = computed(() => (gravity.value ? 0 : 2) + Number(loaded.value));
// A change of motor command only re-evaluates the fixed-kinematics DAG.
const systemIndex = computed(() => caseIndex.value * frames.length + frame.value);
const referenceOffset = computed(() => ((forward && !drive.value ? cases.length : 0) + caseIndex.value) * frames.length);
const { phase, running, interactive, cursor, auto, sequence, plan, current, label,
  assignment, equationId, explanation, seekStep, playSteps } = useDerivation(lesson, forward, systemIndex);
const selected = ref(null), fullGraph = ref(null);
const graphView = ref('dynamics');
const matrixView = ref(true), matrixRow = ref(null), graphRow = ref(null);
const showingMatrix = computed(() => plan.value && matrixView.value);
watch(phase, () => {
  matrixRow.value = graphRow.value = null;
  if (!plan.value) matrixView.value = true;
});
watch(matrixView, () => { matrixRow.value = graphRow.value = null; });
const kind = computed(() => selected.value?.kind ?? lesson.value.factor);
const link = computed(() => selected.value?.i ??
  (lesson.value.view === 'mass' ? column.value + 1 : lesson.value.link));
function resetGraph() {
  selected.value = null;
  if (lesson.value.phase) showFactors.value = false;
  graphView.value = ['pose','twist','acceleration'].includes(lesson.value.factor) ? 'motion' : 'full';
}
watch(index, resetGraph, { immediate: true });
function chooseView(view) {
  graphView.value = view;
  selected.value = { kind: view === 'motion' ? 'twist' : 'balance', i: lesson.value.link || 2 };
  showFactors.value = true;
}
function inspectNode(factor) {
  if (factor.kind === 'prior') return;
  if (interactive.value) seekStep(cursor.value);
  selected.value = factor;
  if (['torque', 'balance', 'equivalence'].includes(factor.kind)) graphView.value = 'full';
  if (['pose', 'twist'].includes(factor.kind)) graphView.value = 'motion';
  showFactors.value = true;
  lessonBody.value.scrollTop = 0;
  if (window.matchMedia('(max-width: 680px)').matches) lessonBody.value.parentElement.scrollIntoView();
  else if (stage.value.getBoundingClientRect().bottom < 0) window.scrollTo(0, 0);
}
const firstStep = c => steps.findIndex(s => s.chapter === c);
const options = computed(() => cases[caseIndex.value]);
// The evaluation lesson is a scratchpad at the selected time slice. Moving
// to another sample or the independent QR check restores the recorded inputs.
const overrides = ref({});
const rootKey = forward ? 'tau' : 'a';
const rootUnits = forward ? 'N·m' : 'rad/s²';
const preset = computed(() => forward ? (drive.value ? native[frame.value] : [0,0,0]) : frames[frame.value].a);
const rootValue = x => Number(x.toPrecision(4));
const resetInputs = () => { overrides.value = {}; };
watch([lesson, frame, drive], resetInputs);
function editInput(index, field) {
  playing.value = false;
  if (Number.isFinite(field.valueAsNumber)) overrides.value[index] = field.valueAsNumber;
}
const state = computed(() => {
  const sample = frames[frame.value];
  const inputs = preset.value.map((value, i) => overrides.value[i] ?? value);
  return { q: sample.q, v: sample.v, t: sample.t, [rootKey]: inputs };
});
const result = computed(() => {
  if (running.value || phase.value === 'solved') {
    const solve = forward?.evaluate ?? evaluate;
    return solve(plan.value, state.value, options.value, running.value ? cursor.value : order.length);
  }
  if (!applications.value) return kinematics(state.value, options.value);
  return rnea(state.value, options.value);
});
const outputs = computed(() => forward ? result.value.a ?? [undefined,undefined,undefined] : result.value.tau);
const units = forward ? 'rad/s²' : 'N·m';
const evaluated = computed(() => result.value.values);
const graphTitle = computed(() => {
  if (!plan.value) return 'Factor graph';
  if (!plan.value.factors.length) return 'Directed acyclic graph';
  return plan.value.dag.length ? 'Elimination' : 'Linear constraints';
});
const nextLabel = computed(() => {
  if (index.value === steps.length - 1) return 'Restart ↺';
  if (interactive.value && cursor.value < order.length)
    return progressLabel.value + ' ' + label(sequence.value[cursor.value]) + ' →';
  return phase.value === 'ready' ? 'Evaluate DAG →' : 'Next step  →';
});
const progressLabel = computed(() => running.value ? 'Evaluate' : 'Eliminate');
const spatial = computed(() => {
  const value = evaluated.value?.[current.value?.key];
  return Array.isArray(value) ? value.map(v => v.toArray().map(format).join('  ')) : null;
});
const parts = computed(() => decompose(state.value, options.value));
const scene = ref(null), ready = ref(false), unavailable = ref(false);
const stage = ref(null), implementation = ref(null), lessonBody = ref(null);
function openGraph() {
  implementation.value.open = true;
  implementation.value.scrollIntoView();
}
watch([index, showFactors], () => { lessonBody.value.scrollTop = 0; });
const forwardPlans = computed(() => frames.map((_, i) => forward.eliminate(caseIndex.value * frames.length + i)));
const series = computed(() => {
  if (forward) {
    return frames.map((s, i) => forward.evaluate(forwardPlans.value[i],
      { q: s.q, v: s.v, tau: drive.value ? native[i] : [0,0,0] }, options.value).a);
  }
  const complete = eliminate();
  return frames.map(s => evaluate(complete, s, options.value).tau);
});
const recorded = forward?.reference ?? native;
const reference = computed(() => recorded[referenceOffset.value + frame.value]);
const maxError = computed(() => Math.max(...series.value.flatMap((row, i) =>
  row.map((value, j) => Math.abs(value - recorded[referenceOffset.value + i][j])))));
const plots = computed(() => colors.map((_, j) => {
  const values = series.value.map(row => row[j]);
  const min = Math.min(...values), span = Math.max(...values) - min;
  const points = values.map((v, i) => [i, 26 - 22*(v-min)/(span || 1)]);
  return { line: points.join(' '), points };
}));
const legend = computed(() => {
  switch (drawing.value.view) {
    case 'frame': case 'frames': return ['Local x, y, z'];
    case 'screw': return ['Linear screw', 'Rotation axis'];
    case 'velocity': case 'carry': case 'relative': return ['Velocity', 'Angular velocity'];
    case 'joint-acceleration': return ['Joint linear term', 'Joint angular term'];
    case 'acceleration': return ['Acceleration', 'Angular acceleration'];
    case 'reaction': case 'force': return ['Force', 'Moment'];
    case 'gravity': return [gravity.value ? 'Gravity' : 'Gravity off'];
    case 'mass': return ['Unit acceleration'];
    case 'torque': return ['Motor torque'];
    default: return ['Tool path'];
  }
});
function go(next) {
  if (index.value === next) { resetGraph(); seekStep(0); }
  index.value = Math.min(steps.length - 1, Math.max(0, next));
  history.replaceState(null, '', '#s' + (index.value + 1));
}
function advance(delta) {
  const n = cursor.value + delta;
  if (interactive.value && n >= 0 && n <= order.length) {
    showFactors.value = false;
    selected.value = null;
    seekStep(n);
  } else go(index.value + delta);
}
function hashChanged() { index.value = fromHash(); }
function key(event) {
  if (event.altKey || event.metaKey || event.ctrlKey || event.target.closest('input, select, textarea, dialog')) return;
  switch (event.key) {
    case 'ArrowRight': case 'PageDown': advance(1); break;
    case 'ArrowLeft': case 'PageUp': advance(-1); break;
    case 'Home': go(0); break;
    case 'End': go(steps.length - 1); break;
    case 'm': case 'M': playing.value = !playing.value; break;
    case '1': case '2': case '3': speed.value = [.5, 1, 2][Number(event.key)-1]; break;
    default: return;
  }
  event.preventDefault();
}
function seek(i) { playing.value = false; frame.value = i; }
function inspectFactor(kind) {
  if (!isPhysics) {
    inspectNode({kind, i: 2});
    window.scrollTo(0, 0);
    return;
  }
  go(steps.findIndex(s => !s.phase && s.factor === kind));
  showFactors.value = true;
  window.scrollTo(0, 0);
}
let viewer, animation, last, elapsed;
function tick(now) {
  elapsed += Math.min(100, now - last) * speed.value;
  last = now;
  frame.value = Math.floor(elapsed * intervals / (period * 1000)) % intervals;
  animation = requestAnimationFrame(tick);
}
watch(playing, on => {
  if (!on) return cancelAnimationFrame(animation);
  elapsed = state.value.t * 1000;
  last = performance.now();
  animation = requestAnimationFrame(tick);
});
const drawing = computed(() => {
  if (current.value && !selected.value) {
    const { kind, i } = current.value.factor;
    const views = { prior: 'gravity', acceleration: 'acceleration', balance: 'force', equivalence: 'reaction', torque: 'torque' };
    if (forward) views.torque = 'joint-acceleration';
    return { view: running.value ? views[kind] : 'path', link: kind === 'prior' ? 0 : i, reactionJoint: i - 1 };
  }
  if (forward && selected.value) return { view: 'frame', link: link.value };
  if (selected.value && !applications.value) {
    const views = { pose: 'frame', twist: 'velocity', acceleration: 'joint-acceleration',
      balance: 'gravity', equivalence: 'frames', torque: 'screw' };
    return { view: views[kind.value], link: link.value };
  }
  if (phase.value || !selected.value || !showFactors.value) return { ...lesson.value, link: link.value };
  const views = { pose: 'frame', twist: 'velocity', acceleration: 'acceleration',
    balance: 'force', equivalence: 'reaction', torque: 'torque' };
  return { ...lesson.value, link: link.value, reactionJoint: link.value - 1, view: views[kind.value] };
});
function draw() {
  const input = forward ? { ...state.value, a: result.value.a } : state.value;
  viewer?.update(result.value, input, drawing.value, options.value.gravity, column.value);
}
watch([result, drawing, column], draw);
onMounted(() => {
  window.addEventListener('hashchange', hashChanged);
  window.addEventListener('keydown', key);
  try {
    viewer = createScene(scene.value, stage.value.querySelectorAll('.marker'), colors);
    draw();
    ready.value = true;
  } catch (error) {
    unavailable.value = true;
    console.error(error);
  }
});
onBeforeUnmount(() => {
  window.removeEventListener('hashchange', hashChanged);
  window.removeEventListener('keydown', key);
  cancelAnimationFrame(animation);
  viewer?.dispose();
});
</script>

<template>
  <main :data-frame="frame">
    <div id="demo">
      <header>
        <div>
          <h1 v-if="isPhysics">Arm Physics <span>and Factor Graphs</span></h1>
          <h1 v-else-if="forward">Articulated-Body <span>Algorithm</span></h1>
          <h1 v-else>Recursive Newton–Euler <span>Algorithm</span></h1>
          <AppAbstract :app="app" />
        </div>
        <div class="settings">
          <label v-if="forward"><input v-model="drive" type="checkbox">Drive</label>
          <label><input v-model="gravity" type="checkbox">Gravity</label>
          <label><input v-model="loaded" type="checkbox">30 N load</label>
          <select aria-label="Jump to step" :value="index" @change="go(Number($event.target.value))">
            <optgroup v-for="(chapter, c) in chapters" :label="chapter" :key="chapter">
              <option v-for="s in steps.filter(s => s.chapter === c)" :key="s.title" :value="steps.indexOf(s)">
                {{ pad(steps.indexOf(s) + 1) }} · {{ s.title }}
              </option>
            </optgroup>
          </select>
        </div>
      </header>
      <nav aria-label="Chapters">
        <button v-for="(chapter, c) in chapters" :key="chapter" :aria-current="lesson.chapter === c ? 'step' : undefined"
          @click="go(firstStep(c))"><span>{{ pad(c + 1) }}</span>{{ chapter }}</button>
        <div class="tutorials" aria-label="Arm tutorials">
          <a v-for="(name,id) in tutorials" :key="id" :href="appUrl(id)" target="_top"
            :aria-current="app === id ? 'page' : undefined">{{ name }}</a>
        </div>
      </nav>
      <div class="workspace">
        <div class="viewer">
          <div class="visuals">
          <div ref="stage" class="stage">
            <div ref="scene" class="scene" :data-ready="ready"></div>
            <div class="scene-head" :class="{switchable: plan}">
              <div v-if="plan" class="view-mode">
                <button :aria-pressed="matrixView" @click="matrixView = true">Matrix</button>
                <button :aria-pressed="!matrixView" @click="matrixView = false">Robot</button>
              </div>
              <span v-if="showingMatrix" class="eyebrow">63 × 63 + 3 inputs</span>
              <span v-if="!plan" class="eyebrow">3R manipulator</span>
              <button v-if="!showingMatrix" title="Reset camera" aria-label="Reset camera" @click="viewer?.reset()">
                <svg viewBox="0 0 24 24"><path d="M3 9V3m0 6h6M4 8a9 9 0 1 1 0 8"/></svg>
              </button>
            </div>
            <div v-for="(color, i) in colors" :key="i" class="marker" :class="{ elbow: i === 2, active: !drawing.link || drawing.link === i+1 }" :style="{'--joint': color}">
              <span>J{{ i + 1 }}</span>
            </div>
            <div v-if="unavailable" class="error">WebGL is unavailable. The lesson and dynamics calculations still work.</div>
            <div class="legend">
              <span v-for="(label, j) in legend" :key="label" :class="{path: label === 'Tool path'}">{{ label }}</span>
              <span v-if="loaded && drawing.view !== 'mass'" class="load">30 N push</span>
              <small>Drag to orbit · Scroll to zoom</small>
            </div>
            <SparseMatrix v-if="showingMatrix" :plan="plan" :current="current?.key" :frame="frame"
              :sample-index="systemIndex" :forward="forward" :phase="phase" :values="evaluated"
              :highlighted="graphRow || selected?.id" @inspect="matrixRow = $event"
              @pause="playing = false; seekStep(cursor)" />
          </div>
          <aside class="graph-side">
            <div class="graph-head">
              <strong>{{ graphTitle }}</strong>
              <button @click="fullGraph.scrollIntoView({block:'start'})">All 31 factors ↗</button>
            </div>
            <template v-if="phase">
              <ChainGraph :forward="!!forward" compact :view="plan ? 'dynamics' : 'full'" :plan="plan" :phase="phase"
                :highlighted="matrixRow" @highlight="graphRow = $event"
                :current="current?.key" :values="evaluated" :kind="kind" :link="link" :inspecting="showFactors" @inspect="inspectNode" />
              <template v-if="plan">
                <div v-if="running" class="root-edit">
                  <span>Edit inputs · {{ rootUnits }}</span>
                  <button :disabled="!Object.keys(overrides).length" @click="resetInputs">Restore</button>
                </div>
                <div class="root-values">
                  <label v-for="(key,j) in plan.inputs" :key="key">{{ label(key) }}
                    <input v-if="running" type="number" step="any" :aria-label="'Input ' + label(key)"
                      :value="overrides[j] ?? rootValue(preset[j])" @focus="playing = false"
                      @input="editInput(j, $event.target)" @blur="$event.target.value = overrides[j] ?? rootValue(preset[j])">
                    <template v-else>{{ rootValue(state[rootKey][j]) }}</template>
                  </label>
                  <span v-if="!running">{{ rootUnits }}</span>
                </div>
              </template>
              <small v-if="!plan">Circles are variables · Squares are factors</small>
              <small v-else-if="running">Edits apply to this step and time sample.</small>
              <small v-else-if="evaluated">Teal = evaluated · Amber = current</small>
              <small v-else>Purple = root input · Arrow = dependency</small>
            </template>
            <template v-else>
              <div class="graph-switch">
                <button v-for="view in ['motion','full']" :key="view" :aria-pressed="graphView === view"
                  @click="chooseView(view)">{{ view === 'motion' ? 'Motion' : 'Full graph' }}</button>
              </div>
              <ChainGraph compact :view="graphView" :kind="kind" :link="link" @inspect="inspectNode" />
              <small>{{ graphView === 'motion' ? 'Joint inputs and link motion' : 'Motion, wrenches and prescribed values' }}</small>
            </template>
          </aside>
          </div>
          <div class="playback">
            <button class="play" :title="playing ? 'Pause (M)' : 'Play (M)'" :aria-label="playing ? 'Pause motion' : 'Play motion'" @click="playing = !playing">
              <svg viewBox="0 0 24 24"><path :d="playing ? 'M6 4h4v16H6zM14 4h4v16h-4z' : 'M6 3v18l15-9z'"/></svg>
            </button>
            <output>{{ state.t.toFixed(2) }} <span>/ {{ period }} s</span></output>
            <input type="range" min="0" :max="intervals" :value="frame" aria-label="Motion time" :aria-valuetext="state.t.toFixed(3) + ' seconds'"
              :style="{ '--progress': frame / intervals * 100 + '%' }" @input="seek(Number($event.target.value))">
            <select v-model.number="speed" aria-label="Playback speed">
              <option v-for="rate in [.5,1,2]" :key="rate" :value="rate">{{ rate }}×</option>
            </select>
          </div>
        </div>
        <section class="lesson">
          <div v-if="interactive && !selected" class="sequence">
            <div class="sequence-head">
              <span>{{ running ? 'Back-substitution' : 'Elimination order' }} · {{ cursor }}/13</span>
              <button @click="seekStep(0)" :disabled="!cursor && !auto">Reset</button>
              <button class="animate" @click="playSteps">{{ auto ? 'Pause' : cursor === 13 ? 'Replay' : '▶ Play steps' }}</button>
            </div>
            <div class="order">
              <button v-for="(key, j) in sequence" :key="key" :aria-label="progressLabel + ' ' + label(key)"
                :class="{done: cursor > j}" :aria-current="cursor === j+1 ? 'step' : undefined"
                @click="seekStep(j+1)">{{ label(key) }}</button>
            </div>
          </div>
          <div v-else-if="!phase || phase === 'physics' || phase === 'model' || selected" class="toggle">
            <button :aria-pressed="!showFactors" @click="showFactors = false; resetGraph()">Theory</button>
            <button :aria-pressed="showFactors" @click="showFactors = true">GTDynamics factors</button>
          </div>
          <div ref="lessonBody" class="lesson-body">
            <div class="step-heading">
              <span class="eyebrow">Step {{ pad(index + 1) }} / {{ steps.length }}</span>
              <div class="progress">
                <div v-for="(part, c) in sections" :key="c">
                  <button v-for="(_, j) in part" :key="j" :title="part[j].title"
                    :aria-label="'Go to ' + part[j].title" :aria-current="index === firstStep(c) + j ? 'step' : undefined"
                    :class="{done: index > firstStep(c) + j}"
                    @click="go(firstStep(c) + j)"></button>
                </div>
              </div>
            </div>
            <h2 aria-live="polite">{{ selected && showFactors ? factors[kind].name + ' · ' + (kind === 'balance' ? 'Link ' : 'J') + link : lesson.title }}</h2>
            <template v-if="!showFactors">
              <div v-if="current" class="assignment-name" aria-live="polite">
                {{ current.factor.kind === 'prior' ? 'Fixed base' : factors[current.factor.kind].name }}
                <strong>{{ assignment }}</strong>
              </div>
              <p>{{ explanation }}</p>
              <div class="equation" v-html="equation(equationId)"></div>
            </template>
            <template v-else>
              <p>{{ factors[kind].text }}</p>
              <Factor :kind="kind" :link="link" />
              <div class="residual equation" v-html="equation('r-' + kind)"></div>
            </template>
            <div class="values">
              <template v-if="phase === 'solved' || (showFactors && applications)">
                <table>
                  <thead><tr><th>{{ units }}</th><th>{{ phase === 'solved' ? 'DAG' : 'RNEA' }}</th><th>Direct QR</th><th>|Δ|</th></tr></thead>
                  <tbody><tr v-for="(value, i) in outputs" :key="i"><th :style="{color: colors[i]}">J{{ i+1 }}</th>
                    <td>{{ format(value) }}</td><td>{{ format(reference[i]) }}</td><td>{{ Math.abs(value - reference[i]).toExponential(1) }}</td></tr></tbody>
                </table>
                <a href="#implementation" @click.prevent="openGraph">See the C++ graph ↓</a>
              </template>
              <template v-else-if="plan">
                <div v-if="spatial" class="spatial">
                  <span>{{ current.key.startsWith('A') ? 'Angular · rad/s²' : 'Moment · N·m' }}</span><code>{{ spatial[0] }}</code>
                  <span>{{ current.key.startsWith('A') ? 'Linear · m/s²' : 'Force · N' }}</span><code>{{ spatial[1] }}</code>
                </div>
                <div v-else-if="forward && current?.key.startsWith('a')" class="dag-note">Joint inertia d = {{ current.d.toFixed(5) }} kg·m²</div>
                <div v-else-if="phase === 'ready'" class="dag-note">13 assignments · 0 evaluated</div>
                <div v-else-if="phase === 'conditioned'" class="dag-note">4 twist derivatives · 6 wrenches · {{ forward ? '3 joint accelerations' : '3 torques' }}</div>
                <div v-else-if="!running" class="dag-note">Each arrow points from an input to its dependent variable.</div>
                <div class="torques">
                  <span v-for="(value,i) in outputs" :key="i" :style="{color: colors[i]}">{{ forward ? 'q̈' : 'τ' }}{{ '₁₂₃'[i] }} <output>{{ value === undefined ? '—' : format(value) }}</output></span>
                  <small>{{ units }}</small>
                </div>
                <a href="#implementation" @click.prevent="openGraph">See the C++ graph ↓</a>
              </template>
              <table v-else-if="lesson.view === 'terms'">
                <thead><tr><th>N·m</th><th>Inertia</th><th>Bias</th><th>Gravity</th><th>Load</th><th>Total</th></tr></thead>
                <tbody><tr v-for="(value, i) in result.tau" :key="i">
                  <th :style="{color: colors[i]}">J{{i+1}}</th>
                  <td v-for="key in ['inertia','bias','weight','load']" :key="key">{{ format(parts[key][i]) }}</td><td>{{ format(value) }}</td>
                </tr></tbody>
              </table>
              <table v-else-if="lesson.view === 'mass'">
                <thead><tr><th>kg·m²</th><th v-for="(_, j) in colors" :key="j">
                  <button :aria-pressed="column === j" @click="column = j">Column {{j+1}}</button>
                </th></tr></thead>
                <tbody><tr v-for="(color, i) in colors" :key="i"><th :style="{color}">J{{i+1}}</th>
                  <td v-for="(col, j) in parts.columns" :key="j" :class="{selected: column === j}">{{ col[i].toFixed(3) }}</td>
                </tr></tbody>
              </table>
              <table v-else-if="!applications">
                <thead><tr><th>Joint</th><th>q (rad)</th><th>q̇ (rad/s)</th><th>{{ forward ? 'τ (N·m)' : 'q̈ (rad/s²)' }}</th></tr></thead>
                <tbody><tr v-for="(color, i) in colors" :key="i" :class="{selected: i+1 === lesson.link}"><th :style="{color}">J{{i+1}}</th>
                  <td v-for="key in ['q','v',forward ? 'tau' : 'a']" :key="key">{{ format(state[key][i]) }}</td></tr></tbody>
              </table>
              <template v-else>
                <div class="chart-head"><strong>Joint torques</strong><span>N·m</span></div>
                <div v-for="(plot, i) in plots" :key="i" class="trace" :style="{color: colors[i]}">
                  <b>J{{ i+1 }}</b>
                  <svg viewBox="0 0 240 30" preserveAspectRatio="none" aria-hidden="true">
                    <path d="M0 15H240" stroke="#2b3846" stroke-dasharray="3 4"/>
                    <polyline :points="plot.line" stroke="currentColor" stroke-width="1.65" fill="none" vector-effect="non-scaling-stroke"/>
                    <line :x1="frame" :x2="frame" y1="0" y2="30" stroke="#dae7ee" opacity=".6" />
                    <circle :cx="frame" :cy="plot.points[frame][1]" r="3" fill="currentColor"/>
                  </svg>
                  <output>{{ format(result.tau[i]) }}</output>
                </div>
              </template>
            </div>
            <a v-if="showFactors && !plan && !applications" href="#implementation" @click.prevent="openGraph">See the C++ graph ↓</a>
          </div>
          <footer>
            <button :disabled="index === 0" @click="advance(-1)">← &nbsp; Previous</button>
            <button class="next" @click="index === steps.length-1 ? go(0) : advance(1)">{{ nextLabel }}</button>
          </footer>
        </section>
      </div>
    </div>
    <AppPaper :app="app">
      <template #graph>
        <section class="full-graph" ref="fullGraph">
          <h3>One time slice · 31 factors and 31 variables</h3>
          <p>Blue squares enforce motion. Amber squares enforce wrench balance, action–reaction and torque projection. Small gray squares fix the base, joint angles, rates, {{ forward ? 'torques' : 'accelerations' }} and applied wrench. Select any labeled square to inspect its residual on the arm.</p>
          <div class="scroll-graph">
            <ChainGraph :forward="!!forward" view="full" :kind="kind" :link="link" @inspect="inspectNode" />
          </div>
          <p>P · pose &nbsp; V · twist &nbsp; A · twist derivative &nbsp; W · wrench balance &nbsp; E · wrench equivalence &nbsp; τ · torque</p>
          <p>Fᵢ acts on the child and Rᵢ acts on the parent of joint i. Fₑ is the known load on link 2. Condition on the kinematics and applied load. Keep the three joint inputs as roots while eliminating the other variables. Each assignment records how to compute one output from its parents.</p>
        </section>
        <div class="graph-picker">
          <button v-for="(factor, kind) in factors" :key="kind" @click="inspectFactor(kind)">
            <Factor :kind="kind" />
            <div class="residual equation" v-html="equation('r-' + kind)"></div>
          </button>
        </div>
        <p>Choose a factor to open its lesson. Each equation gives a residual that vanishes at the solution. Circles are variables and the rectangle is the factor. Subscripts p and i denote parent and child. Rᵢ is the reaction on the parent and Fₑ is the applied wrench.</p>
      </template>
      <template #mathematics>
        <template v-if="isPhysics">
          <h3>Two questions, one model</h3>
          <p>The kinematic inputs q and q̇ and the external wrench are common to both problems. Prescribing q̈ fixes the motion for inverse dynamics. Prescribing τ lets the motion respond to the motor torques for forward dynamics.</p>
          <div class="equation" v-html="equation('choices')"></div>
        </template>
        <template v-else-if="forward">
          <h3>Elimination changes the equations</h3>
          <p>Let Aₚ be the parent twist derivative. Xᵢ transports it to link i, Sᵢ is the joint screw and cᵢ is the velocity bracket. The subtree below i contributes an articulated inertia and bias through its reaction on i.</p>
          <div class="equation" v-html="equation('aba-motion')"></div>
          <div class="equation" v-html="equation('aba-inertia')"></div>
          <p>Substitution into the prescribed torque equation exposes the scalar pivot dᵢ. The projection along the screw is the joint inertia felt by the motor.</p>
          <div class="equation" v-html="equation('aba-pivot')"></div>
          <p>Eliminating joint acceleration forms a Schur complement. Substituting the resulting reaction into the parent balance adds Xᵢᵀ Īᵢ Xᵢ to the parent inertia and Xᵢᵀ p̄ᵢ to its bias. Keeping the torque inputs symbolic makes the bias an affine function of the downstream commands. The purple columns show how each command propagates.</p>
          <div class="equation" v-html="equation('aba-reduce')"></div>
          <p>In the matrix, Original shows the equations before substitution. Follow steps applies each row update and permutation in turn. ABA shows the finished upper triangular system. Select a block to inspect its current coefficients.</p>
        </template>
        <template v-else>
        <h3>From an equality to an assignment</h3>
        <p>Consider the torque factor for joint 2. Before elimination it constrains two variables symmetrically. Eliminating τ₂ turns that constraint into a rule for computing τ₂ given F₂. The arrow runs from F₂ to τ₂. We can record the rule before we know either value.</p>
        <div class="equation" v-html="equation('example')"></div>
        <p>After substitution, each constraint is linear in the unknowns. The chosen order gives a square, invertible coefficient block for each variable when its turn comes. Isolating it leaves no further constraint on its inputs. The coefficients and offsets depend on kinematics, loads and the robot model. The three joint accelerations enter when we evaluate the assignments.</p>
        <h3>Why the matrix becomes block upper triangular</h3>
        <p>In the original system, the rows follow the GTDynamics factors. The columns group accelerations, child wrenches, parent reactions and torques. Each colored tile shows one nonzero block. Tiles have equal display area so the scalar torque columns stay legible. Select one to inspect its actual dimensions, coefficients and right-hand side.</p>
        <p>Each elimination moves the chosen variable column and its only remaining equation row to the next diagonal position. That column has zeros below the pivot. Entries to the right are the inputs to the new assignment. With all 13 blocks ordered, back-substitution starts in the bottom row at A₀.</p>
        <div class="equation" v-html="equation('triangular')"></div>
        <p>Here P permutes constraint rows and Q permutes variable columns. The vector y lists the unknowns in elimination order. The diagonal blocks are invertible. The system becomes block upper triangular by permutation alone. The equations and their solution are unchanged.</p>
        </template>
        <template v-if="!isPhysics">
        <h3>Independent check with direct QR</h3>
        <p>The DAG keeps the input columns B separate. For each comparison, the native solver substitutes the same input vector u and uses b − Bu as its right-hand side. The C++ reference stacks each unscaled linear constraint into the original matrix and solves the 63 × 63 system with Eigen’s column-pivoted Householder QR. Eigen chooses its own column pivots. The exporter verifies full rank, checks the linear residual and tests every original GTDynamics equation.</p>
        <pre class="native-steps">const Eigen::ColPivHouseholderQR&lt;gtsam::Matrix&gt; qr(A);
if (qr.rank() != A.cols()) return 3;
const gtsam::Vector x = qr.solve(b);</pre>
        </template>
        <details id="implementation" ref="implementation"><summary>C++ source for GTDynamics and GTSAM</summary><pre>{{ source }}</pre></details>
      </template>
      <p v-if="isPhysics">The same 18 physical factors give two algorithms. Continue with <a :href="appUrl('rnea')" target="_top">RNEA for inverse dynamics</a> or <a :href="appUrl('aba')" target="_top">ABA for forward dynamics</a>.</p>
      <p v-else-if="phase === 'solved' || applications">For the selected conditions, the largest absolute {{ forward ? 'acceleration' : 'torque' }} difference between the browser DAG and the C++ direct QR solution over {{ frames.length }} samples and three motors is <strong class="max-error">{{ maxError.toExponential(2) }} {{ units }}</strong>. <span v-if="!forward">The traces use a separate vertical scale for each joint.</span> Arrows show direction, with lengths chosen for readability. Playback speed changes the viewing rate only.</p>
      <p v-else>After back-substitution, <button class="check-link" @click="go(steps.findIndex(s => s.phase === 'solved')); stage.scrollIntoView({block:'center'})">compare the {{ forward ? 'accelerations' : 'torques' }}</button> with the saved C++ direct QR solution at every time sample.</p>
      <div class="samples">
        <button v-for="i in [0,1,60,120,180,240]" :key="i" :aria-label="'Show slice ' + i + ' in demo'" @click="seek(i); stage.scrollIntoView({block:'center'})">{{ frames[i].t.toFixed(3) }} s</button>
      </div>
      <template #discussion>
        <p>Inspired by <a href="https://marcogabiccini.github.io/RobotMechanicsLab/presentazione_RNEA.html#s1" target="_blank" rel="noopener">RNEA passo per passo</a> by Prof. Marco Gabiccini, credited to Eugeniu Grabovic and Marco Gabiccini. This English adaptation uses the original arm dimensions and trajectory with a GTDynamics implementation. {{ scene?.dataset.geometry === 'local' ? 'Local geometry © 2026 Eugeniu Grabovic and Marco Gabiccini.' : 'This build draws the links procedurally.' }}</p>
        <p>Keyboard shortcuts · ← and → change step · Home and End jump to the first and last steps · M controls motion · 1, 2 and 3 select playback speed.</p>
      </template>
    </AppPaper>
  </main>
</template>
