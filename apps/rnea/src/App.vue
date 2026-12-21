<script setup>
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue';
import AppAbstract from '../../shared/paper/AppAbstract.vue';
import AppPaper from '../../shared/paper/AppPaper.vue';
import { cases, decompose, intervals, period, rnea, sample } from './dynamics.js';
import { chapters, sections, steps, factors } from './lessons.js';
import { createScene } from './scene.js';
import Factor from './Factor.vue';
import ChainGraph from './ChainGraph.vue';
import math from './steps.math.html?math';
import native from './torques.json';
import source from '../native/export.cpp?raw';

const equations = new DOMParser().parseFromString(math, 'text/html');
const equation = id => equations.getElementById(id).innerHTML;
const colors = ['#63dfcc', '#ffaf63', '#b39cff'];
const pad = n => String(n).padStart(2, '0');
const format = n => (Math.abs(n) < .005 ? 0 : n).toFixed(2).replace('-', '−');
const fromHash = () => Math.max(0, Math.min(steps.length - 1, Number(location.hash.match(/^#s(\d+)$/)?.[1] || 1) - 1));
const index = ref(fromHash()), frame = ref(0), speed = ref(1), playing = ref(false);
const gravity = ref(true), loaded = ref(false), showFactors = ref(false), column = ref(0);
const lesson = computed(() => steps[index.value]);
const selected = ref(null), fullGraph = ref(null);
const graphView = ref('dynamics');
const kind = computed(() => selected.value?.kind ?? lesson.value.factor);
const link = computed(() => selected.value?.i ??
  (lesson.value.view === 'mass' ? column.value + 1 : lesson.value.link));
function resetGraph() {
  selected.value = null;
  graphView.value = ['pose','twist','acceleration'].includes(lesson.value.factor) ? 'motion' : 'dynamics';
}
watch(index, resetGraph, { immediate: true });
function chooseView(view) {
  graphView.value = view;
  selected.value = { kind: view === 'motion' ? 'twist' : 'balance', i: lesson.value.link || 2 };
  showFactors.value = true;
}
function inspectNode(factor) {
  selected.value = factor;
  if (['torque', 'balance', 'equivalence'].includes(factor.kind)) graphView.value = 'dynamics';
  if (['pose', 'twist'].includes(factor.kind)) graphView.value = 'motion';
  showFactors.value = true;
  lessonBody.value.scrollTop = 0;
  if (window.matchMedia('(max-width: 680px)').matches) lessonBody.value.parentElement.scrollIntoView();
  else if (stage.value.getBoundingClientRect().bottom < 0) window.scrollTo(0, 0);
}
const firstStep = c => steps.findIndex(s => s.chapter === c);
const caseIndex = computed(() => (gravity.value ? 0 : 2) + Number(loaded.value));
const options = computed(() => cases[caseIndex.value]);
const state = computed(() => sample(frame.value));
const result = computed(() => rnea(state.value, options.value));
const parts = computed(() => decompose(state.value, options.value));
const scene = ref(null), ready = ref(false), unavailable = ref(false);
const stage = ref(null), implementation = ref(null), lessonBody = ref(null);
function openGraph() {
  implementation.value.open = true;
  implementation.value.scrollIntoView();
}
watch([index, showFactors], () => { lessonBody.value.scrollTop = 0; });
const frames = Array.from({length: intervals + 1}, (_, i) => sample(i));
const series = computed(() => frames.map(s => rnea(s, options.value).tau));
const reference = computed(() => native[caseIndex.value * frames.length + frame.value]);
const maxError = computed(() => Math.max(...series.value.flatMap((row, i) =>
  row.map((value, j) => Math.abs(value - native[caseIndex.value * frames.length + i][j])))));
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
    case 'velocity': case 'carry': case 'relative': case 'forward': return ['Velocity', 'Angular velocity'];
    case 'acceleration': return ['Acceleration', 'Angular acceleration'];
    case 'inertia': case 'reaction': case 'force': case 'backward': return ['Force', 'Moment'];
    case 'gravity': return [gravity.value ? 'Gravity' : 'Gravity off'];
    case 'mass': return ['Unit acceleration'];
    case 'torque': return ['Motor torque'];
    default: return ['Tool path'];
  }
});
function go(next) {
  if (index.value === next) resetGraph();
  index.value = Math.min(steps.length - 1, Math.max(0, next));
  history.replaceState(null, '', '#s' + (index.value + 1));
}
function hashChanged() { index.value = fromHash(); }
function key(event) {
  if (event.altKey || event.metaKey || event.ctrlKey || event.target.closest('input, select, textarea')) return;
  switch (event.key) {
    case 'ArrowRight': case 'PageDown': go(index.value + 1); break;
    case 'ArrowLeft': case 'PageUp': go(index.value - 1); break;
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
  go(steps.findIndex(s => s.factor === kind));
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
  if (!selected.value || !showFactors.value) return { ...lesson.value, link: link.value };
  const views = { pose: 'frame', twist: 'velocity', acceleration: 'acceleration',
    balance: 'force', equivalence: 'reaction', torque: 'torque' };
  return { ...lesson.value, link: link.value, reactionJoint: link.value - 1, view: views[kind.value] };
});
function draw() { viewer?.update(result.value, state.value, drawing.value, options.value.gravity, column.value); }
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
          <h1>Recursive Newton–Euler <span>Algorithm</span></h1>
          <AppAbstract app="rnea" />
        </div>
        <div class="settings">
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
      </nav>
      <div class="workspace">
        <div class="viewer">
          <div class="visuals">
          <div ref="stage" class="stage">
            <div ref="scene" class="scene" :data-ready="ready"></div>
            <div class="scene-head">
              <span v-if="lesson.chapter !== 3 || selected" class="eyebrow">3R manipulator</span>
              <div v-else class="pass-map">
                <span class="eyebrow">{{ lesson.view === 'backward' ? 'Backward' : 'Forward' }}</span>
                <template v-for="i in [0,1,2,3]" :key="i">
                  <span v-if="i">{{ lesson.view === 'backward' ? '←' : '→' }}</span>
                  <button :aria-pressed="i === lesson.link" :aria-label="'Inspect ' + (i ? 'link ' + i : 'base')"
                    @click="go(firstStep(3) + (lesson.view === 'backward' && i ? 7 - i : i))">{{ i || 'Base' }}</button>
                </template>
              </div>
              <button title="Reset camera" aria-label="Reset camera" @click="viewer?.reset()">
                <svg viewBox="0 0 24 24"><path d="M3 9V3m0 6h6M4 8a9 9 0 1 1 0 8"/></svg>
              </button>
            </div>
            <div v-for="(color, i) in colors" :key="i" class="marker" :class="{ elbow: i === 2, active: !drawing.link || drawing.link === i+1 }" :style="{'--joint': color}">
              <span>J{{ i + 1 }}</span>
            </div>
            <div v-if="unavailable" class="error">WebGL is unavailable. The lesson and torque calculations still work.</div>
            <div class="legend">
              <span v-for="(label, j) in legend" :key="label" :class="{path: label === 'Tool path'}">{{ label }}</span>
              <span v-if="loaded && drawing.view !== 'mass'" class="load">30 N push</span>
              <small>Drag to orbit · Scroll to zoom</small>
            </div>
          </div>
          <aside class="graph-side">
            <div class="graph-head">
              <strong>Factor graph</strong>
              <button @click="fullGraph.scrollIntoView({block:'start'})">All 31 factors ↗</button>
            </div>
            <div class="graph-switch">
              <button v-for="view in ['motion','dynamics']" :key="view" :aria-pressed="graphView === view"
                @click="chooseView(view)">{{ view === 'motion' ? 'Motion' : 'Dynamics' }}</button>
            </div>
            <ChainGraph :view="graphView" :kind="kind" :link="link" @inspect="inspectNode" />
            <small>{{ graphView === 'motion' ? 'Joint inputs and link motion' : 'Given poses, twists and joint inputs' }}</small>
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
          <div class="toggle">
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
              <p>{{ lesson.text }}</p>
              <div class="equation" v-html="equation(lesson.equation)"></div>
            </template>
            <template v-else>
              <p>{{ factors[kind].text }}</p>
              <Factor :kind="kind" :link="link" />
              <div class="residual equation" v-html="equation('r-' + kind)"></div>
            </template>
            <div class="values">
              <template v-if="showFactors">
                <table>
                  <thead><tr><th>N·m</th><th>RNEA</th><th>Saved graph solve</th><th>|Δ|</th></tr></thead>
                  <tbody><tr v-for="(value, i) in result.tau" :key="i"><th :style="{color: colors[i]}">J{{ i+1 }}</th>
                    <td>{{ format(value) }}</td><td>{{ format(reference[i]) }}</td><td>{{ Math.abs(value - reference[i]).toExponential(1) }}</td></tr></tbody>
                </table>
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
              <table v-else-if="lesson.view === 'forward' || lesson.chapter === 1">
                <thead><tr><th>Joint</th><th>q (rad)</th><th>q̇ (rad/s)</th><th>q̈ (rad/s²)</th></tr></thead>
                <tbody><tr v-for="(color, i) in colors" :key="i" :class="{selected: i+1 === lesson.link}"><th :style="{color}">J{{i+1}}</th>
                  <td v-for="key in ['q','v','a']" :key="key">{{ format(state[key][i]) }}</td></tr></tbody>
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
          </div>
          <footer>
            <button :disabled="index === 0" @click="go(index - 1)">← &nbsp; Previous</button>
            <button class="next" @click="go(index === steps.length-1 ? 0 : index + 1)">{{ index === steps.length-1 ? 'Restart ↺' : 'Next step  →' }}</button>
          </footer>
        </section>
      </div>
    </div>
    <AppPaper app="rnea">
      <template #graph>
        <section class="full-graph" ref="fullGraph">
          <h3>One time slice · 31 factors and 31 variables</h3>
          <p>Blue squares enforce motion. Amber squares enforce wrench balance, action–reaction and torque projection. Small gray squares are priors. Select any labeled square to inspect its residual on the arm.</p>
          <div class="scroll-graph">
            <ChainGraph view="full" :kind="kind" :link="link" @inspect="inspectNode" />
          </div>
          <p>P · pose &nbsp; V · twist &nbsp; A · twist derivative &nbsp; W · wrench balance &nbsp; E · wrench equivalence &nbsp; τ · torque</p>
          <p>Fᵢ acts on the child and Rᵢ acts on the parent of joint i. Fₑ is the known load on link 2. The compact Dynamics view above conditions on the joint inputs, poses and twists, so it omits their edges.</p>
        </section>
        <div class="graph-picker">
          <button v-for="(factor, kind) in factors" :key="kind" @click="inspectFactor(kind)">
            <Factor :kind="kind" />
            <div class="residual equation" v-html="equation('r-' + kind)"></div>
          </button>
        </div>
        <p>Choose a factor to open its lesson. Each equation gives a residual that vanishes at the solution. Circles are variables and the rectangle is the factor. Subscripts p and i denote parent and child. Fᵣ is a reaction and Fₑ is the applied wrench.</p>
      </template>
      <template #mathematics>
        <details id="implementation" ref="implementation"><summary>Native C++ graph and solve</summary><pre>{{ source }}</pre></details>
      </template>
      <p>For the selected conditions, the largest absolute torque difference over {{ frames.length }} samples and three motors is <strong>{{ maxError.toExponential(2) }} N·m</strong>. The traces use a separate vertical scale for each joint. Arrows show direction, with lengths chosen for readability. Playback speed changes the viewing rate only.</p>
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
