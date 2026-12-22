<script setup>
import { computed, ref, useId, watch } from 'vue';
import { given } from './elimination.js';
import { factors } from './lessons.js';
import { factorGraph, edge } from './graph.js';

const props = defineProps({ view: String, kind: String, link: Number, plan: Object, current: String, phase: String, values: Object, compact: Boolean, inspecting: Boolean, highlighted: String, forward: Boolean });
const emit = defineEmits(['inspect', 'highlight']);
const graph = computed(() => {
  if (props.plan) return props.plan;
  const model = factorGraph(props.view, props.compact, props.forward);
  if (props.phase === 'physics') model.factors = model.factors.filter(f => f.kind !== 'prior');
  return model;
});
const input = key => props.forward ? key.startsWith('tau') : key.startsWith('a');
const tall = computed(() => props.compact && props.view === 'full');
const arrowId = useId();
function tone(key) {
  return focusKey.value === key ? 'active' : props.values?.[key] !== undefined ? 'done' : 'idle';
}
const focusKey = computed(() => graph.value.dag?.find(c => c.factor.id === props.highlighted)?.key ?? props.current);
const parents = computed(() => graph.value.dag?.find(c => c.key === focusKey.value)?.parents ?? []);
function arrow(parent, child) {
  const a = graph.value.nodes[parent], b = graph.value.nodes[child];
  if (a.input && props.forward) {
    // Fan out the command dependencies between the rows of spatial variables.
    const dx = b.key.startsWith('a') ? 6 : 18, dy = dx === 6 ? 17 : 0;
    return `M${a.x} ${a.y} C${a.x-50} ${a.y-34} ${b.x+dx*3} ${b.y+dy*3} ${b.x+dx} ${b.y+dy}`;
  }
  const angle = Math.atan2(b.y - a.y, b.x - a.x);
  return 'M' + a.x + ' ' + a.y + ' L' + (b.x - 18*Math.cos(angle)) + ' ' + (b.y - 18*Math.sin(angle));
}
const hovering = ref(null), rootFocus = ref(null);
const dependsOnRoot = c => !rootFocus.value || c.parents.includes(rootFocus.value);
watch(hovering, id => emit('highlight', id));
watch(() => props.phase, () => { hovering.value = rootFocus.value = null; });
const active = f => hovering.value || props.highlighted ? (hovering.value || props.highlighted) === f.id :
  (!props.phase || props.inspecting) && f.kind === props.kind && (!props.link || props.link === f.i);
const selected = computed(() => new Set(graph.value.factors.filter(active).flatMap(f => f.keys)));
const title = f => f.kind === 'prior' ? 'Fixed value for ' + graph.value.nodes[f.i].label :
  factors[f.kind].name + ' · ' + (f.kind === 'balance' ? 'link ' : 'joint ') + f.i;
const name = computed(() => {
  const f = graph.value.factors.find(f => (hovering.value || props.highlighted) === f.id);
  if (rootFocus.value && !graph.value.factors.length) return 'Direct dependencies of ' + graph.value.nodes[rootFocus.value].label;
  if (rootFocus.value) return 'Root input · ' + graph.value.nodes[rootFocus.value].label;
  if (f) return title(f);
  if (props.inspecting) return factors[props.kind].name;
  if (props.phase === 'physics') return '18 physical factors';
  if (props.phase === 'model') return '18 physical + 13 prescribed';
  if (props.phase === 'known') return '15 fixed · 3 inputs · 13 unknown';
  if (props.plan) return props.values ? Object.keys(props.values).length + ' / ' + (props.plan.evaluation ?? props.plan.dag).length + ' evaluated'
    : graph.value.factors.length + ' constraints · ' + graph.value.dag.length + ' assignments';
  return factors[props.kind].name;
});
</script>

<template>
  <div class="chain" :class="[view, {compact}]">
    <svg :viewBox="'0 0 ' + graph.width + ' ' + graph.height" :aria-label="view + ' factor graph'">
      <defs>
        <marker v-for="color in ['idle','done','active']" :key="color" :id="arrowId + color"
          markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto" markerUnits="userSpaceOnUse">
          <polygon points="0,0 8,4 0,8" :class="color" />
        </marker>
      </defs>
      <g v-for="c in graph.dag" :key="c.key" class="assignment" :class="{muted: !dependsOnRoot(c)}">
        <path v-for="parent in c.parents" :key="parent" :d="arrow(parent, c.key)"
          :class="[tone(c.key), {command: graph.nodes[parent].input, skipped: graph.nodes[c.key].skipped, traced: parent === rootFocus, muted: rootFocus && parent !== rootFocus}]" :marker-end="'url(#' + arrowId + tone(c.key) + ')'" />
      </g>
      <g v-for="f in graph.factors" :key="'edges-' + f.id" :class="{lit: active(f)}">
        <path v-for="key in f.keys" :key="key" :d="edge(f, graph.nodes[key], tall)" />
      </g>
      <g v-for="n in graph.nodes" :key="n.key" :tabindex="n.input ? 0 : undefined"
        @mouseenter="n.input && (rootFocus = n.key)" @mouseleave="rootFocus = null"
        @focus="rootFocus = n.key" @blur="rootFocus = null"
        :class="{lit: selected.has(n.key), known: phase === 'known' && given.has(n.key),
          skipped: n.skipped, root: n.input || (phase === 'known' && input(n.key)),
          related: rootFocus && (n.key === rootFocus || graph.dag?.some(c => c.key === n.key && dependsOnRoot(c))),
          evaluated: values?.[n.key] !== undefined, current: focusKey === n.key, parent: parents.includes(n.key)}">
        <circle :cx="n.x" :cy="n.y" :r="tall ? 31 : view === 'full' ? 19 : 16" />
        <text :x="n.x" :y="n.y + (tall ? 11 : 5)">{{ n.label }}</text>
      </g>
      <g v-for="f in graph.factors" :key="f.id" :transform="'translate('+f.x+' '+f.y+') scale('+(tall ? 1.9 : 1)+')'"
        :class="['factor-node', f.kind, {lit: active(f)}]"
        :role="f.kind === 'prior' ? 'img' : 'button'" :aria-label="title(f)"
        :tabindex="f.kind === 'prior' ? undefined : 0"
        @mouseenter="hovering = f.id" @mouseleave="hovering = null"
        @focus="hovering = f.id" @blur="hovering = null"
        @click="f.kind !== 'prior' && emit('inspect', f)"
        @keydown.enter.prevent="emit('inspect', f)" @keydown.space.prevent="emit('inspect', f)">
        <title>{{ title(f) }}</title>
        <rect v-if="f.kind === 'prior'" x="-5" y="-5" width="10" height="10"/>
        <template v-else>
          <rect x="-13" y="-13" width="26" height="26" rx="3"/>
          <text y="5">{{ f.label }}</text>
        </template>
      </g>
    </svg>
    <div class="factor-name">{{ name }}</div>
  </div>
</template>

<style scoped>
.chain { display: flex; flex-direction: column; align-items: center; flex: 1; min-height: 0; }
.chain svg { width: 100%; min-height: 0; flex: 1; }
.chain.full:not(.compact) { min-width: 760px; }
.full:not(.compact) svg { max-width: 898px; flex: none; }
path { stroke: #526576; fill: none; stroke-width: 1.7; }
circle { fill: #142332; stroke: #91aabd; stroke-width: 1.5; }
text { text-anchor: middle; fill: #deeaf6; font: 16px Georgia, serif; pointer-events: none; }
.factor-node { cursor: pointer; outline: none; }
.factor-node rect { fill: #6da9dc; }
.factor-node text { font: 600 14px var(--mono); fill: #0c1721; }
.equivalence rect, .balance rect, .torque rect { fill: #dfa577; }
.prior rect { fill: #96a5b7; cursor: default; }
.lit path, .lit circle { stroke: var(--accent); stroke-width: 2.4; }
.lit circle { fill: #1b423f; }
.lit rect { fill: var(--accent); stroke: #aefbeb; stroke-width: 1.5; }
.factor-node:focus-visible rect { stroke: white; stroke-width: 3; }
.factor-name { font: 12px var(--mono); color: var(--accent); text-align: center; padding: 8px 0; min-height: 32px; }
.compact.full path, .compact.full circle { stroke-width: 3; }
.compact.full .lit path, .compact.full .lit circle { stroke-width: 5; }
.compact.full text { font-size: 36px; }
.compact.full .factor-node text { font-size: 17px; }
.known circle { stroke: #8ccbff; fill: #255784; stroke-width: 3; }
.root circle { stroke: #c9a6ff; fill: #46316b; stroke-width: 3; }
.skipped, .assignment .command { opacity: .32; }
.skipped.related, .skipped.current { opacity: 1; }
.assignment .command { stroke-dasharray: 5 3; }
.assignment .command.idle { stroke: #be99fc; }
.assignment .command.active, .assignment .skipped.active { opacity: .75; }
.assignment .command.traced { opacity: 1; }
.assignment path { stroke-width: 2; }
path.idle { stroke: #9eaec2; }
polygon.idle { fill: #9eaec2; }
path.done, .evaluated circle { stroke: var(--accent); }
polygon.done { fill: var(--accent); }
.evaluated circle { fill: #17423f; }
.parent circle { stroke: #ffc47f; stroke-width: 2.5; }
path.active, .current circle { stroke: #ffc47f; stroke-width: 3; }
polygon.active, .current circle { fill: #ffc47f; }
.related circle { stroke: #e3c5ff; stroke-width: 3; }
.assignment.muted, .assignment path.muted { opacity: .13; }
.root[tabindex] { cursor: crosshair; outline: none; }
.current text { fill: #0d1a25; font-weight: bold; }
</style>
