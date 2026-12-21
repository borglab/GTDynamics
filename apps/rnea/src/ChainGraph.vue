<script setup>
import { computed, ref } from 'vue';
import { factors } from './lessons.js';
import { factorGraph, edge } from './graph.js';

const props = defineProps({ view: String, kind: String, link: Number });
const emit = defineEmits(['inspect']);
const graph = computed(() => factorGraph(props.view));
const hovering = ref(null);
const active = f => hovering.value ? hovering.value === f.id :
  f.kind === props.kind && (!props.link || props.link === f.i);
const selected = computed(() => new Set(graph.value.factors.filter(active).flatMap(f => f.keys)));
const title = f => f.kind === 'prior' ? 'Prior on ' + graph.value.nodes[f.i].label :
  factors[f.kind].name + ' · ' + (f.kind === 'balance' ? 'link ' : 'joint ') + f.i;
const name = computed(() => {
  const f = graph.value.factors.find(f => hovering.value === f.id);
  return f ? title(f) : factors[props.kind].name;
});
</script>

<template>
  <div class="chain" :class="view">
    <svg :viewBox="'0 0 ' + graph.width + ' ' + graph.height" :aria-label="view + ' factor graph'">
      <g v-for="f in graph.factors" :key="'edges-' + f.id" :class="{lit: active(f)}">
        <path v-for="key in f.keys" :key="key" :d="edge(f, graph.nodes[key])" />
      </g>
      <g v-for="n in graph.nodes" :key="n.key" :class="{lit: selected.has(n.key)}">
        <circle :cx="n.x" :cy="n.y" :r="view === 'full' ? 19 : 16" />
        <text :x="n.x" :y="n.y + 5">{{ n.label }}</text>
      </g>
      <g v-for="f in graph.factors" :key="f.id" :transform="'translate('+f.x+' '+f.y+')'"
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
.chain.full { min-width: 760px; }
.full svg { max-width: 898px; flex: none; }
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
</style>
