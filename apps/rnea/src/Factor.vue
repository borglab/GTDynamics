<script setup>
import { computed } from 'vue';
import { factors } from './lessons.js';
import { factorGraph } from './graph.js';
const props = defineProps({ kind: { type: String, required: true }, link: Number });
const graph = factorGraph('full');
const keys = computed(() => {
  if (!props.link) return factor.value.keys;
  const node = graph.factors.find(f => f.kind === props.kind && f.i === props.link);
  return node.keys.map(key => graph.nodes[key].label);
});
const factor = computed(() => factors[props.kind]);
const offset = i => 180 + (i - (keys.value.length - 1) / 2) * 60;
</script>

<template>
  <div class="factor">
    <svg viewBox="0 0 360 103" role="img" :aria-label="factor.name + ' connects ' + keys.join(', ')">
      <g v-for="(variable, i) of factor.keys" :key="variable">
        <line :x1="offset(i)" y1="23" x2="180" y2="81" stroke="#507a83" stroke-width="1.5" />
        <circle :cx="offset(i)" cy="23" r="19" stroke="#71cccb" fill="#17313c" />
        <text :x="offset(i)" y="29" text-anchor="middle" fill="#deffff" font-size="17">{{ variable }}</text>
      </g>
      <rect x="62" y="65" width="236" height="33" rx="3" fill="#77e0ca" />
      <text x="180" y="86" fill="#102029" text-anchor="middle" font-family="monospace" font-weight="bold" font-size="14">{{ factor.name }}</text>
    </svg>
    <code>{{ factor.call }}</code>
  </div>
</template>
