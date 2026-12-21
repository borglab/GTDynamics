<script setup>
import { computed, ref, watch } from 'vue';
import matrix from './matrix.json';
import { eliminate } from './elimination.js';
import { columns, groupBlocks, layout } from './matrix.js';
import { factors } from './lessons.js';

const props = defineProps({
  plan: Object, current: String, frame: Number, sampleIndex: Number,
  phase: String, values: Object, highlighted: String,
});
const emit = defineEmits(['inspect', 'pause']);
const complete = eliminate();
const byRow = Object.fromEntries(complete.dag.map(a => [a.factor.id, a]));
const blocks = groupBlocks(matrix);
const label = key => complete.nodes[key].label;
const rowLabel = id => {
  const f = byRow[id].factor;
  return f.kind === 'prior' ? 'A₀' : f.label + '₀₁₂₃'[f.i];
};
const rowName = id => {
  const f = byRow[id].factor;
  return f.kind === 'prior' ? 'Fixed base' : factors[f.kind].name + ' ' + f.i;
};
const mode = ref('follow'), hover = ref(null), detail = ref(null), dialog = ref(null);
const modes = { original: 'Original', follow: 'Follow steps', ordered: 'RNEA' };
watch(() => props.phase, () => { mode.value = 'follow'; inspect(null); });
watch(() => props.plan.dag.length, () => {
  if (props.phase === 'build') mode.value = 'follow';
});
const prefix = computed(() => mode.value === 'ordered' ? complete.dag :
  mode.value === 'original' ? [] : props.plan.dag);
const positions = computed(() => layout(matrix.rows, prefix.value));
const active = computed(() => hover.value?.row ?? props.highlighted ??
  complete.dag.find(a => a.key === props.current)?.factor.id);
const below = computed(() => blocks.filter(block =>
  positions.value.rows.indexOf(block.row) > positions.value.columns.indexOf(block.col)).length);
const status = computed(() => below.value === 0 ? 'Block upper triangular'
  : below.value + (below.value === 1 ? ' block' : ' blocks') + ' below the diagonal');
const coord = (items, key) => 33 + items.indexOf(key) * 30;
const pos = (x,y) => ({ transform: 'translate(' + x + 'px,' + y + 'px)' });
const value = (data, index) => Array.isArray(data) ? data[index] : data;
const format = n => Math.abs(n) < 1e-12 ? '0' : Number(n.toPrecision(4)).toString();
const blockValues = computed(() => {
  const b = detail.value;
  const rows = Array.from({length: b.height}, () => Array(b.width).fill(0));
  for (const e of b.entries) rows[e.r][e.c] = value(e.values, props.frame);
  return rows;
});
function inspect(block) {
  hover.value = block;
  emit('inspect', block?.row);
}
function open(block) {
  emit('pause');
  detail.value = block;
  dialog.value.showModal();
}
</script>

<template>
  <section class="matrix" aria-label="Sparse constraint matrix">
    <div class="orders">
      <button v-for="(title, key) in modes" :key="key" :aria-pressed="mode === key"
        @click="mode = key">{{ title }}</button>
    </div>
    <svg viewBox="0 0 427 427" aria-label="63 by 63 matrix in 13 row and column blocks"
      :data-below="below" @mouseleave="inspect(null)">
      <path class="grid" v-for="i in 14" :key="i"
        :d="'M33 ' + (33+30*(i-1)) + 'h390 M' + (33+30*(i-1)) + ' 33v390'"/>
      <path class="diagonal" d="M33 33L423 423"/>
      <g v-for="row in matrix.rows" :key="row" class="moving"
        :style="pos(0, coord(positions.rows, row))" :class="{active: row === active}">
        <rect v-if="row === active" x="33" width="390" height="30" fill="#ffbd671a"/>
        <text x="15" y="21">{{ rowLabel(row) }}</text>
      </g>
      <g v-for="col in columns" :key="col" class="moving"
        :style="pos(coord(positions.columns, col), 0)"
        :class="{active: col === (hover?.col ?? byRow[active]?.key)}">
        <text x="15" y="22">{{ label(col) }}</text>
      </g>
      <g v-for="b in blocks" :key="b.id" class="moving block" role="button" tabindex="0"
        :class="{pivot: b.col === byRow[b.row].key, active: b.row === active, done: values?.[byRow[b.row].key] !== undefined}"
        :style="pos(coord(positions.columns, b.col), coord(positions.rows, b.row))"
        :aria-label="rowName(b.row) + ' × ' + label(b.col)"
        @mouseenter="inspect(b)" @focus="inspect(b)" @blur="inspect(null)" @click="open(b)"
        @keydown.enter.prevent="open(b)" @keydown.space.prevent="open(b)">
        <rect class="tile" x="1" y="1" width="28" height="28" rx="2"/>
        <template v-for="e in b.entries" :key="e.r*6+e.c">
          <rect v-if="value(e.values, frame)" class="coefficient"
            :x="b.width === 1 ? 10 : 3.5 + 4*e.c" :y="b.height === 1 ? 10 : 3.5 + 4*e.r"
            :width="b.width === 1 ? 10 : 3" :height="b.height === 1 ? 10 : 3" />
        </template>
      </g>
    </svg>
    <div class="matrix-info">
      <div class="key"><span>Pivot</span><span>Input</span><span>Active row</span></div>
      <output>{{ hover ? rowLabel(hover.row) + ' × ' + label(hover.col) + ' · ' + hover.height + ' × ' + hover.width + ' block' : status }}</output>
      <small>Rows are constraints · Columns are variables</small>
      <small>Select a block to see its coefficients.</small>
    </div>
    <dialog ref="dialog" aria-label="Matrix block coefficients" @close="inspect(null)"
      @click.self="dialog.close()">
      <div v-if="detail" class="detail">
        <button @click="dialog.close()" aria-label="Close coefficients">×</button>
        <h3>{{ rowName(detail.row) }} × {{ label(detail.col) }}</h3>
        <p>{{ detail.height }} × {{ detail.width }} coefficient block · Right-hand side b</p>
        <table>
          <thead><tr><th v-for="i in detail.width" :key="i">{{ label(detail.col) }}{{ detail.width > 1 ? '[' + i + ']' : '' }}</th><th>b</th></tr></thead>
          <tbody><tr v-for="(row, i) in blockValues" :key="i">
            <td v-for="(n,j) in row" :key="j" :class="{zero: !n}">{{ format(n) }}</td>
            <td>{{ format(value(matrix.rhs[detail.offset+i], sampleIndex)) }}</td>
          </tr></tbody>
        </table>
        <p>Spatial components use angular then linear order. The final column is the right-hand side for the entire row of blocks.</p>
      </div>
    </dialog>
  </section>
</template>

<style scoped>
.matrix { display: flex; flex-direction: column; position: absolute; inset: 0; padding: 54px 15px 16px; background: #0e1823; gap: 9px; }
.orders, .key { display: flex; gap: 5px; justify-content: center; }
.orders button { font-size: 12px; flex: 1; padding: 6px 2px; white-space: nowrap; }
.orders [aria-pressed=true] { background: #193939; color: var(--accent); border-color: #528e88; }
svg { width: 100%; min-height: 0; flex: 1; }
.grid { stroke: #2b3948; stroke-width: 1; }
.diagonal { stroke: #74869a; stroke-dasharray: 4 4; }
.moving { transition: transform .42s cubic-bezier(.3,.75,.25,1); }
text { fill: #c9d9e8; font: 18px Georgia,serif; text-anchor: middle; }
.active text { fill: #ffc47f; font-weight: bold; }
.block { cursor: pointer; outline: none; color: #83bdff; }
.tile { fill: #1c354f; stroke: #3d658c; }
.coefficient { fill: currentColor; pointer-events: none; }
.pivot { color: #82f4df; }
.pivot .tile { fill: #154440; stroke: #459589; }
.done .tile { stroke: var(--accent); stroke-width: 2; }
.active, .block:hover { color: #ffc47f; }
.active .tile { fill: #513b24; stroke: #ffc47f; }
.block:focus-visible .tile, .block:hover .tile { stroke: white; stroke-width: 2; }
.matrix-info { display: grid; gap: 4px; text-align: center; font-size: 11px; color: #a8bbcb; }
.matrix-info small { font-size: inherit; }
.key { gap: 14px; color: #c7d7e7; }
.key span::before { content: ''; display: inline-block; background: var(--accent); width: 8px; height: 8px; border-radius: 1px; margin-right: 5px; }
.key span:nth-child(2)::before { background: #83bdff; }
.key span:nth-child(3)::before { background: #ffc47f; }
output { font: 12px var(--mono); color: var(--accent); padding-block: 5px; }
dialog { margin: auto; padding: 0; width: min(610px, 95vw); border-radius: 12px; background: #101a25; color: #edf3f8; border: 1px solid #42566c; }
dialog::backdrop { background: #020911bb; }
.detail { padding: 22px; }
.detail button { float: right; padding: 3px 9px; font-size: 18px; }
h3 { margin: 2px 0 10px; }
p { font-size: 13px; line-height: 1.55; }
table { margin-block: 18px; }
td, th, th:first-child { text-align: center; }
td { color: var(--accent); }
.zero { color: #63788e; }
td:last-child, th:last-child { border-left: 1px solid #465569; color: #ffc47f; }
@media (prefers-reduced-motion: reduce) { .moving { transition: none; } }
@media (max-width: 600px) { .detail { padding: 12px; } table { font-size: 10px; } td,th { padding-inline: 1px; } }
@media (max-height: 740px) and (min-width: 901px) { .matrix-info small:last-child { display: none; } }
</style>
