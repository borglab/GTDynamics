import test from 'node:test';
import assert from 'node:assert/strict';
import { cases } from '../src/dynamics.js';
import { eliminate, evaluate } from '../src/elimination.js';
import { allColumns as columns, groupBlocks, identifyRows, layout, size } from '../src/matrix.js';
import matrix from '../src/matrix.json' with { type: 'json' };
import frames from '../src/motion.json' with { type: 'json' };

const { rows, entries, rhs } = matrix;
const blocks = groupBlocks(matrix);
const plan = eliminate();
const { dag } = plan;

test('row and column permutations expose every pivot and dependency without fill', () => {
  assert.deepEqual(identifyRows(entries, eliminate(0).factors, columns), rows);
  assert.equal(blocks.length, 30);
  assert(blocks.some(b => rows.indexOf(b.row) > columns.indexOf(b.col)));
  for (let n = 0; n <= dag.length; ++n) {
    const permuted = layout(rows, dag.slice(0, n), columns);
    assert.deepEqual(new Set(permuted.rows), new Set(rows));
    assert.deepEqual(new Set(permuted.columns), new Set(columns));
    for (let j = 0; j < n; ++j) {
      const { key, factor, parents } = dag[j];
      assert.equal(permuted.rows[j], factor.id);
      assert.equal(permuted.columns[j], key);
      const row = blocks.filter(b => b.row === factor.id);
      assert.deepEqual(new Set(row.map(b => b.col)), new Set([key, ...parents]));
      const pivot = row.find(b => b.col === key);
      assert.equal(pivot.width, pivot.height);
      assert(blocks.filter(b => b.col === key).every(b => permuted.rows.indexOf(b.row) <= j));
    }
  }
});

test('every DAG solution satisfies all 63 displayed linear equations', () => {
  const read = (v, i) => Array.isArray(v) ? v[i % v.length] : v;
  assert.equal(rhs.length, size);
  let max = 0;
  for (const [c, options] of cases.entries()) {
    for (const [frame, state] of frames.entries()) {
      const { values } = evaluate(plan, state, options);
      plan.inputs.forEach((key,j) => { values[key] = state.a[j]; });
      const x = columns.flatMap(key => typeof values[key] === 'number' ? [values[key]] :
        values[key].flatMap(v => v.toArray()));
      assert.equal(x.length, size + 3);
      const residual = rhs.map(b => -read(b, c*frames.length + frame));
      for (const [i, j, a] of entries) residual[i] += read(a, frame)*x[j];
      max = Math.max(max, ...residual.map(Math.abs));
    }
  }
  console.log('Max absolute scalar residual', max);
  assert(max < 1e-10);
});
