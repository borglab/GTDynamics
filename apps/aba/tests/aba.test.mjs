import assert from 'node:assert/strict';
import test from 'node:test';
import { readFileSync } from 'node:fs';
import { typesetMath } from '../../shared/paper/mathPlugin.mjs';
import { cases, rnea } from '../../rnea/src/dynamics.js';
import { eliminate as inversePlan, evaluate as inverseEvaluate } from '../../rnea/src/elimination.js';
import { factors } from '../../rnea/src/lessons.js';
import frames from '../../rnea/src/motion.json' with { type: 'json' };
import drive from '../../rnea/src/torques.json' with { type: 'json' };
import matrix from '../../rnea/src/matrix.json' with { type: 'json' };
import { allColumns, layout } from '../../rnea/src/matrix.js';
import { given, inputs, order } from '../src/graph.js';
import { eliminate, evaluate, lessons, matrixData, reference } from '../src/tutorial.js';

test('forward lessons have equations and GTDynamics factors', () => {
  const html = typesetMath(readFileSync(new URL('../../rnea/src/steps.math.html', import.meta.url), 'utf8'));
  for (const step of lessons.steps) {
    assert(html.includes('id="' + step.equation + '"'));
    assert(factors[step.factor]);
  }
});

test('joint inertia is exposed by substitution and the parent inertia changes', () => {
  const initial = eliminate(0, 0), tip = eliminate(0, 2), inward = eliminate(0, 4);
  assert.equal(given.size, 15);
  assert.deepEqual(initial.rows.torque3.blocks.tau3, [[-1]]);
  assert(!initial.rows.torque3.blocks.a3);
  assert(tip.rows.torque3.blocks.a3[0][0] > 0);
  assert.notDeepEqual(initial.rows.balance2.blocks.A2, inward.rows.balance2.blocks.A2);
  assert(inward.rows.balance2.blocks.tau3);
});

test('each step eliminates a block while preserving the three free roots', () => {
  const plan = eliminate(0);
  const state = { q: frames[0].q, v: frames[0].v, tau: [2,3,4] };
  assert.deepEqual(plan.dag.map(a => a.key), order);
  for (let n = 0; n <= order.length; ++n) {
    const prefix = eliminate(0, n);
    assert.deepEqual(prefix.dag, plan.dag.slice(0, n));
    assert.equal(prefix.factors.length, order.length - n);
    assert.deepEqual(Object.keys(prefix.nodes).filter(k => prefix.nodes[k].input), inputs);
    for (const f of prefix.factors) {
      assert.deepEqual(new Set(f.keys), new Set(Object.keys(prefix.rows[f.id].blocks)));
      assert(f.keys.every(k => inputs.includes(k) || order.slice(n).includes(k)));
    }
    const { rows, columns, blocks } = matrixData(prefix);
    const sorted = layout(rows, prefix.dag, columns);
    assert.deepEqual(sorted.columns.slice(-3), inputs);
    for (const block of blocks) {
      const j = sorted.columns.indexOf(block.col);
      if (j < n) assert(sorted.rows.indexOf(block.row) <= j);
    }
    if (n < order.length) assert.throws(() => evaluate(prefix, state, cases[0]), /Incomplete/);
  }
  const expected = ['A0', 'a1', 'A1', 'a2', 'A2', 'a3', 'A3'];
  assert.deepEqual(plan.evaluation.map(a => a.key), expected);
  for (let n = 0; n <= expected.length; ++n) {
    const { values } = evaluate(plan, state, cases[0], n);
    assert.deepEqual(Object.keys(values), expected.slice(0, n));
  }
});

test('reuse each DAG with driven, zero and arbitrary torques, checking QR and inverse dynamics', () => {
  const inverse = inversePlan();
  let worst = 0, worstResidual = 0;
  const read = (v,i) => Array.isArray(v) ? v[i % v.length] : v;
  assert.equal(reference.length, 2 * cases.length * frames.length);
  for (const [c, options] of cases.entries()) {
    for (const [frame, {q, v}] of frames.entries()) {
      const index = c * frames.length + frame;
      const plan = eliminate(index);
      assert(plan.dag.filter(a => a.key.startsWith('a')).every(a => a.d > 0));
      for (const [mode, tau] of [drive[frame], [0,0,0], [1.25,-3.5,0.7]].entries()) {
        const { a, values } = evaluate(plan, { q, v, tau }, options);
        // Supply the skipped wrenches independently for the full residual check.
        const recovered = inverseEvaluate(inverse, { q, v, a }, options).values;
        for (const k of ['F1','F2','F3','R1','R2','R3']) {
          assert(!(k in values));
          values[k] = recovered[k];
        }
        const x = allColumns.flatMap(k => {
          if (inputs.includes(k)) return tau[inputs.indexOf(k)];
          return Array.isArray(values[k]) ? values[k].flatMap(v => v.toArray()) : values[k];
        });
        const residual = matrix.rhs.map(b => -read(b,index));
        for (const [i,j,data] of matrix.entries) residual[i] += read(data,frame) * x[j];
        worstResidual = Math.max(worstResidual, ...residual.map(Math.abs));
        const check = rnea({ q, v, a }, options);
        for (let j = 0; j < 3; j++) {
          assert(Math.abs(tau[j] - check.tau[j]) < 1e-10);
          if (mode < 2) worst = Math.max(worst,
            Math.abs(a[j] - reference[index + mode * cases.length * frames.length][j]));
        }
      }
    }
  }
  console.log('Max ABA vs QR acceleration difference (rad/s²)', worst);
  console.log('Max forward scalar residual', worstResidual);
  assert(worstResidual < 1e-10);
  assert(worst < 1e-9);
});
