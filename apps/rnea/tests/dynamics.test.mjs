import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { typesetMath } from '../../shared/paper/mathPlugin.mjs';
import { cases, decompose, intervals, path, rnea, sample } from '../src/dynamics.js';
import { physics, inverse, factors } from '../src/lessons.js';
import frames from '../src/motion.json' with { type: 'json' };
import native from '../src/torques.json' with { type: 'json' };

test('every lesson has a valid equation and a native factor', () => {
  const html = typesetMath(readFileSync(new URL('../src/steps.math.html', import.meta.url), 'utf8'));
  for (const { equation, factor } of [...physics.steps, ...inverse.steps]) {
    assert(html.includes('id="' + equation + '"'));
    assert(factors[factor]);
    assert(html.includes('id="r-' + factor + '"'));
  }
});

test('world-frame RNEA agrees with direct QR at every sample', () => {
  assert.equal(frames.length, intervals + 1);
  assert.equal(native.length, cases.length * frames.length);
  let largest = 0;
  cases.forEach((options, index) => {
    for (let frame = 0; frame <= intervals; ++frame) {
      const state = frames[frame], result = rnea(state, options);
      assert.equal(state.t, sample(frame).t);
      assert(result.tip.distanceTo(path(state.t)) < 1e-12);
      const expected = native[index * (intervals + 1) + frame];
      result.tau.forEach((value, i) => { largest = Math.max(largest, Math.abs(value - expected[i])); });
    }
  });
  assert(largest < 1e-8, 'Max absolute torque difference ' + largest);
  console.log('Max absolute torque difference (N·m)', largest);
});

test('mass matrix symmetry, superposition and load direction', () => {
  for (let frame = 0; frame <= intervals; frame += 5) {
    const state = sample(frame), loaded = rnea(state, cases[1]), free = rnea(state, cases[0]);
    const { columns, inertia, bias, weight, load } = decompose(state, cases[1]);
    for (let i = 0; i < 3; ++i) {
      assert(columns[i][i] > 0);
      for (let j = 0; j < 3; ++j) assert(Math.abs(columns[i][j] - columns[j][i]) < 1e-12);
      const product = columns.reduce((sum, col, j) => sum + col[i] * state.a[j], 0);
      assert(Math.abs(product - inertia[i]) < 1e-12);
      assert(Math.abs(loaded.tau[i] - product - bias[i] - weight[i] - load[i]) < 1e-12);
      const arm = loaded.bodies[1];
      const { origin, axis } = loaded.bodies[i];
      const delta = i === 2 ? 0 : -arm.point.clone().sub(origin).cross(arm.external).dot(axis);
      assert(Math.abs(loaded.tau[i] - free.tau[i] - delta) < 1e-12);
    }
  }
});

test('opening pose matches the source presentation with the 30 N push', () => {
  const state = sample(0);
  const expected = [.813480568, 3.972472941, 2.645532448];
  rnea(state, cases[1]).tau.forEach((value, i) => assert(Math.abs(value - expected[i]) < 1e-6));
});

test('full graph has one variable per key and the correct local factor scopes', async () => {
  const { factorGraph } = await import('../src/graph.js');
  const full = factorGraph('full');
  assert.equal(Object.keys(full.nodes).length, 31);
  assert.equal(full.factors.length, 31);
  assert.equal(full.factors.filter(f => f.kind === 'prior').length, 13);
  for (const view of ['motion', 'dynamics', 'full']) {
    const graph = factorGraph(view);
    for (const f of graph.factors) {
      const original = full.factors.find(item => item.id === f.id);
      assert.deepEqual(f.keys, original.keys.filter(k => graph.nodes[k]));
    }
  }
  assert.deepEqual(full.factors.find(f => f.id === 'balance2').keys.sort(),
    ['A2','F2','R3','T2','V2','load']);
  assert.deepEqual(full.factors.find(f => f.id === 'balance3').keys.sort(),
    ['A3','F3','T3','V3']);
});

test('conditioning and sequential elimination produce the inverse dynamics DAG', async () => {
  const { eliminate, evaluate, given, inputs, order } = await import('../src/elimination.js');
  assert.equal(given.size, 15);
  const conditioned = eliminate(0);
  const variableDim = order.reduce((d, k) => d + (k.startsWith('tau') ? 1 : 6), 0);
  const constraintDim = conditioned.factors.reduce((d, f) => d + (f.kind === 'torque' ? 1 : 6), 0);
  assert.equal(variableDim, 63);
  assert.equal(constraintDim, variableDim);
  const plan = eliminate();
  assert.deepEqual(plan.dag.map(c => [c.key, ...c.parents]), [
    ['tau1','F1'], ['tau2','F2'], ['tau3','F3'],
    ['R1','F1'], ['F1','A1','R2'], ['R2','F2'], ['F2','A2','R3'],
    ['R3','F3'], ['F3','A3'], ['A3','A2','a3'], ['A2','A1','a2'], ['A1','A0','a1'], ['A0'],
  ]);
  for (let n = 0; n <= order.length; n++) {
    const prefix = eliminate(n);
    assert.equal(prefix.factors.length, 13 - n);
    assert.deepEqual(prefix.dag, plan.dag.slice(0, n));
    assert.deepEqual(Object.keys(prefix.nodes).sort(), [...order, ...inputs].sort());
    for (const f of prefix.factors) assert(f.keys.every(k => inputs.includes(k) || order.slice(n).includes(k)));
    if (n < order.length) assert.throws(() => evaluate(prefix, sample(0), cases[0]), /Incomplete/);
    const { values, tau } = evaluate(plan, sample(0), cases[0], n);
    assert.deepEqual(Object.keys(values), [...order].reverse().slice(0, n));
    assert.equal(tau.filter(Number.isFinite).length, Math.max(0, n - 10));
  }
  assert.throws(() => evaluate({ ...plan, dag: [...plan.dag].reverse() }, sample(0), cases[0]), /Missing parent/);
});

test('DAG back-substitution matches direct QR torques and world-frame accelerations and wrenches', async () => {
  const { eliminate, evaluate } = await import('../src/elimination.js');
  const plan = eliminate();
  let largest = 0;
  cases.forEach((options, index) => {
    for (let frame = 0; frame <= intervals; frame++) {
      const state = frames[frame];
      const result = evaluate(plan, state, options), reference = rnea(state, options);
      result.bodies.forEach((b, i) => {
        for (const key of ['alpha','comAcceleration','force','moment'])
          assert(b[key].distanceTo(reference.bodies[i][key]) < 1e-10);
        const expected = native[index * (intervals + 1) + frame][i];
        largest = Math.max(largest, Math.abs(result.tau[i] - expected));
      });
    }
  });
  assert(largest < 1e-8);
  console.log('Max DAG torque difference (N·m)', largest);
});
