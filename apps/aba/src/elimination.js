// Sparse block elimination on the conditioned GTDynamics equations.
// Numeric inputs are coefficients and right-hand sides, never QR solutions.
import { Vector3 } from 'three';
import { kinematics, intervals } from '../../rnea/src/dynamics.js';
import { displayValues } from '../../rnea/src/elimination.js';
import { allColumns, blockIndex, dimension, start } from '../../rnea/src/matrix.js';
import shared from '../../rnea/src/matrix.json' with { type: 'json' };
import { columns, condition, inputs, order, pivotRows } from './graph.js';

const read = (v, i) => Array.isArray(v) ? v[i % v.length] : v;
const zeros = (h, w) => Array.from({length: h}, () => Array(w).fill(0));

function assemble(sampleIndex) {
  const frame = sampleIndex % (intervals + 1);
  const rows = shared.rows.map((id, i) => ({
    id, blocks: {}, b: shared.rhs.slice(start(i), start(i+1)).map(v => read(v, sampleIndex)),
  }));
  for (const [r, c, data] of shared.entries) {
    const i = blockIndex(r), j = blockIndex(c), key = allColumns[j];
    const row = rows[i];
    const block = row.blocks[key] ??= zeros(row.b.length, dimension(key));
    block[r-start(i)][c-start(j)] = read(data, frame);
  }
  return Object.fromEntries(rows.map(row => [row.id, row]));
}

// W, A, E have identity or negative identity pivots. The torque equation
// acquires its scalar pivot d = Sᵀ Iᴬ S only after F and A are substituted.
function pivot(row, key) {
  const D = row.blocks[key], d = D[0][0];
  if (D.length !== dimension(key) || !Number.isFinite(d) || Math.abs(d) < 1e-12 ||
      D.some((line,i) => line.some((v,j) => v !== (i === j ? d : 0))))
    throw Error('Invalid ABA pivot for ' + key);
  return d;
}

// Substitution produces the Schur complement in the remaining equations.
// In particular, substituting R_i into W_{i-1} updates the parent inertia
// and its bias wrench together, without forming a joint-space mass matrix.
function substitute(target, source, key, d) {
  const B = target.blocks[key];
  delete target.blocks[key];
  for (const [col, C] of Object.entries(source.blocks)) {
    if (col === key) continue;
    const block = target.blocks[col] ??= zeros(B.length, dimension(col));
    for (let i = 0; i < B.length; ++i)
      for (let k = 0; k < C.length; ++k)
        for (let j = 0; j < C[k].length; ++j)
          block[i][j] -= B[i][k] * C[k][j] / d;
  }
  B.forEach((line,i) => line.forEach((v,k) => { target.b[i] -= v * source.b[k] / d; }));
}

export function eliminate(sampleIndex, count = order.length) {
  const graph = condition(), rows = assemble(sampleIndex), dag = [];
  const remaining = new Map(graph.factors.map(f => [f.id, f]));
  for (const [j, key] of order.slice(0, count).entries()) {
    const id = pivotRows[j], row = rows[id], factor = remaining.get(id);
    const d = pivot(row, key);
    remaining.delete(id);
    const parents = Object.keys(row.blocks).filter(k => k !== key);
    dag.push({ key, factor, parents, row, d });
    for (const target of remaining.values()) {
      const next = rows[target.id];
      if (!next.blocks[key]) continue;
      substitute(next, row, key, d);
      target.keys = Object.keys(next.blocks);
    }
  }
  // Elimination puts each assignment before its parents. Trace the requested
  // accelerations back to their inputs, then evaluate only those dependencies.
  const evaluation = [];
  if (!remaining.size) {
    const required = new Set(['a1', 'a2', 'a3', 'A1', 'A2', 'A3']);
    for (const assignment of dag) {
      if (required.has(assignment.key)) {
        evaluation.push(assignment);
        for (const parent of assignment.parents) required.add(parent);
      } else {
        graph.nodes[assignment.key].skipped = true;
      }
    }
    evaluation.reverse();
  }
  return { ...graph, factors: [...remaining.values()], dag, rows, evaluation };
}

export function evaluate(plan, state, options, count = plan.evaluation.length) {
  if (plan.factors.length || plan.dag.length !== order.length) throw Error('Incomplete ABA DAG');
  const raw = Object.fromEntries(inputs.map((k,j) => [k, [state.tau[j]]]));
  const values = {};
  for (const {key, parents, row, d} of plan.evaluation.slice(0, count)) {
    const x = row.b.slice();
    for (const parent of parents) {
      if (!raw[parent]) throw Error('Missing input ' + parent);
      row.blocks[parent].forEach((line,i) =>
        line.forEach((v,j) => { x[i] -= v * raw[parent][j]; }));
    }
    raw[key] = x.map(v => v / d);
    values[key] = x.length === 1 ? raw[key][0] :
      [new Vector3().fromArray(raw[key]), new Vector3().fromArray(raw[key], 3)];
  }
  const result = displayValues(kinematics(state, options), values);
  result.a = [values.a1, values.a2, values.a3];
  result.tau = state.tau;
  return result;
}

// The matrix viewer reads the same partially reduced rows as the DAG.
export function matrixData(plan) {
  const blocks = [], rhs = [];
  for (const row of Object.values(plan.rows)) {
    const offset = rhs.length;
    rhs.push(...row.b);
    for (const [col, block] of Object.entries(row.blocks)) {
      const entries = [];
      block.forEach((line,r) => line.forEach((v,c) => {
        if (Math.abs(v) > 1e-12) entries.push({ r, c, values: v });
      }));
      blocks.push({ id: row.id + '-' + col, row: row.id, col, offset,
        height: row.b.length, width: dimension(col), entries });
    }
  }
  return { rows: shared.rows, columns: [...columns, ...inputs], blocks, rhs };
}
