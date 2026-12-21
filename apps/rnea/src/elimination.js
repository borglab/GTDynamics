import { Quaternion, Vector3 } from 'three';
import { kinematics, links } from './dynamics.js';
import { factorGraph } from './graph.js';

export const order = ['tau1','tau2','tau3', 'R1','F1','R2','F2','R3','F3', 'A3','A2','A1','A0'];
const full = factorGraph('full');
export const inputs = ['a1', 'a2', 'a3'];
export const given = new Set(Object.keys(full.nodes).filter(key => /^(q|v|T|V|load)/.test(key)));

// Substitute the known blocks into the full graph. Use the compact drawing
// coordinates, but derive all remaining scopes from the original factors.
function condition() {
  const layout = factorGraph('dynamics');
  const nodes = Object.fromEntries(order.map(k => [k, { ...layout.nodes[k], x: layout.nodes[k].x + 54 }]));
  for (const [j, key] of inputs.entries()) {
    nodes[key] = { ...full.nodes[key], input: true, x: 24, y: layout.nodes['A'+(j+1)].y - 52 };
  }
  const factors = [];
  for (const f of full.factors) {
    const keys = f.keys.filter(k => !given.has(k));
    if (!keys.length || inputs.includes(f.i)) continue;
    const { x, y } = layout.factors.find(item => item.id === f.id);
    factors.push({ ...f, x: x + 54, y, keys });
  }
  return { ...layout, width: layout.width + 54, nodes, factors, inputs };
}

// This ordering always exposes a single square, nonsingular frontal block.
// Solving that factor for the frontal leaves no separator factor (no fill).
export function eliminate(count = order.length) {
  const graph = condition(), dag = [];
  for (const key of order.slice(0, count)) {
    const incident = graph.factors.filter(f => f.keys.includes(key));
    if (incident.length !== 1) throw Error('Expected a leaf at ' + key);
    const [factor] = incident;
    dag.push({ key, factor, parents: factor.keys.filter(k => k !== key) });
    graph.factors.splice(graph.factors.indexOf(factor), 1);
  }
  return { ...graph, dag };
}

const cross = (a, b) => new Vector3().crossVectors(a, b);
const rotate = (v, q) => v.clone().applyQuaternion(q);
const base = { rotation: new Quaternion(), com: new Vector3() };

// Evaluate the affine COM-frame assignments. A spatial pair stores angular
// then linear components for A, and moment then force for F and R.
function solve({ factor, parents }, values, bodies, state, gravity) {
  if (factor.kind === 'prior') return [new Vector3(), new Vector3()];
  const j = factor.i - 1, link = links[j], b = bodies[j], p = bodies[j-1] ?? base;
  const local = b.rotation.clone().invert(), offset = b.com.clone().sub(p.com);
  const w = rotate(b.omega, local), u = rotate(b.comVelocity, local);
  const s = link.axis, l = cross(s, link.com);
  const [first, second] = parents.map(k => values[k]);
  switch (factor.kind) {
    case 'acceleration': {
      const alpha = rotate(first[0], p.rotation);
      const linear = rotate(first[1], p.rotation).add(cross(alpha, offset));
      return [
        rotate(alpha, local).addScaledVector(s, second).addScaledVector(cross(w, s), state.v[j]),
        rotate(linear, local).addScaledVector(l, second)
          .addScaledVector(cross(u, s).add(cross(w, l)), state.v[j]),
      ];
    }
    case 'balance': {
      const external = rotate(b.external, local);
      const lever = rotate(b.point.clone().sub(b.com), local);
      const moment = first[0].clone().multiply(link.inertia)
        .add(cross(w, w.clone().multiply(link.inertia))).sub(cross(lever, external));
      const force = first[1].clone().add(cross(w, u))
        .add(rotate(new Vector3(0, 0, gravity), local)).multiplyScalar(link.mass).sub(external);
      if (second) { moment.sub(second[0]); force.sub(second[1]); }
      return [moment, force];
    }
    case 'equivalence': {
      const parent = p.rotation.clone().invert();
      const force = rotate(first[1], b.rotation).negate();
      const moment = rotate(first[0], b.rotation).negate().add(cross(offset, force));
      return [rotate(moment, parent), rotate(force, parent)];
    }
    case 'torque': return s.dot(first[0]) + l.dot(first[1]);
    default: throw Error('Unknown assignment ' + factor.id);
  }
}

export function evaluate(plan, state, options, count = order.length) {
  if (plan.factors.length || plan.dag.length !== order.length) throw Error('Incomplete DAG');
  const result = kinematics(state, options), values = {};
  const available = Object.fromEntries(inputs.map((k,j) => [k, state.a[j]]));
  for (const assignment of plan.dag.slice().reverse().slice(0, count)) {
    const { key, parents } = assignment;
    if (parents.some(k => !(k in available))) throw Error('Missing parent for ' + key);
    values[key] = available[key] = solve(assignment, available, result.bodies, state, options.gravity);
  }
  return displayValues(result, values);
}

export function displayValues(result, values) {
  // Convert only available results to the world coordinates used by the viewer.
  result.bodies.forEach((b, j) => {
    const i = j + 1, A = values['A'+i], F = values['F'+i];
    if (A) {
      b.alpha = rotate(A[0], b.rotation);
      b.comAcceleration = rotate(A[1], b.rotation).add(cross(b.omega, b.comVelocity));
    }
    if (F) {
      b.force = rotate(F[1], b.rotation);
      b.moment = rotate(F[0], b.rotation).add(cross(b.radius, b.force));
    }
    result.tau[j] = values['tau'+i];
  });
  return { ...result, values };
}
