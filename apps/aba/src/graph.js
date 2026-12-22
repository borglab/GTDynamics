import { factorGraph } from '../../rnea/src/graph.js';
import { columns as inverse } from '../../rnea/src/matrix.js';

export const columns = inverse.map(k => k.replace('tau', 'a'));
export const inputs = ['tau1', 'tau2', 'tau3'];
export const order = [3, 2, 1].flatMap(i => ['F'+i, 'A'+i, 'a'+i, 'R'+i]).concat('A0');
export const pivotRows = [3, 2, 1].flatMap(i =>
  ['balance'+i, 'acceleration'+i, 'torque'+i, 'equivalence'+i]).concat('priorA0');
const full = factorGraph('full', false, true);
export const given = new Set(Object.keys(full.nodes).filter(k => !columns.includes(k) && !inputs.includes(k)));

// Use the same physical factor scopes as inverse dynamics. Motor commands
// stay symbolic until the completed DAG is evaluated.
export function condition() {
  const nodes = {}, factors = [];
  for (const key of [...columns, ...inputs]) {
    const i = Number(key.at(-1));
    const [x, dy] = { A: [100,0], a: [28,-60], R: [173,-60], F: [245,0], t: [379,0] }[key[0]];
    nodes[key] = { ...full.nodes[key], input: inputs.includes(key), x, y: 40 + i*120 + dy };
  }
  for (const f of full.factors) {
    const keys = f.keys.filter(k => !given.has(k));
    if (!keys.length || inputs.includes(f.i)) continue;
    const [x, dy] = { prior: [100,-30], acceleration: [100,-60], balance: [173,0],
      equivalence: [245,-60], torque: [319,0] }[f.kind];
    factors.push({ ...f, x, y: 40 + (f.kind === 'prior' ? 0 : f.i*120) + dy, keys });
  }
  return { nodes, factors, inputs, width: 406, height: 429 };
}
