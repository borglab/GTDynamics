// From the repository root, after building rnea_export.
import { execFileSync } from 'node:child_process';
import { writeFileSync } from 'node:fs';
import { cases, intervals, sample } from '../src/dynamics.js';
import { eliminate } from '../src/elimination.js';
import { columns, identifyRows, size } from '../src/matrix.js';
import * as aba from '../../aba/src/graph.js';

// Use identical inputs across JS engines. Second differences amplify small
// variations in the trigonometric functions used for inverse kinematics.
const frames = Array.from({ length: intervals + 1 }, (_, frame) => sample(frame));
const compact = values => values.every(v => v === values[0]) ? values[0] : values;
const lines = data => '[\n' + data.map(row => JSON.stringify(row)).join(',\n') + '\n]';
const save = (path, text) => writeFileSync(new URL(path, import.meta.url), text + '\n');

function record(forward, drive) {
  const input = (forward ? cases.concat(cases) : cases).flatMap(({ gravity, push }, c) =>
    frames.map(({ q, v, a }, frame) => {
      const known = forward ? (c < cases.length ? drive[frame] : [0,0,0]) : a;
      return [gravity, push, ...q.flatMap((x, i) => [x, v[i], known[i]])].join(' ');
    }));
  const args = ['apps/rnea/native/arm.urdf'];
  if (forward) args.push('--forward');
  const output = execFileSync(process.argv[2] || 'build/rnea_export', args,
    { input: input.join('\n'), encoding: 'utf8', maxBuffer: 32 * 1024 * 1024 });
  const records = output.trim().split('\n').map(line => {
    const row = line.trim().split(/\s+/).map(Number);
    const offset = 3 + size;
    if (row.length <= offset || (row.length-offset) % 2 || !row.every(Number.isFinite))
      throw Error('Invalid native solve');
    const matrix = new Map();
    for (let i = offset; i < row.length; i += 2) matrix.set(row[i], row[i+1]);
    return { joint: row.slice(0, 3), b: row.slice(3, offset), matrix };
  });
  if (records.length !== input.length) throw Error('Incomplete native solve');
  const indices = new Set(records.flatMap(record => [...record.matrix.keys()]));
  const entries = [...indices].sort((a,b) => a-b).map(index => {
    const values = records.map(record => record.matrix.get(index) ?? 0);
    if (values.some((v,i) => v !== values[i % frames.length])) throw Error('Case-dependent matrix');
    return [Math.floor(index/size), index%size, compact(values.slice(0, frames.length))];
  });
  const rows = identifyRows(entries, forward ? aba.condition().factors : eliminate(0).factors,
    forward ? aba.columns : columns);
  const rhs = Array.from({length: size}, (_, i) => compact(records.map(record => record.b[i])));
  return { rows, entries, rhs, outputs: records.map(record => record.joint) };
}

const inverse = record(false);
const forward = record(true, inverse.outputs);
// Both native assemblies must agree on the shared spatial coefficients.
// Only the three scalar columns and the RHS change under conditioning.
const spatial = data => data.entries.filter(([,col]) => col < 60);
if (JSON.stringify(spatial(inverse)) !== JSON.stringify(spatial(forward)) ||
    JSON.stringify(inverse.rows) !== JSON.stringify(forward.rows)) throw Error('Inconsistent shared equations');
save('../src/motion.json', lines(frames));
save('../src/torques.json', lines(inverse.outputs));
save('../../aba/src/accelerations.json', lines(forward.outputs));
// Reunite the two sets of Jacobian columns into one 63 × 66 physical
// system. A zero motor command gives the RHS before either input is bound.
const entries = inverse.entries.concat(forward.entries.filter(([,col]) => col >= 60)
  .map(([r,c,v]) => [r,c+3,v]));
const rhs = forward.rhs.map(data => {
  if (!Array.isArray(data)) return data;
  const zeroDrive = data.slice(inverse.outputs.length);
  return compact(zeroDrive.every((v,i) => v === zeroDrive[i % frames.length])
    ? zeroDrive.slice(0, frames.length) : zeroDrive);
});
save('../src/matrix.json', '{"rows":' + JSON.stringify(inverse.rows) +
  ',\n"entries":' + lines(entries) + ',\n"rhs":' + lines(rhs) + '}');
