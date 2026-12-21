// From the repository root, after building rnea_export.
import { execFileSync } from 'node:child_process';
import { writeFileSync } from 'node:fs';
import { eliminate } from '../src/elimination.js';
import { identifyRows, size } from '../src/matrix.js';
import { cases, intervals, sample } from '../src/dynamics.js';

// Share the exact inputs. Second differences amplify tiny differences
// between JS engines' implementations of the inverse kinematics.
const frames = Array.from({ length: intervals + 1 }, (_, frame) => sample(frame));
const input = cases.flatMap(({ gravity, push }) =>
  frames.map(({ q, v, a }) => {
    return [gravity, push, ...q.flatMap((x, i) => [x, v[i], a[i]])].join(' ');
  }));
const output = execFileSync(process.argv[2] || 'build/rnea_export', ['apps/rnea/native/arm.urdf'],
  { input: input.join('\n'), encoding: 'utf8', maxBuffer: 16 * 1024 * 1024 });
const records = output.trim().split('\n').map(line => {
  const row = line.trim().split(/\s+/).map(Number);
  const offset = 3 + size;
  if (row.length <= offset || (row.length-offset) % 2 || !row.every(Number.isFinite))
    throw Error('Invalid native solve');
  const matrix = new Map();
  for (let i = offset; i < row.length; i += 2) matrix.set(row[i], row[i+1]);
  return { tau: row.slice(0, 3), b: row.slice(3, offset), matrix };
});
if (records.length !== input.length) throw Error('Incomplete native solve');

// Store each coefficient once if constant. Only the right-hand side changes
// across load cases for a given pose. Preserve the union of all sparse patterns.
const compact = values => values.every(v => v === values[0]) ? values[0] : values;
const indices = new Set(records.flatMap(record => [...record.matrix.keys()]));
const entries = [...indices].sort((a,b) => a-b).map(index => {
  const values = records.map(record => record.matrix.get(index) ?? 0);
  if (values.some((v,i) => v !== values[i % frames.length])) throw Error('Case-dependent matrix');
  return [Math.floor(index/size), index%size, compact(values.slice(0, frames.length))];
});
const rows = identifyRows(entries, eliminate(0).factors);
const rhs = Array.from({length: size}, (_, i) => compact(records.map(record => record.b[i])));
const lines = data => '[\n' + data.map(row => JSON.stringify(row)).join(',\n') + '\n]';
writeFileSync(new URL('../src/matrix.json', import.meta.url),
  '{"rows":' + JSON.stringify(rows) + ',\n"entries":' + lines(entries) + ',\n"rhs":' + lines(rhs) + '}\n');
for (const [name, data] of [['motion', frames], ['torques', records.map(record => record.tau)]]) {
  writeFileSync(new URL('../src/' + name + '.json', import.meta.url), lines(data) + '\n');
}
