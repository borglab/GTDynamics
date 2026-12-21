// From the repository root, after building rnea_export.
import { execFileSync } from 'node:child_process';
import { writeFileSync } from 'node:fs';
import { cases, intervals, sample } from '../src/dynamics.js';

// Share the exact inputs. Second differences amplify tiny differences
// between JS engines' implementations of the inverse kinematics.
const frames = Array.from({ length: intervals + 1 }, (_, frame) => sample(frame));
const input = cases.flatMap(({ gravity, push }) =>
  frames.map(({ q, v, a }) => {
    return [gravity, push, ...q.flatMap((x, i) => [x, v[i], a[i]])].join(' ');
  }));
const output = execFileSync(process.argv[2] || 'build/rnea_export', ['apps/rnea/native/arm.urdf'],
  { input: input.join('\n'), encoding: 'utf8' });
const rows = output.trim().split('\n').map(row => row.trim().split(/\s+/).map(Number));
if (rows.length !== input.length || rows.some(row => row.length !== 3 || !row.every(Number.isFinite)))
  throw Error('Incomplete native solve');
for (const [name, data] of [['motion', frames], ['torques', rows]]) {
  writeFileSync(new URL('../src/' + name + '.json', import.meta.url),
    '[\n' + data.map(row => JSON.stringify(row)).join(',\n') + '\n]\n');
}
