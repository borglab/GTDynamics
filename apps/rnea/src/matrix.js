// The native solver groups columns by quantity. Each wrench or acceleration
// contributes six scalars, each torque one. Rows follow the GTDynamics builders.
export const columns = ['A0','A1','A2','A3','F1','F2','F3','R1','R2','R3','tau1','tau2','tau3'];
// The shared physical system stores both scalar families. The last three
// columns in either tutorial's display are the free inputs to its DAG.
export const allColumns = [...columns, 'a1', 'a2', 'a3'];
export const size = 63;
export const dimension = key => /^(tau|a)/.test(key) ? 1 : 6;
export const blockIndex = i => i < 60 ? Math.floor(i / 6) : 10 + i - 60;
export const start = block => block < 10 ? 6 * block : 60 + block - 10;

// Match the actual C++ row scopes, including the robot's link traversal order,
// to constraint IDs. No assumption about link name or numeric ID ordering.
export function identifyRows(entries, factors, variables = columns) {
  const scopes = columns.map(() => new Set());
  for (const [r, c] of entries) scopes[blockIndex(r)].add(variables[blockIndex(c)]);
  const rows = scopes.map(scope => {
    const matches = factors.filter(f => {
      const keys = f.keys.filter(k => variables.includes(k));
      return keys.length === scope.size && keys.every(k => scope.has(k));
    });
    if (matches.length !== 1) throw Error('Unexpected native row scope ' + [...scope]);
    return matches[0].id;
  });
  if (new Set(rows).size !== factors.length) throw Error('Duplicate native row');
  return rows;
}

// Each elimination moves one equation and its frontal variable to the next
// diagonal position. Preserve the native order of the remaining rows/columns.
export function layout(rows, assignments, variables = columns) {
  const moveFirst = (original, keys) => [...keys, ...original.filter(k => !keys.includes(k))];
  return {
    rows: moveFirst(rows, assignments.map(a => a.factor.id)),
    columns: moveFirst(variables, assignments.map(a => a.key)),
  };
}

export function groupBlocks(matrix) {
  const blocks = new Map();
  for (const [r, c, values] of matrix.entries) {
    const i = blockIndex(r), j = blockIndex(c), row = matrix.rows[i], col = allColumns[j];
    const id = row + '-' + col;
    if (!blocks.has(id)) blocks.set(id, { id, row, col, offset: start(i),
      height: start(i+1) - start(i), width: dimension(col), entries: [] });
    blocks.get(id).entries.push({ r: r-start(i), c: c-start(j), values });
  }
  return [...blocks.values()];
}
