export const factorSymbols = { pose: 'P', twist: 'V', acceleration: 'A', balance: 'W', equivalence: 'E', torque: 'τ' };

// One time slice. F_i is the wrench on child i and R_i is the reaction
// on its parent, both at their respective centers of mass.
export function factorGraph(view, compact = false, forward = false) {
  const full = view === 'full', motion = view !== 'dynamics', forces = view !== 'motion';
  const nodes = {}, factors = [];
  const sub = i => '₀₁₂₃'[i];
  const x = full ? [55, 205, 355, 495, 635, 755, 875]
    : motion ? [42, 166, 290] : [0, 0, 35, 111, 190, 257, 324];
  // Give the full graph taller rows and larger hit targets in the sidebar.
  const tall = full && compact;
  const row = tall ? 346 : full ? 200 : 104, start = tall ? 76 : full ? 62 : 38;
  function node(key, label, x, y) { nodes[key] = { key, label, x, y }; }
  function add(kind, i, x, y, keys) {
    factors.push({ kind, label: factorSymbols[kind] ?? '', i, x, y, keys, id: kind + i });
  }
  function prior(key, dx, dy) {
    const { x, y } = nodes[key];
    add('prior', key, x + dx, y + dy, [key]);
  }
  for (let i = 0; i <= 3; i++) {
    const y = start + row*i, mid = y - row/2, p = i-1;
    const T = 'T'+i, V = 'V'+i, A = 'A'+i, F = 'F'+i, R = 'R'+i, tau = 'tau'+i;
    const q = 'q'+i, v = 'v'+i, a = 'a'+i;
    node(A, 'A'+sub(i), x[2], y);
    if (motion) {
      node(T, 'T'+sub(i), x[0], y);
      node(V, 'V'+sub(i), x[1], y);
    }
    if (!i) {
      for (const key of motion ? [T,V,A] : [A]) prior(key, 0, tall ? -54 : -30);
      continue;
    }
    if (motion) {
      for (const [j, key] of [q,v,a].entries()) {
        node(key, ['q','q̇','q̈'][j]+sub(i), x[j]+(full ? 68 : 51), mid-(tall ? 32 : 14));
        if (!forward || key !== a) prior(key, 0, tall ? -54 : -29);
      }
      add('pose', i, x[0], mid, ['T'+p, T, q]);
      add('twist', i, x[1], mid, ['V'+p, V, q, v]);
    }
    add('acceleration', i, x[2], mid, ['A'+p, A, ...(motion ? [q,v,a,V] : [])]);
    if (forces) {
      node(F, 'F'+sub(i), x[4], y);
      node(R, 'R'+sub(i), x[3], mid);
      node(tau, 'τ'+sub(i), x[6], y);
      if (forward) prior(tau, 0, tall ? -54 : -29);
      add('equivalence', i, x[4], mid, [F,R,...(full ? [q] : [])]);
      add('balance', i, x[3], y, [A,F,...(i < 3 ? ['R'+(i+1)] : []),
        ...(full ? [T,V] : []), ...(i === 2 ? ['load'] : [])]);
      add('torque', i, x[5], y, [F, tau]);
    }
  }
  if (forces) {
    node('load', 'Fₑ', x[3] + (full ? 70 : -38), start + 2*row + (tall ? 64 : 32));
    prior('load', tall ? 56 : full ? 32 : 0, full ? 0 : 29);
  }
  return { nodes, factors, width: full ? 932 : 362, height: start + 3*row + (full ? 58 : 30) };
}

export function edge(f, node, tall = false) {
  const { x, y } = f, { x: u, y: v, key } = node;
  const line = 'M' + x + ' ' + y;
  if (f.kind === 'equivalence' && key.startsWith('a'))
    return line + ' Q' + (x-86) + ' ' + (y+68) + ' ' + u + ' ' + v;
  if (f.kind === 'torque' && key.startsWith('A'))
    return line + ' Q' + (x-94) + ' ' + (y+(y===v ? 44 : -44)) + ' ' + u + ' ' + v;
  if (f.kind === 'torque' && key.startsWith('a'))
    return line + ' Q' + (x-165) + ' ' + (y+18) + ' ' + u + ' ' + v;
  if (tall && f.kind === 'equivalence' && key.startsWith('q'))
    return line + ' C' + (x-105) + ' ' + (y-165) + ' ' + (u+110) + ' ' + (y-165) + ' ' + u + ' ' + v;
  if (tall && f.kind === 'acceleration' && key.startsWith('q'))
    return line + ' Q' + (x-90) + ' ' + (y+116) + ' ' + u + ' ' + v;
  if (f.kind === 'balance' && /^[TV]/.test(key))
    return line + ' Q' + (x-100) + ' ' + (y+(key[0] === 'T' ? 82 : 49)) + ' ' + u + ' ' + v;
  if (f.kind === 'equivalence' && key.startsWith('q'))
    return line + ' C' + (x-80) + ' ' + (y-80) + ' ' + (u+90) + ' ' + (y-80) + ' ' + u + ' ' + v;
  if (f.kind === 'acceleration' && key.startsWith('q'))
    return line + ' Q' + (x-110) + ' ' + (y+52) + ' ' + u + ' ' + v;
  if (f.kind === 'acceleration' && key.startsWith('V'))
    return line + ' Q' + (x-30) + ' ' + v + ' ' + u + ' ' + v;
  return line + ' L' + u + ' ' + v;
}
