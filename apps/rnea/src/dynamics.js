// Independent Newton–Euler recursion in world coordinates. SI units throughout.
import { Quaternion, Vector3 } from 'three';

export const period = 4;
export const intervals = 240;
export const cases = [
  { gravity: 9.81, push: 0 }, { gravity: 9.81, push: 30 },
  { gravity: 0, push: 0 }, { gravity: 0, push: 30 },
];
const zero = [0, 0, 0];
const vector = (x, y, z) => new Vector3(x, y, z);
const cross = (a, b) => new Vector3().crossVectors(a, b);
// RobotMechanicsLab 3R arm, re-expressed in parallel XYZ frames at zero
// configuration. Each span runs between the actual (offset) hinge centers.
export const links = [
  { axis: vector(0, 0, 1), span: vector(0, .083, .115), mass: 5,
    com: vector(.0121, .0477, .0394), inertia: vector(.012, .012, .006) },
  { axis: vector(0, -1, 0), span: vector(.30, -.026, 0), mass: 4,
    com: vector(.15, 0, 0), inertia: vector(.003, .030, .030) },
  { axis: vector(0, -1, 0), span: vector(.257, -.057, 0), mass: 2.5,
    com: vector(.10842965979819, -.033605376, .01577879794845), inertia: vector(.0015, .014, .014) },
];
const pushAxis = vector(.7854113652218391, .5848363913046567, .20271996148902824);

export function path(t) {
  // Begin at the presentation's example pose, 3.85 s into the cycle.
  const u = 2 * Math.PI * (t + 3.85) / period;
  return vector(-.30 + .09*Math.sin(u), .16 + .12*Math.sin(u), .42 + .10*Math.sin(2*u));
}

function angles(t) {
  const { x, y, z } = path(t);
  const r = Math.hypot(x, y), h = z - .20;
  const a = links[1].span.x, b = links[2].span.x;
  const elbow = -Math.acos((r*r + h*h - a*a - b*b) / (2*a*b));
  const shoulder = Math.atan2(h, r) - Math.atan2(b * Math.sin(elbow), a + b * Math.cos(elbow));
  return [Math.atan2(y, x), shoulder, elbow];
}

export function sample(frame) {
  const t = frame * period / intervals, dt = .0001;
  const q = angles(t), before = angles(t - dt), after = angles(t + dt);
  return {
    t, q,
    v: q.map((_, i) => (after[i] - before[i]) / (2 * dt)),
    a: q.map((x, i) => (after[i] - 2*x + before[i]) / (dt*dt)),
  };
}

// Only the prescribed quantities. No accelerations, wrenches or motor torques.
export function kinematics({ q, v }, { push }) {
  let origin = vector(0, 0, .085), rotation = new Quaternion();
  let omega = vector(), velocity = vector();
  const bodies = links.map((link, i) => {
    const axis = link.axis.clone().applyQuaternion(rotation);
    rotation = rotation.clone().multiply(new Quaternion().setFromAxisAngle(link.axis, q[i]));
    omega = omega.clone().addScaledVector(axis, v[i]);
    const span = link.span.clone().applyQuaternion(rotation);
    const radius = link.com.clone().applyQuaternion(rotation);
    const com = origin.clone().add(radius);
    const comVelocity = velocity.clone().add(cross(omega, radius));
    const external = pushAxis.clone().multiplyScalar(i === 1 ? push : 0);
    const point = origin.clone().add(vector(.22, 0, 0).applyQuaternion(rotation));
    const body = { origin, rotation, axis, omega, com, comVelocity, span, radius, external, point };
    origin = origin.clone().add(span);
    velocity = velocity.clone().add(cross(omega, span));
    return body;
  });
  return { bodies, tip: origin, tau: [undefined, undefined, undefined] };
}

export function rnea(state, options) {
  const { v, a } = state, { gravity } = options;
  const { bodies, tip } = kinematics(state, options);
  let alpha = vector(), acceleration = vector();
  bodies.forEach((body, i) => {
    const link = links[i];
    const { rotation, omega, axis, radius, span } = body;
    alpha = alpha.clone().addScaledVector(axis, a[i]).addScaledVector(cross(omega, axis), v[i]);
    const at = r => acceleration.clone().add(cross(alpha, r)).add(cross(omega, cross(omega, r)));
    const comAcceleration = at(radius);
    const required = comAcceleration.clone().add(vector(0, 0, gravity)).multiplyScalar(link.mass);
    const I = w => w.clone().applyQuaternion(rotation.clone().invert())
      .multiply(link.inertia).applyQuaternion(rotation);
    const spin = I(alpha).add(cross(omega, I(omega)));
    Object.assign(body, { alpha, comAcceleration, required, spin });
    acceleration = at(span);
  });

  let force = vector(), moment = vector();
  for (let i = 2; i >= 0; --i) {
    const b = bodies[i];
    const { external } = b;
    const lever = b.point.clone().sub(b.origin);
    // Shift the distal wrench to this joint, add local demand and subtract the load.
    moment = moment.clone().add(cross(b.span, force)).add(b.spin)
      .add(cross(b.radius, b.required)).sub(cross(lever, external));
    force = force.clone().add(b.required).sub(external);
    Object.assign(b, { force, moment });
  }
  return { bodies, tip, tau: bodies.map(b => b.moment.dot(b.axis)) };
}

export function decompose(state, options) {
  const call = (v, a, gravity = 0, push = 0) => rnea({ q: state.q, v, a }, { gravity, push }).tau;
  const columns = zero.map((_, j) => call(zero, zero.map((_, i) => +(i === j))));
  return {
    columns, inertia: call(zero, state.a), bias: call(state.v, zero),
    weight: call(zero, zero, options.gravity), load: call(zero, zero, 0, options.push),
  };
}
