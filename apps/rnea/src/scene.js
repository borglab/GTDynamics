import * as T from 'three';
import localLinks from 'virtual:rnea-links';
import { RobotViewport } from '../../shared/RobotViewport.js';
import { path, period } from './dynamics.js';

T.ColorManagement.enabled = true;

const V = (x, y, z) => new T.Vector3(x, y, z);
const shell = '#7a94bd', steel = '#babfc9', baseColor = '#727985', orange = '#ff9148';
const blue = '#60c5ff', gold = '#ffbc59', mint = '#64eed1';
const pi = Math.PI;

// Fine outlines keep the individual links and hinge faces legible in projection.
function mesh(group, geometry, color, at) {
  const m = new T.Mesh(geometry, new T.MeshStandardMaterial({
    color, metalness: .25, roughness: .56, side: T.DoubleSide,
  }));
  m.userData.finish = color;
  m.position.copy(at);
  // Draw a thin silhouette around the smooth curved sections.
  if (geometry.attributes.position.count > 1000) {
    const outline = new T.Mesh(geometry, new T.ShaderMaterial({
      side: T.BackSide,
      vertexShader: `void main() {
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position + 0.00085 * normal, 1.0);
      }`,
      fragmentShader: 'void main() { gl_FragColor = vec4(0.66, 0.75, 0.87, 1.0); }',
    }));
    m.add(outline);
  }
  group.add(m);
  const edge = new T.LineSegments(new T.EdgesGeometry(geometry, 32),
    new T.LineBasicMaterial({ color: '#d5e2fa', transparent: true, opacity: .7 }));
  m.add(edge);
  return m;
}
function box(group, color, size, at) {
  return mesh(group, new T.BoxGeometry(...size), color, at);
}
function cylinder(group, color, radius, height, at, vertical = false) {
  const m = mesh(group, new T.CylinderGeometry(radius, radius, height, 48), color, at);
  if (vertical) m.rotation.x = pi / 2;
  return m;
}
function bearing(group, at, vertical = false) {
  cylinder(group, shell, .026, .026, at, vertical);
  const axis = vertical ? V(0,0,1) : V(0,1,0);
  cylinder(group, steel, .010, .052, at, vertical);
  for (const side of [-1,1]) {
    cylinder(group, '#313b4b', .0065, .001, at.clone().addScaledVector(axis, side*.026), vertical);
  }
}

// Sweep a tapered, rounded rectangular section along a cubic centerline.
// Transport the section normal to avoid twists at inflection points.
function sweep(group, points, normal, width, depth) {
  const path = new T.CubicBezierCurve3(...points);
  const vertices = [], indices = [], rings = 56, sides = 24;
  const root = x => Math.sign(x) * Math.sqrt(Math.abs(x));
  for (let j = 0; j <= rings; ++j) {
    const t = j / rings, tangent = path.getTangent(t), center = path.getPoint(t);
    normal.addScaledVector(tangent, -normal.dot(tangent)).normalize();
    const binormal = tangent.clone().cross(normal);
    const waist = Math.sin(pi*t)**2;
    for (let k = 0; k < sides; ++k) {
      const a = 2*pi*k/sides;
      const v = center.clone()
        .addScaledVector(normal, width*(1-.325*waist)*root(Math.cos(a)))
        .addScaledVector(binormal, depth*(1-.22*waist)*root(Math.sin(a)));
      vertices.push(...v.toArray());
      if (!j) continue;
      const i = (j-1)*sides + k, n = (j-1)*sides + (k+1)%sides;
      indices.push(i, n, i+sides, n, n+sides, i+sides);
    }
  }
  const geometry = new T.BufferGeometry();
  geometry.setAttribute('position', new T.Float32BufferAttribute(vertices, 3));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  mesh(group, geometry, shell, V());
}

function makeArm(scene) {
  const base = new T.Group(), column = new T.Group(), upper = new T.Group(), forearm = new T.Group();
  scene.add(base, column, upper, forearm);
  if (localLinks) {
    const finishes = { base: baseColor, link: shell, axle: steel, hole: '#313b4b' };
    localLinks.forEach((parts, i) => {
      for (const { v, f, color } of parts) {
        const geometry = new T.BufferGeometry();
        geometry.setAttribute('position', new T.Float32BufferAttribute(v, 3));
        geometry.setIndex(f);
        geometry.computeVertexNormals();
        mesh([base, column, upper, forearm][i], geometry, finishes[color], V());
      }
    });
    return [column, upper, forearm];
  }
  box(base, baseColor, [.16, .16, .012], V(0, 0, -.006));
  cylinder(base, baseColor, .026, .072, V(0, 0, .036), true);
  bearing(column, V(), true);
  bearing(column, V(0, .057, .115));
  sweep(column, [V(), V(.044,.074,0), V(.032,.057,.065), V(0,.057,.115)],
    V(0,0,1), .020, .0085);
  bearing(upper, V());
  bearing(upper, V(.30, 0, 0));
  sweep(upper, [V(), V(.1,0,0), V(.2,0,0), V(.30,0,0)], V(0,0,1), .020, .0085);
  bearing(forearm, V());
  sweep(forearm, [V(), V(.065,0,.049), V(.123,-.057,0), V(.205,-.057,0)],
    V(0,0,1), .017, .007);
  box(forearm, shell, [.013, .014, .061], V(.211,-.057,0));
  for (const side of [-1, 1])
    box(forearm, shell, [.044, .014, .010], V(.237,-.057,side*.0255));
  return [column, upper, forearm];
}

// Curved arrows indicate signed motor torque about the actual joint axes.
function torqueArc(group, index, color) {
  const root = new T.Group();
  group.add(root);
  if (index === 0) root.position.z = .012;
  else { root.rotation.x = pi / 2; root.position.y = -.035; }
  const r = index === 0 ? .047 : .043, angle = 1.36*pi;
  const material = new T.MeshBasicMaterial({ color });
  root.add(new T.Mesh(new T.TorusGeometry(r, .0014, 8, 64, angle), material));
  const arrow = new T.Mesh(new T.ConeGeometry(.005, .013, 16), material);
  arrow.position.set(r*Math.cos(angle), r*Math.sin(angle), 0);
  arrow.rotation.z = angle;
  root.add(arrow);
  return root;
}

export function createScene(container, labels, colors) {
  container.dataset.geometry = localLinks ? 'local' : 'procedural';
  const viewport = new RobotViewport(container, {
    background: '#0e151e', fov: 13,
    controls: { minDistance: .8, maxDistance: 9 },
  });
  const { scene, camera, controls } = viewport;
  viewport.addStage({
    hemisphere: ['#effaff', '#9bb0ce', .91],
    key: { color: '#fff7ec', intensity: .89, position: [1, -3, 5] },
    fill: { color: '#c9ecff', intensity: .44, position: [-2, 2, 3] },
    ground: false, grid: false,
  });
  const groups = makeArm(scene);
  const highlight = new T.Color('#ff967e');
  const arcs = groups.map((g, i) => torqueArc(g, i, colors[i]));
  const frames = groups.map(g => {
    const frame = new T.AxesHelper(.10);
    frame.material.depthTest = false;
    frame.renderOrder = 3;
    g.add(frame);
    return frame;
  });
  const curve = new T.Line(new T.BufferGeometry().setFromPoints(
    Array.from({length: 161}, (_, i) => path(i * period / 160))),
    new T.LineDashedMaterial({ color: mint, dashSize: .009, gapSize: .006 }));
  curve.computeLineDistances();
  scene.add(curve);
  const dot = new T.Mesh(new T.SphereGeometry(.005, 20, 12), new T.MeshBasicMaterial({color: mint}));
  scene.add(dot);
  function arrow(color) {
    const helper = new T.ArrowHelper(V(0, 0, 1), V(), .3, color);
    scene.add(helper);
    for (const part of helper.children) {
      part.material.depthTest = false;
      part.renderOrder = 5;
    }
    return helper;
  }
  const linear = arrow(blue), angular = arrow(gold), load = arrow(orange);
  function setArrow(helper, point, direction) {
    helper.visible = !!direction && direction.lengthSq() > 1e-15;
    if (!helper.visible) return;
    helper.position.copy(point);
    helper.setDirection(direction.clone().normalize());
    helper.setLength(.105, .017, .010);
  }
  function positionLabels() {
    camera.updateMatrixWorld();
    labels.forEach((label, i) => {
      const p = groups[i].position.clone().project(camera);
      label.style.left = (1+p.x)*50 + '%';
      label.style.top = (1-p.y)*50 + '%';
      label.hidden = Math.abs(p.x) > 1 || Math.abs(p.y) > 1 || p.z > 1;
    });
  }
  function reset() {
    const distance = Math.max(1, .75/camera.aspect);
    viewport.cameraController.lookAt(V(-.11, .037, .255), V(3.04, .65, 1.39).multiplyScalar(distance));
    positionLabels();
    viewport.render();
  }
  // Preserve the orbit while keeping the silhouette inside a narrow column.
  let framing = Math.max(1, .75 / camera.aspect);
  viewport.onResize = () => {
    const next = Math.max(1, .75 / camera.aspect);
    camera.position.sub(controls.target).multiplyScalar(next / framing).add(controls.target);
    framing = next;
    controls.update();
    positionLabels();
  };
  controls.addEventListener('change', positionLabels);
  reset();

  function update(result, state, lesson, gravity, column) {
    const { view, link } = lesson, { bodies, tip, tau } = result;
    dot.position.copy(tip);
    curve.visible = ['path', 'terms', 'mass'].includes(view);
    const target = view === 'mass' ? column : link - 1;
    groups.forEach((g, i) => {
      const b = bodies[i];
      g.position.copy(b.origin);
      g.quaternion.copy(b.rotation);
      const focused = target >= 0 && i === target;
      g.traverse(child => {
        if (!child.isMesh || !child.material.isMeshStandardMaterial) return;
        child.material.emissive.setHex(focused ? 0x653324 : 0);
        child.material.color.set(child.userData.finish);
        if (focused) child.material.color.lerp(highlight, .65);
        else if (target >= 0) child.material.color.multiplyScalar(.42);
      });
      frames[i].position.copy(b.radius).applyQuaternion(b.rotation.clone().invert());
      frames[i].visible = view === 'frames' || (view === 'frame' && i === target);
      arcs[i].visible = (['path', 'terms', 'torque'].includes(view) &&
        (target < 0 || i === target) && Math.abs(tau[i]) > 1e-10) || (view === 'mass' && i === target);
      arcs[i].scale.y = view === 'mass' || tau[i] >= 0 ? 1 : -1;
      arcs[i].rotation.z = i === 0 ? -.7 : -.4;
    });
    const b = bodies[target] || bodies[0];
    const relative = b.axis.clone().multiplyScalar(state.v[target] || 0);
    const tangent = relative.clone().cross(b.radius);
    let v, w, at = b.com;
    switch (view) {
      case 'gravity': at = V(0, -.10, .18); v = V(0, 0, -gravity); break;
      case 'screw': w = b.axis; v = w.clone().cross(b.radius); break;
      case 'carry': v = b.comVelocity.clone().sub(tangent); w = b.omega.clone().sub(relative); break;
      case 'relative': v = tangent; w = relative; break;
      case 'velocity': v = b.comVelocity; w = b.omega; break;
      case 'acceleration': v = b.comAcceleration; w = b.alpha; break;
      case 'joint-acceleration':
        w = b.axis.clone().multiplyScalar(state.a[target]);
        v = w.clone().cross(b.radius);
        break;
      case 'reaction': {
        const child = bodies[lesson.reactionJoint ?? 2];
        // ABA recovers the parent reaction before the child wrench.
        const reaction = result.values?.['R' + (target + 1)];
        if (reaction) {
          const parent = bodies[target - 1];
          at = parent?.com ?? V(0, 0, 0);
          w = reaction[0].clone(); v = reaction[1].clone();
          if (parent) { w.applyQuaternion(parent.rotation); v.applyQuaternion(parent.rotation); }
        } else {
          at = child.origin; v = child.force.clone().negate(); w = child.moment.clone().negate();
        }
        break;
      }
      case 'force': at = b.origin; v = b.force; w = b.moment; break;
    }
    setArrow(linear, at, v);
    setArrow(angular, at, w);
    setArrow(load, bodies[1].point, view === 'mass' ? null : bodies[1].external);
    positionLabels();
    viewport.render();
  }
  return { update, reset, dispose: () => {
    controls.removeEventListener('change', positionLabels);
    viewport.dispose();
  }};
}
