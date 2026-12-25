// An animated explainer of a general robot arm (not the one in this project).
// Everything on screen is a function of the time on the narration's clock, so it
// can be played, paused and scrubbed. It is illustration, not simulation.
import * as THREE from 'three';
import { duration, lines } from '../lib/narration';
import { createStage, reducedMotion } from '../lib/stage';

const INK = 0x1d1d1b;
const PAPER = 0xcdc6be;
const EMBER = 0xc03f13;
const BLUE = 0x1547c9;
const STEEL = 0xb9bec4;
const WHITE = 0xeeeee8;

const H = 0.11; // shoulder height
const L1 = 0.14;
const L2 = 0.12;
const TOOL = 0.1; // wrist pitch axis to the grasp point
const rad = Math.PI / 180;

const clamp = (x: number) => Math.min(1, Math.max(0, x));
/** 0 to 1 as `t` goes from `a` to `b`, eased at both ends. */
const ramp = (t: number, a: number, b: number) => {
  const x = clamp((t - a) / (b - a));
  return x * x * (3 - 2 * x);
};
/** Like `ramp`, but overshoots a little before settling. */
const pop = (t: number, at: number, length = 0.6) => {
  const x = clamp((t - at) / length) - 1;
  return t <= at ? 0 : 1 + 2.7 * x ** 3 + 1.7 * x ** 2;
};
const window_ = (t: number, a: number, b: number, fade = 0.6) =>
  ramp(t, a, a + fade) * (1 - ramp(t, b - fade, b));
const mix = (a: number, b: number, x: number) => a + (b - a) * x;

// ---------------------------------------------------------------- the pose

interface Pose {
  yaw: number;
  shoulder: number;
  elbow: number;
  roll: number;
  pitch: number;
  roll2: number;
  grip: number; // gap between the fingers
}

// time, yaw, shoulder, elbow, roll, pitch, roll2, grip (degrees and metres)
const KEYS: number[][] = [
  [0, 0, 55, -50, 0, 0, 0, 0.05],
  [4.6, 0, 55, -50, 0, 0, 0, 0.05],
  [5.4, 0, 12, -30, 0, 0, 0, 0.05],
  [9.6, 0, 12, -30, 0, 0, 0, 0.05],
  [12.4, 0, 72, -62, 0, 0, 0, 0.05],
  [13.6, 0, 100, -110, 0, 0, 0, 0.05],
  [14.8, 0, 35, -15, 0, 0, 0, 0.05],
  [16, 0, 80, -95, 0, 0, 0, 0.05],
  [18, 0, 55, -55, 0, 0, 0, 0.05],
  [19.5, 0, 95, -80, 0, 0, 0, 0.05],
  [21.7, 0, 45, -40, 0, 0, 0, 0.05],
  [22.8, 0, 100, -30, 0, 0, 0, 0.05],
  [23.9, 0, 50, -95, 0, 0, 0, 0.05],
  [24.8, 0, 70, -75, 0, 0, 0, 0.05],
  [26, 50, 70, -75, 0, 0, 0, 0.05],
  [28, -20, 70, -75, 0, -20, 0, 0.05],
  [31.4, 0, 45, -55, 0, -55, 0, 0.05],
  [32.4, 0, 70, -80, 0, -70, 0, 0.07],
  [34, 0, 40, -71, 0, -59, 0, 0.07],
  [34.6, 0, 40, -71, 0, -59, 0, 0.03],
  [35.3, 0, 82, -80, 0, -40, 0, 0.03],
  [35.6, 0, 82, -80, 0, -40, 0, 0.03],
  [36.4, 0, 14, -52, 0, -12, 0, 0.06],
  [37.7, 0, 14, -52, 0, -12, 0, 0.06],
  [39.4, 0, 78, -78, 0, -30, 0, 0.05],
  [45.2, 0, 78, -78, 0, -30, 0, 0.05],
  [52.8, 0, 78, -78, 0, -30, 0, 0.05],
  [54, 0, 96, -60, 0, -20, 0, 0.06],
  [57, 0, 80, -70, 0, -30, 0, 0.05],
];

function keyed(t: number): Pose {
  let i = 0;
  while (i < KEYS.length - 2 && t > KEYS[i + 1]![0]!) i++;
  const a = KEYS[i]!;
  const b = KEYS[i + 1]!;
  const x = ramp(t, a[0]!, b[0]!);
  const at = (k: number) => mix(a[k]!, b[k]!, x);
  return {
    yaw: at(1) * rad,
    shoulder: at(2) * rad,
    elbow: at(3) * rad,
    roll: at(4) * rad,
    pitch: at(5) * rad,
    roll2: at(6) * rad,
    grip: at(7),
  };
}

/** Joint angles that put the grasp point at `p`, pointing `tilt` from level. */
function reachFor(p: THREE.Vector3, tilt: number) {
  const r = Math.hypot(p.x, p.y) - TOOL * Math.cos(tilt);
  const z = p.z - TOOL * Math.sin(tilt) - H;
  const elbow = -Math.acos(
    Math.min(1, Math.max(-1, (r * r + z * z - L1 * L1 - L2 * L2) / (2 * L1 * L2))),
  );
  const shoulder = Math.atan2(z, r) - Math.atan2(L2 * Math.sin(elbow), L1 + L2 * Math.cos(elbow));
  return { yaw: Math.atan2(p.y, p.x), shoulder, elbow, pitch: tilt - shoulder - elbow };
}

const POINT = new THREE.Vector3(0.22, 0, 0.12);
const CUBE = new THREE.Vector3(0.23, 0, 0.018);

/** Where the person drags the target during the controller chapter. */
function chosen(t: number) {
  const s = Math.max(0, t - 46.2);
  return new THREE.Vector3(
    0.21 + 0.04 * Math.sin(s * 2.1),
    0.11 * Math.sin(s * 1.5),
    0.13 + 0.07 * Math.sin(s * 2.7),
  );
}

function poseAt(t: number): Pose {
  const pose = keyed(t);
  const toward = (other: Partial<Pose>, weight: number) => {
    for (const key of Object.keys(other) as (keyof Pose)[])
      pose[key] = mix(pose[key], other[key]!, weight);
  };
  // Trembling under a load it cannot lift.
  const strain = window_(t, 4.8, 9.4, 0.4);
  pose.shoulder += strain * (Math.max(0, Math.sin(t * 3.4)) * 0.16 + Math.sin(t * 47) * 0.014);
  // Three wrist joints showing themselves one after another.
  pose.roll += window_(t, 26.2, 28.4, 0.3) * Math.sin((t - 26.2) * 5) * 1.3;
  pose.pitch += window_(t, 26.8, 28.4, 0.3) * Math.sin((t - 26.8) * 5) * 0.8;
  pose.roll2 += window_(t, 27.4, 28.6, 0.3) * Math.sin((t - 27.4) * 7) * 1.6;
  // One point, many directions.
  const around = window_(t, 28.2, 30.9, 0.7);
  if (around > 0) toward(reachFor(POINT, mix(5, -105, ramp(t, 28.7, 30.4)) * rad), around);
  // Picking up the block.
  const picking = window_(t, 33.2, 35, 0.7);
  if (picking > 0) toward(reachFor(CUBE, -80 * rad), picking);
  // The fall bounces.
  if (t > 36.4 && t < 37.7)
    pose.shoulder += Math.abs(Math.sin((t - 36.4) * 9)) * 0.14 * (1 - ramp(t, 36.4, 37.5));
  const ordered = window_(t, 45.8, 51.2, 0.9);
  if (ordered > 0) toward(reachFor(chosen(t), -55 * rad), ordered);
  // A bow at the end.
  pose.yaw += window_(t, 54.2, 57.5, 0.8) * Math.sin((t - 54.2) * 3) * 0.5;
  return pose;
}

// ---------------------------------------------------------------- the parts

const paint = (color: number, extra: THREE.MeshStandardMaterialParameters = {}) =>
  new THREE.MeshStandardMaterial({ color, roughness: 0.45, ...extra });

function solid(geometry: THREE.BufferGeometry, material: THREE.Material, edges = true) {
  const mesh = new THREE.Mesh(geometry, material);
  mesh.castShadow = true;
  if (edges)
    mesh.add(
      new THREE.LineSegments(
        new THREE.EdgesGeometry(geometry, 30),
        new THREE.LineBasicMaterial({ color: INK, transparent: true, opacity: 0.55 }),
      ),
    );
  return mesh;
}
const box = (x: number, y: number, z: number, color: number) =>
  solid(new THREE.BoxGeometry(x, y, z), paint(color));
/** A cylinder whose axis is y, the way the pitch joints turn. */
const drum = (radius: number, length: number, color: number, sides = 28) =>
  solid(new THREE.CylinderGeometry(radius, radius, length, sides), paint(color));

function gearWheel(radius: number, teeth: number, color: number) {
  const shape = new THREE.Shape();
  for (let i = 0; i < teeth * 4; i++) {
    const a = (i / (teeth * 4)) * Math.PI * 2;
    const r = i % 4 < 2 ? radius : radius * 0.82;
    shape[i ? 'lineTo' : 'moveTo'](r * Math.cos(a), r * Math.sin(a));
  }
  shape.holes.push(new THREE.Path().absarc(0, 0, radius * 0.22, 0, Math.PI * 2, true));
  const geometry = new THREE.ExtrudeGeometry(shape, { depth: 0.006, bevelEnabled: false });
  geometry.translate(0, 0, -0.003);
  geometry.rotateX(Math.PI / 2);
  return solid(geometry, paint(color, { metalness: 0.5, roughness: 0.35 }));
}

/** A slotted disc and its reader. */
function encoderDisc() {
  const group = new THREE.Group();
  const disc = drum(0.026, 0.002, WHITE);
  group.add(disc);
  for (let i = 0; i < 24; i++) {
    const a = (i / 24) * Math.PI * 2;
    const slot = box(0.006, 0.0025, 0.0018, INK);
    slot.position.set(0.021 * Math.cos(a), 0, 0.021 * Math.sin(a));
    slot.rotation.y = -a;
    disc.add(slot);
  }
  const reader = box(0.01, 0.009, 0.012, EMBER);
  reader.position.set(0, 0, 0.028);
  group.add(reader);
  return { group, disc };
}

interface Joint {
  motor: THREE.Mesh;
  marker: THREE.Object3D;
  big: THREE.Object3D;
  small: THREE.Object3D;
  encoder: ReturnType<typeof encoderDisc>;
  brake: THREE.Group;
  pads: THREE.Object3D[];
  arc: THREE.Line;
}

/** Motor, gearbox, encoder and brake stacked along one pitch axis. */
function pitchJoint(): { group: THREE.Group; parts: Joint } {
  const group = new THREE.Group();
  const motor = drum(0.024, 0.04, BLUE);
  motor.position.y = 0.03;
  const marker = new THREE.Group();
  const shaft = drum(0.006, 0.02, STEEL);
  const flag = box(0.03, 0.004, 0.005, EMBER);
  flag.position.y = 0.009;
  marker.add(shaft, flag);
  marker.position.y = 0.056;
  const big = gearWheel(0.036, 20, STEEL);
  big.position.y = -0.016;
  const small = gearWheel(0.015, 9, EMBER);
  small.position.set(-0.047, -0.016, 0);
  const encoder = encoderDisc();
  const brake = new THREE.Group();
  brake.position.y = 0.012;
  brake.add(drum(0.03, 0.004, INK));
  const pads = [1, -1].map((side) => {
    const pad = box(0.02, 0.012, 0.009, EMBER);
    pad.userData.side = side;
    brake.add(pad);
    return pad;
  });
  const arc = new THREE.Line(
    new THREE.BufferGeometry(),
    new THREE.LineBasicMaterial({ color: EMBER, depthTest: false }),
  );
  arc.renderOrder = 8;
  group.add(motor, marker, big, small, encoder.group, brake, arc);
  return { group, parts: { motor, marker, big, small, encoder, brake, pads, arc } };
}

function ring(radius: number, color = EMBER) {
  const mesh = new THREE.Mesh(
    new THREE.TorusGeometry(radius, 0.0016, 8, 48, Math.PI * 1.6),
    new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true }),
  );
  const head = new THREE.Mesh(new THREE.ConeGeometry(0.0055, 0.012, 12), mesh.material);
  head.position.set(radius * Math.cos(Math.PI * 1.6), radius * Math.sin(Math.PI * 1.6), 0);
  head.rotation.z = Math.PI * 1.6;
  mesh.add(head);
  mesh.renderOrder = head.renderOrder = 9;
  return mesh;
}

function build(scene: THREE.Scene) {
  // Before there is a base, the arm stands on a plain post.
  const post = box(0.035, 0.035, H - 0.02, INK);
  post.position.z = (H - 0.02) / 2;
  scene.add(post);

  const base = new THREE.Group();
  const plinth = solid(new THREE.CylinderGeometry(0.068, 0.076, 0.045, 40), paint(WHITE));
  plinth.rotation.x = Math.PI / 2;
  plinth.position.z = 0.0225;
  base.add(plinth);
  scene.add(base);

  const yaw = new THREE.Group();
  scene.add(yaw);
  const turret = solid(new THREE.CylinderGeometry(0.048, 0.052, H - 0.075, 36), paint(BLUE));
  turret.rotation.x = Math.PI / 2;
  turret.position.z = 0.045 + (H - 0.075) / 2;
  const yawRing = ring(0.09);
  yawRing.position.z = 0.05;
  yaw.add(turret, yawRing);

  const shoulder = pitchJoint();
  shoulder.group.position.z = H;
  yaw.add(shoulder.group);
  const stick1 = box(L1, 0.014, 0.014, PAPER);
  stick1.position.x = L1 / 2;
  shoulder.group.add(stick1);
  const elbow = pitchJoint();
  elbow.group.position.x = L1;
  elbow.group.scale.setScalar(0.85);
  // The scale is for looks only, so the second stick hangs from an unscaled twin.
  const elbowAxis = new THREE.Group();
  elbowAxis.position.x = L1;
  shoulder.group.add(elbow.group, elbowAxis);
  const stick2 = box(L2, 0.014, 0.014, PAPER);
  stick2.position.x = L2 / 2;
  elbowAxis.add(stick2);

  // Wrist: roll, pitch, roll.
  const roll = new THREE.Group();
  roll.position.x = L2;
  elbowAxis.add(roll);
  const rollDrum = drum(0.019, 0.026, BLUE);
  rollDrum.rotation.z = Math.PI / 2;
  roll.add(rollDrum);
  const rollRing = ring(0.03);
  rollRing.rotation.y = Math.PI / 2;
  roll.add(rollRing);
  const pitch = new THREE.Group();
  roll.add(pitch);
  const pitchDrum = drum(0.017, 0.042, STEEL);
  pitchDrum.position.x = 0.026;
  const pitchRing = ring(0.028);
  pitchRing.rotation.x = Math.PI / 2;
  pitchRing.position.x = 0.026;
  pitch.add(pitchDrum, pitchRing);
  const roll2 = new THREE.Group();
  roll2.position.x = 0.05;
  pitch.add(roll2);
  const flange = drum(0.016, 0.018, BLUE);
  flange.rotation.z = Math.PI / 2;
  const roll2Ring = ring(0.026);
  roll2Ring.rotation.y = Math.PI / 2;
  roll2.add(flange, roll2Ring);

  const gripper = new THREE.Group();
  roll2.add(gripper);
  const palm = box(0.014, 0.07, 0.026, WHITE);
  palm.position.x = 0.018;
  gripper.add(palm);
  const fingers = [1, -1].map((side) => {
    const finger = new THREE.Group();
    const bar = box(0.048, 0.008, 0.016, WHITE);
    bar.position.x = 0.048;
    const tip = box(0.012, 0.012, 0.018, INK);
    tip.position.set(0.072, -side * 0.002, 0);
    finger.add(bar, tip);
    finger.userData.side = side;
    gripper.add(finger);
    return finger;
  });

  const cube = box(0.03, 0.03, 0.03, EMBER);
  scene.add(cube);

  const controller = new THREE.Group();
  const cabinet = box(0.07, 0.09, 0.055, INK);
  cabinet.position.z = 0.0275;
  const lamp = new THREE.Mesh(
    new THREE.SphereGeometry(0.007, 16, 12),
    new THREE.MeshBasicMaterial({ color: PAPER }),
  );
  lamp.position.set(0.02, -0.047, 0.04);
  controller.add(cabinet, lamp);
  scene.add(controller);

  // Cables run from the controller up the arm; pulses travel along them.
  const cables = [EMBER, 0x35d0c0].map((color) => {
    const mesh = new THREE.Mesh(new THREE.BufferGeometry(), paint(color, { transparent: true }));
    const pulses = Array.from({ length: 7 }, () => {
      const dot = new THREE.Mesh(
        new THREE.SphereGeometry(0.0045, 10, 8),
        new THREE.MeshBasicMaterial({ color, depthTest: false }),
      );
      dot.renderOrder = 7;
      scene.add(dot);
      return dot;
    });
    scene.add(mesh);
    return { mesh, pulses };
  });

  // Smooth shells that close over the workings.
  const shell = (parent: THREE.Object3D, length: number, radius: number) => {
    const material = paint(BLUE, { transparent: true, roughness: 0.28 });
    const mesh = solid(new THREE.CapsuleGeometry(radius, length, 8, 24), material, false);
    mesh.rotation.z = Math.PI / 2;
    mesh.position.x = length / 2;
    parent.add(mesh);
    const hub = solid(new THREE.CylinderGeometry(radius * 1.45, radius * 1.45, 0.1, 32), material, false);
    parent.add(hub);
    return { mesh, hub, material, length };
  };
  const covers = [shell(shoulder.group, L1, 0.026), shell(elbowAxis, L2, 0.022)];

  const target = new THREE.Group();
  const mark = new THREE.MeshBasicMaterial({ color: EMBER, depthTest: false });
  const dot = new THREE.Mesh(new THREE.SphereGeometry(0.006, 16, 12), mark);
  const halo = new THREE.Mesh(new THREE.TorusGeometry(0.018, 0.0014, 8, 48), mark);
  dot.renderOrder = halo.renderOrder = 10;
  target.add(dot, halo);
  scene.add(target);

  // The one flat plane the two joints can reach.
  const plane = new THREE.Mesh(
    new THREE.PlaneGeometry(0.62, 0.42),
    new THREE.MeshBasicMaterial({
      color: EMBER,
      transparent: true,
      side: THREE.DoubleSide,
      depthWrite: false,
    }),
  );
  plane.rotation.x = Math.PI / 2;
  plane.position.set(0.06, 0, 0.21);
  scene.add(plane);

  const confetti = Array.from({ length: 90 }, (_, i) => {
    const piece = new THREE.Mesh(
      new THREE.PlaneGeometry(0.009, 0.014),
      new THREE.MeshBasicMaterial({
        color: [EMBER, BLUE, INK, WHITE][i % 4]!,
        side: THREE.DoubleSide,
      }),
    );
    scene.add(piece);
    return piece;
  });

  const appear = (object: THREE.Object3D, t: number, at: number, from?: THREE.Vector3) => {
    const x = pop(t, at);
    object.visible = x > 0;
    const size = from ? 1 : Math.max(0.001, x);
    object.scale.setScalar(size);
    if (from) {
      object.userData.home ??= object.position.clone();
      object.position.copy(object.userData.home as THREE.Vector3).addScaledVector(from, 1 - x);
    }
  };
  const world = (parent: THREE.Object3D, x = 0, y = 0, z = 0) =>
    parent.localToWorld(new THREE.Vector3(x, y, z));
  const seed = (n: number) => Math.abs(Math.sin(n * 91.7) * 4375.5) % 1;

  return function update(t: number) {
    const pose = poseAt(t);
    yaw.rotation.z = pose.yaw;
    shoulder.group.rotation.y = -pose.shoulder;
    elbowAxis.rotation.y = -pose.elbow;
    elbow.group.rotation.y = -pose.elbow;
    roll.rotation.x = pose.roll;
    pitch.rotation.y = -pose.pitch;
    roll2.rotation.x = pose.roll2;
    for (const finger of fingers)
      finger.position.y = (finger.userData.side as number) * (pose.grip / 2);

    // Two motors and two sticks.
    appear(stick1, t, 0.9, new THREE.Vector3(0, 0, 0.25));
    appear(stick2, t, 1.5, new THREE.Vector3(0.1, 0, 0.2));
    [shoulder, elbow].forEach(({ parts }, i) => {
      appear(parts.motor, t, 0.2 + i * 0.35, new THREE.Vector3(0, 0.12, 0.1));
      // The shaft races once the narration says motors spin fast.
      appear(parts.marker, t, 0.7 + i * 0.35);
      parts.marker.rotation.y = 4 * t + 30 * Math.max(0, Math.min(t, 10) - 6.5);
      appear(parts.big, t, 9.1 + i * 0.25, new THREE.Vector3(0, -0.2, 0.05));
      appear(parts.small, t, 9.6 + i * 0.25, new THREE.Vector3(-0.1, -0.2, 0));
      const turn = t > 10.4 ? 1.3 * (t - 10.4) : 0;
      parts.big.rotation.y = turn;
      parts.small.rotation.y = (-turn * 20) / 9;
      appear(parts.encoder.group, t, 16.2 + i * 0.3);
      parts.encoder.group.position.y = -0.03 - 0.12 * (1 - ramp(t, 16.2 + i * 0.3, 17 + i * 0.3));
      parts.encoder.disc.rotation.y = i ? pose.elbow : pose.shoulder;
      appear(parts.brake, t, 37.8 + i * 0.35);
      // Pads stand off, then snap onto the disc.
      const clamped = ramp(t, 38.6 + i * 0.3, 38.8 + i * 0.3) * (1 - ramp(t, 45.3, 45.7));
      for (const pad of parts.pads)
        pad.position.z = (pad.userData.side as number) * mix(0.037, 0.028, clamped);
    });
    // Everything inside is hidden once the covers close.
    const closed = ramp(t, 51.4, 52.6);
    for (const { parts } of [shoulder, elbow])
      for (const part of [parts.marker, parts.big, parts.small, parts.brake, parts.motor, parts.encoder.group])
        if (closed >= 1) part.visible = false;
    stick1.visible = stick1.visible && closed < 1;
    stick2.visible = stick2.visible && closed < 1;
    for (const { mesh, hub, material, length } of covers) {
      mesh.visible = hub.visible = closed > 0;
      material.opacity = closed;
      mesh.position.set(length / 2, mix(-0.14, 0, closed), 0);
      hub.position.set(0, mix(0.14, 0, closed), 0);
    }

    // Angle arcs while the encoders report.
    const reading = window_(t, 17.4, 24.3, 0.5);
    (
      [
        [shoulder.parts, pose.shoulder],
        [elbow.parts, pose.elbow],
      ] as const
    ).forEach(([{ arc }, angle]) => {
      arc.visible = reading > 0.05;
      if (!arc.visible) return;
      // The joint group is already turned, so the parent's direction is at -angle.
      const start = -angle;
      const points = [new THREE.Vector3(0.075 * Math.cos(start), 0, 0.075 * Math.sin(start))];
      points.push(new THREE.Vector3(0, 0, 0));
      for (let k = 0; k <= 24; k++) {
        const a = start * (1 - k / 24);
        points.push(new THREE.Vector3(0.055 * Math.cos(a), 0, 0.055 * Math.sin(a)));
      }
      arc.geometry.dispose();
      arc.geometry = new THREE.BufferGeometry().setFromPoints(points);
    });

    // Base, wrist and gripper.
    plane.visible = t > 21.6 && t < 25.5;
    (plane.material as THREE.MeshBasicMaterial).opacity = 0.16 * window_(t, 21.6, 25.5);
    const based = ramp(t, 24.3, 25);
    post.visible = based < 1;
    post.scale.z = Math.max(0.001, 1 - based);
    base.visible = turret.visible = based > 0;
    base.scale.set(pop(t, 24.3), pop(t, 24.3), Math.max(0.001, based));
    turret.scale.setScalar(Math.max(0.001, pop(t, 24.6)));
    yawRing.visible = t > 24.8 && t < 26.6;
    yawRing.rotation.z = t * 5;
    appear(roll, t, 26.1);
    appear(pitch, t, 26.7);
    appear(roll2, t, 27.3);
    for (const [hoop, from, to] of [
      [rollRing, 26.1, 26.9],
      [pitchRing, 26.7, 27.5],
      [roll2Ring, 27.3, 28.1],
    ] as const)
      hoop.visible = t > from && t < to;
    gripper.visible = t > 32.4;
    appear(palm, t, 32.5);
    fingers.forEach((finger, i) =>
      appear(finger, t, 32.8 + i * 0.2, new THREE.Vector3(0.12, (i ? -1 : 1) * 0.08, 0)),
    );

    scene.updateMatrixWorld(true);
    const hand = world(roll2, 0.072, 0, 0);

    // The block: nudged away without a gripper, carried with one, dropped.
    appear(cube, t, 30.6);
    cube.rotation.set(0, 0, 0);
    cube.position.copy(CUBE);
    if (t < 32.4) {
      const nudge = window_(t, 30.8, 32.4, 0.5);
      cube.rotation.y = nudge * Math.sin(t * 16) * 0.5;
      cube.position.z += nudge * Math.abs(Math.sin(t * 8)) * 0.02;
    } else if (t > 34.5 && t < 35.7) cube.position.copy(hand);
    else if (t >= 35.7) {
      const from = keyed(35.6);
      const height = H + L1 * Math.sin(from.shoulder) + L2 * Math.sin(from.shoulder + from.elbow)
        + TOOL * Math.sin(from.shoulder + from.elbow + from.pitch);
      const out = L1 * Math.cos(from.shoulder) + L2 * Math.cos(from.shoulder + from.elbow)
        + TOOL * Math.cos(from.shoulder + from.elbow + from.pitch);
      const s = t - 35.7;
      cube.position.set(out + 0.05 * Math.min(1, s), 0, Math.max(0.015, height - 0.9 * s * s));
      cube.rotation.y = Math.min(1, s) * 3;
      if (s > 2) appear(cube, 1 - ramp(t, 39.5, 40.3), 0);
    }

    // Controller, target and cables.
    controller.position.set(-0.11, -0.085, 0);
    controller.userData.home = controller.position.clone();
    appear(controller, t, 43.7, new THREE.Vector3(-0.15, -0.1, 0.1));
    const on = t > 53;
    (lamp.material as THREE.MeshBasicMaterial).color.setHex(
      on ? 0x3fd15c : t > 44.4 && Math.sin(t * 12) > 0 ? EMBER : PAPER,
    );
    target.visible = (t > 28.3 && t < 30.6) || (t > 45.2 && t < 50.9);
    target.position.copy(t < 40 ? POINT : chosen(t));
    target.scale.setScalar(t > 45.2 && t < 46.2 ? 1 + 1.6 * (1 - ramp(t, 45.3, 46.1)) : 1);

    const wired = ramp(t, 44, 45);
    const inside = ramp(t, 50.4, 51.6);
    cables.forEach(({ mesh, pulses }, i) => {
      const side = i ? -1 : 1;
      // Outside the arm at first, then drawn in along its axis.
      const out = (1 - inside) * 0.042 * side;
      const curve = new THREE.CatmullRomCurve3([
        new THREE.Vector3(-0.08, -0.085, 0.03),
        new THREE.Vector3(-0.045, -0.07 + 0.015 * i, 0.012),
        world(shoulder.group, -0.02, out, -0.012),
        world(shoulder.group, L1 / 2, out, 0.03 * (1 - inside)),
        world(elbowAxis, 0, out, 0.02 * (1 - inside)),
        world(elbowAxis, L2 / 2, out * 0.7, 0.025 * (1 - inside)),
        world(roll, 0, out * 0.4, 0),
      ]);
      mesh.visible = wired > 0 && inside < 1;
      if (mesh.visible) {
        mesh.geometry.dispose();
        mesh.geometry = new THREE.TubeGeometry(curve, 60, 0.0022, 6, false);
        // Grow the cable out of the controller.
        mesh.geometry.setDrawRange(0, Math.floor(60 * wired) * 36);
        (mesh.material as THREE.MeshStandardMaterial).opacity = 1 - inside * inside;
      }
      pulses.forEach((pulse, k) => {
        pulse.visible = t > 46.6 && t < 50.4;
        // They speed up at "hundreds of times a second".
        const along = Math.min(t - 46.6, 2.2) * 0.9 + Math.max(0, t - 48.8) * 2.6;
        if (pulse.visible) pulse.position.copy(curve.getPoint((along + k / 7 + i / 14) % 1));
      });
    });

    confetti.forEach((piece, i) => {
      const s = t - 54.1 - seed(i) * 0.5;
      piece.visible = s > 0;
      if (!piece.visible) return;
      piece.position.set(
        0.05 + (seed(i + 1) - 0.5) * 0.55,
        (seed(i + 2) - 0.5) * 0.3,
        Math.max(0.004, 0.46 - 0.17 * s - 0.05 * seed(i + 3) * s),
      );
      piece.rotation.set(s * 5 * seed(i + 4), s * 4, i);
    });

    return { pose, shoulder: world(shoulder.group), elbow: world(elbowAxis), hand };
  };
}

// ---------------------------------------------------------------- camera

// time, camera position, look-at point
const SHOTS: [number, number[], number[]][] = [
  [0, [0.2, -0.62, 0.3], [0.11, 0, 0.13]],
  [6.3, [0.2, -0.62, 0.3], [0.11, 0, 0.13]],
  [8, [0.1, -0.36, 0.24], [0.06, 0, 0.13]],
  [9.2, [0.2, -0.6, 0.26], [0.1, 0, 0.13]],
  [12.7, [0.24, -0.66, 0.32], [0.11, 0, 0.14]],
  [16.6, [-0.05, -0.46, 0.25], [0.07, 0, 0.14]],
  [21.3, [0.12, -0.68, 0.24], [0.1, 0, 0.15]],
  [23.6, [0.5, -0.5, 0.42], [0.08, 0, 0.13]],
  [26, [0.46, -0.56, 0.4], [0.08, 0, 0.12]],
  [28.4, [0.2, -0.66, 0.3], [0.13, 0, 0.13]],
  [33, [0.45, -0.46, 0.28], [0.15, 0, 0.09]],
  [35.2, [0.22, -0.66, 0.3], [0.12, 0, 0.11]],
  [40.3, [0.2, -0.62, 0.3], [0.11, 0, 0.12]],
  [43.8, [0.05, -0.74, 0.4], [0.06, 0, 0.11]],
  [46.4, [0.44, -0.66, 0.48], [0.08, 0, 0.11]],
  [50.4, [0.18, -0.7, 0.36], [0.07, 0, 0.13]],
  [53, [0.34, -0.74, 0.38], [0.07, 0, 0.16]],
  [57, [0.46, -0.7, 0.4], [0.07, 0, 0.17]],
];

function film(t: number, camera: THREE.PerspectiveCamera, look: THREE.Vector3) {
  let i = 0;
  while (i < SHOTS.length - 2 && t > SHOTS[i + 1]![0]) i++;
  const a = SHOTS[i]!;
  const b = SHOTS[i + 1]!;
  const x = ramp(t, a[0], b[0]);
  look.set(mix(a[2][0]!, b[2][0]!, x), mix(a[2][1]!, b[2][1]!, x), mix(a[2][2]!, b[2][2]!, x));
  camera.position.set(mix(a[1][0]!, b[1][0]!, x), mix(a[1][1]!, b[1][1]!, x), mix(a[1][2]!, b[1][2]!, x));
  // Step back on tall screens so the whole arm stays in frame.
  const back = Math.max(1, 1.45 / camera.aspect) ** 0.9;
  camera.position.sub(look).multiplyScalar(back * 0.86).add(look);
}

// ---------------------------------------------------------------- the player

function start(host: HTMLElement) {
  const stage = createStage(host);
  stage.controls.enabled = false;
  stage.controls.enableDamping = false;
  stage.controls.maxPolarAngle = Math.PI;
  const update = build(stage.scene);
  const still = reducedMotion();

  const $ = <T extends Element>(name: string) => document.querySelector<T & HTMLElement>(`[data-${name}]`)!;
  const caption = $<HTMLElement>('caption');
  const toggle = $<HTMLButtonElement>('toggle');
  const scrub = $<HTMLInputElement>('scrub');
  const clock = $<HTMLElement>('clock');
  const dark = $<HTMLElement>('dark');
  const tags = [...document.querySelectorAll<HTMLElement>('[data-tag]')];
  const transcript = [...document.querySelectorAll<HTMLButtonElement>('[data-at]')];

  let t = 0;
  let playing = !still;
  let current = -1;
  const words: HTMLElement[] = [];
  const screen = new THREE.Vector3();

  const place = (tag: HTMLElement, at: THREE.Vector3, text: string, show: boolean) => {
    tag.hidden = !show;
    if (!show) return;
    screen.copy(at).project(stage.camera);
    tag.textContent = text;
    tag.style.transform = `translate(${((screen.x + 1) / 2) * host.clientWidth}px, ${((1 - screen.y) / 2) * host.clientHeight}px)`;
  };

  function say() {
    let i = 0;
    while (i < lines.length - 1 && t >= lines[i + 1]![0]) i++;
    if (i !== current) {
      current = i;
      words.length = 0;
      caption.replaceChildren(
        ...lines[i]![1].split(' ').flatMap((word) => {
          const span = document.createElement('span');
          span.textContent = word;
          words.push(span);
          return [span, document.createTextNode(' ')];
        }),
      );
      transcript.forEach((line, k) => line.toggleAttribute('data-now', k === i));
    }
    // Words land across the first part of the line's time.
    const from = lines[i]![0];
    const to = lines[i + 1]?.[0] ?? duration;
    const said = still && !playing ? words.length : Math.ceil(((t - from) / ((to - from) * 0.7)) * words.length);
    words.forEach((word, k) => word.toggleAttribute('data-said', k < said));
  }

  function draw() {
    film(t, stage.camera, stage.controls.target);
    stage.camera.lookAt(stage.controls.target);
    stage.camera.updateMatrixWorld();
    const { pose, shoulder, elbow, hand } = update(t);
    say();
    const reading = t > 17.8 && t < 24.3;
    const ordered = t > 46.6 && t < 50.6;
    const degrees = (a: number) => `${Math.round(a / rad)}°`;
    place(tags[0]!, shoulder, degrees(pose.shoulder), reading || ordered);
    place(tags[1]!, elbow, degrees(pose.elbow), reading || ordered);
    const lost = t > 13.2 && t < 16.2;
    place(tags[2]!, hand, lost ? '?' : ordered ? degrees(pose.pitch) : '…', lost || ordered || (t > 41.2 && t < 43.6));
    tags[2]!.toggleAttribute('data-big', lost);
    // The lights go out with the power.
    dark.style.opacity = String(0.5 * window_(t, 35.6, 38.4, 0.25));
    scrub.value = String(t);
    clock.textContent = `0:${String(Math.floor(t)).padStart(2, '0')} / 0:${duration}`;
  }

  const label = () => {
    toggle.textContent = playing ? 'Pause' : t >= duration ? 'Replay' : 'Play';
  };
  const seek = (to: number) => {
    t = Math.min(duration, Math.max(0, to));
    label();
  };
  toggle.addEventListener('click', () => {
    if (!playing && t >= duration) t = 0;
    playing = !playing;
    label();
  });
  scrub.addEventListener('input', () => {
    playing = false;
    seek(Number(scrub.value));
  });
  for (const line of transcript)
    line.addEventListener('click', () => {
      const i = transcript.indexOf(line);
      // While paused, show the end of the line so there is something to see.
      seek(playing ? lines[i]![0] : (lines[i + 1]?.[0] ?? duration) - 0.05);
      host.scrollIntoView({ block: 'nearest', behavior: still ? 'auto' : 'smooth' });
    });

  stage.onFrame((dt) => {
    if (playing) {
      t = Math.min(duration, t + dt);
      if (t >= duration) {
        playing = false;
        label();
      }
    }
    draw();
  });
  if (still) t = 3.1;
  label();
}

const host = document.getElementById('basics-view');
if (host) start(host);
