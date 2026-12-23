// Kinematics and gravity torque in the browser: a port of armkit, checked
// against it by test/robot.test.ts. Pure functions, metres and radians.

export type Vec = [number, number, number];
type Mat = [Vec, Vec, Vec]; // rows

export interface Link {
  name: string;
  mass: number;
  com: number[];
  meshes: { file: string; material: string }[];
}
export interface Joint {
  name: string;
  type: string;
  parent: string;
  child: string;
  origin: number[];
  axis: number[];
  lower: number;
  upper: number;
  effort: number;
  velocity: number;
}
export interface Model {
  links: Link[];
  joints: Joint[];
  tcp: { parent: string; origin: number[] };
  home: number[];
}

const add = (a: Vec, b: Vec): Vec => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: Vec, b: Vec): Vec => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scale = (a: Vec, s: number): Vec => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a: Vec, b: Vec) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: Vec, b: Vec): Vec => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const apply = (m: Mat, v: Vec): Vec => [dot(m[0], v), dot(m[1], v), dot(m[2], v)];
const transpose = (m: Mat): Mat => [
  [m[0][0], m[1][0], m[2][0]],
  [m[0][1], m[1][1], m[2][1]],
  [m[0][2], m[1][2], m[2][2]],
];
const mul = (a: Mat, b: Mat): Mat => {
  const t = transpose(b);
  return [apply(t, a[0]), apply(t, a[1]), apply(t, a[2])];
};

/** Rotation by `angle` about a unit axis (Rodrigues). */
function rotation(axis: Vec, angle: number): Mat {
  const [x, y, z] = axis;
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const k = 1 - c;
  return [
    [c + x * x * k, x * y * k - z * s, x * z * k + y * s],
    [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
    [z * x * k - y * s, z * y * k + x * s, c + z * z * k],
  ];
}

const IDENTITY: Mat = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]; // prettier-ignore

export const armJoints = (model: Model) => model.joints.filter((j) => j.type === 'revolute');

export interface Pose {
  position: Vec; // grasp point
  approach: Vec; // direction the tool points
  origins: Vec[]; // joint positions
  axes: Vec[]; // joint axes
  frames: Record<string, { p: Vec; R: Mat }>;
}

export function forward(model: Model, q: number[]): Pose {
  let p: Vec = [0, 0, 0];
  let R = IDENTITY;
  const origins: Vec[] = [];
  const axes: Vec[] = [];
  const frames: Pose['frames'] = { base: { p, R } };
  armJoints(model).forEach((joint, i) => {
    p = add(p, apply(R, joint.origin as Vec));
    origins.push(p);
    axes.push(apply(R, joint.axis as Vec));
    R = mul(R, rotation(joint.axis as Vec, q[i]!));
    frames[joint.child] = { p, R };
  });
  // The fingers are rigid on the hand, closed.
  for (const joint of model.joints.filter((j) => j.type !== 'revolute')) {
    const hand = frames[joint.parent]!;
    frames[joint.child] = { p: add(hand.p, apply(hand.R, joint.origin as Vec)), R: hand.R };
  }
  const tool = frames[model.tcp.parent]!;
  return {
    position: add(tool.p, apply(tool.R, model.tcp.origin as Vec)),
    approach: apply(tool.R, [1, 0, 0]),
    origins,
    axes,
    frames,
  };
}

const LINKS_AFTER: string[][] = (() => {
  const chain = ['turret', 'upper_arm', 'forearm', 'wrist', 'hand'];
  return chain.map((_, i) => [...chain.slice(i), 'finger_left', 'finger_right']);
})();

/** Torque each motor needs to hold the pose against gravity, N m. */
export function holdingTorque(model: Model, q: number[], payload = 0): number[] {
  const pose = forward(model, q);
  const masses = new Map(
    model.links.map((l) => {
      const f = pose.frames[l.name]!;
      return [l.name, { m: l.mass, c: add(f.p, apply(f.R, l.com as Vec)) }];
    }),
  );
  return LINKS_AFTER.map((names, i) => {
    let moment: Vec = [0, 0, 0];
    const about = pose.origins[i]!;
    const load = (m: number, c: Vec) => {
      moment = add(moment, cross(sub(c, about), [0, 0, -9.81 * m]));
    };
    for (const name of names) load(masses.get(name)!.m, masses.get(name)!.c);
    if (payload) load(payload, pose.position);
    return -dot(pose.axes[i]!, moment);
  });
}

export interface Solution {
  q: number[];
  within: boolean;
}

/**
 * Closed-form inverse kinematics for a grasp point and an approach direction.
 * Five joints give at most eight branches: waist front or back, elbow either
 * way, wrist either way.
 */
export function solve(model: Model, target: Vec, direction: Vec, freeRoll = 0): Solution[] {
  const joints = armJoints(model);
  const o = joints.map((j) => j.origin as Vec);
  const norm = Math.hypot(...direction);
  const approach = scale(direction, 1 / norm);
  const shoulder = add(o[0]!, o[1]!);
  const lateral = shoulder[1] + o[2]![1] + o[3]![1];
  const upper = Math.hypot(o[2]![0], o[2]![2]);
  const upperAngle = Math.atan2(o[2]![2], o[2]![0]);
  const fore2 = add(o[3]!, o[4]!);
  const fore = Math.hypot(fore2[0], fore2[2]);
  const foreAngle = Math.atan2(fore2[2], fore2[0]);

  const wrist = sub(target, scale(approach, model.tcp.origin[0]!));
  const radialSquared = wrist[0] ** 2 + wrist[1] ** 2 - lateral ** 2;
  if (radialSquared < -1e-9) return [];
  const radial = Math.sqrt(Math.max(radialSquared, 0));
  const waistFree = Math.hypot(wrist[0], wrist[1]) < 1e-9;

  const fit = (angle: number, i: number) => {
    const wrapped = Math.atan2(Math.sin(angle), Math.cos(angle));
    const { lower, upper: top } = joints[i]!;
    for (const a of [wrapped, wrapped + 2 * Math.PI, wrapped - 2 * Math.PI])
      if (a >= lower - 1e-9 && a <= top + 1e-9) return a;
    return wrapped;
  };

  const out: Solution[] = [];
  for (const front of [true, false]) {
    const r = front ? radial : -radial;
    let q1: number;
    if (waistFree) q1 = Math.atan2(approach[1], approach[0]) + (front ? 0 : Math.PI);
    else q1 = Math.atan2(wrist[1], wrist[0]) - Math.atan2(lateral, r);
    const along = r - shoulder[0];
    const height = wrist[2] - shoulder[2];
    const cosBend = (along ** 2 + height ** 2 - upper ** 2 - fore ** 2) / (2 * upper * fore);
    if (Math.abs(cosBend) > 1 + 1e-9) continue;
    const bend = Math.acos(Math.min(1, Math.max(-1, cosBend)));
    for (const gamma of [bend, -bend]) {
      const elevation =
        Math.atan2(height, along) -
        Math.atan2(fore * Math.sin(gamma), upper + fore * Math.cos(gamma));
      const q2 = elevation - upperAngle;
      const q3 = gamma - foreAngle + upperAngle;
      const forearm = mul(rotation([0, 0, 1], q1), rotation([0, -1, 0], q2 + q3));
      const local = apply(transpose(forearm), approach);
      const sine = Math.hypot(local[1], local[2]);
      for (const sign of [1, -1]) {
        const rollFree = sine < 1e-9;
        const q4 = rollFree ? freeRoll : Math.atan2(-sign * local[1], sign * local[2]);
        const q5 = Math.atan2(rollFree ? 0 : sign * sine, local[0]);
        const q = [q1, q2, q3, q4, q5].map(fit);
        if (out.some((s) => s.q.every((a, i) => Math.abs(a - q[i]!) < 1e-9))) continue;
        const within = q.every(
          (a, i) => a >= joints[i]!.lower - 1e-9 && a <= joints[i]!.upper + 1e-9,
        );
        out.push({ q, within });
      }
    }
  }
  return out;
}
