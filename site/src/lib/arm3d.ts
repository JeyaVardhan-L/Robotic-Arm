// The arm as three.js objects, built from the generated meshes. It can be drawn
// as a blueprint line drawing, as the printed robot, or anywhere in between.

import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { armJoints, type Model } from './robot';

const COLOURS: Record<string, THREE.MeshStandardMaterialParameters> = {
  blue: { color: 0x1547c9, roughness: 0.42 },
  white: { color: 0xeeeee8, roughness: 0.5 },
  black: { color: 0x17171a, roughness: 0.35 },
  servo_blue: { color: 0x10307a, roughness: 0.3 },
  steel: { color: 0xb9bec4, roughness: 0.28, metalness: 0.85 },
};

const geometries = new Map<string, Promise<THREE.BufferGeometry>>();
const loader = new STLLoader();
function geometry(url: string) {
  let found = geometries.get(url);
  if (!found) geometries.set(url, (found = loader.loadAsync(url)));
  return found;
}

const mm = (x: number, y: number, z: number) => new THREE.Vector3(x / 1000, y / 1000, z / 1000);

/** Cable runs as points fixed to links, in millimetres. */
const CABLES: [number, [string, number, number, number][]][] = [
  [0xf08a24, [['base', -44, 6, 14], ['base', -62, 14, 30], ['turret', -40, -20, 16], ['turret', -30, -38, 40], ['turret', -16, -46, 50]]], // prettier-ignore
  [0x7a3b1d, [['turret', -20, -46, 54], ['turret', -30, -22, 82], ['upper_arm', 30, -15, 6], ['upper_arm', 92, -15, 2], ['forearm', -20, -34, 12]]], // prettier-ignore
  [0xd8342c, [['base', -44, -6, 14], ['base', -64, -20, 34], ['turret', -40, -4, 14], ['upper_arm', -18, -14, 12], ['upper_arm', 50, -14, -2], ['forearm', -8, -34, 8]]], // prettier-ignore
  [0xf08a24, [['forearm', -2, -38, 6], ['forearm', 14, -30, 26], ['forearm', 46, -6, 24], ['forearm', 62, 0, 17]]], // prettier-ignore
  [0x7a3b1d, [['forearm', 4, -36, -6], ['forearm', 34, -26, 18], ['wrist', 6, -18, 16], ['wrist', 46, -30, 6], ['hand', 30, -6, -36], ['hand', 33, 8, -31]]], // prettier-ignore
];

export interface ArmView {
  group: THREE.Group;
  setPose(q: number[], opening: number): void;
  /** 0 is a line drawing, 1 is the printed robot. */
  setBuild(t: number): void;
  /** World position of a point given in millimetres in a link's frame. */
  point(link: string, x: number, y: number, z: number): THREE.Vector3;
  /** World corners of every part's bounding box in the current pose. */
  corners(): THREE.Vector3[];
  /** Draw only the named links, with or without the cables. */
  show(names: string[], cables: boolean): void;
  /** Tint the named links ember, 0 for not at all, to point out new parts. */
  glow(names: string[], amount: number): void;
}

export interface ArmOptions {
  /** A faint outline only, used to show where the arm was told to be. */
  ghost?: boolean;
}

export async function loadArm(model: Model, base: string, options: ArmOptions = {}) {
  const group = new THREE.Group();
  const links = new Map<string, THREE.Group>();
  const solids: THREE.MeshStandardMaterial[] = [];
  const lines: THREE.LineBasicMaterial[] = [];
  const meshes: THREE.Mesh[] = [];

  const ghostLine = new THREE.LineBasicMaterial({
    color: 0xc03f13,
    transparent: true,
    opacity: 0.55,
  });

  const solid = (name: string) => {
    const material = new THREE.MeshStandardMaterial({ ...COLOURS[name], transparent: true });
    solids.push(material);
    return material;
  };
  const line = () => {
    const material = new THREE.LineBasicMaterial({ color: 0x1d1d1b, transparent: true });
    lines.push(material);
    return material;
  };

  const boxes: [THREE.Object3D, THREE.Box3][] = [];
  const addShape = (parent: THREE.Object3D, shape: THREE.BufferGeometry, material: string) => {
    const edges = new THREE.EdgesGeometry(shape, 24);
    if (options.ghost) {
      parent.add(new THREE.LineSegments(edges, ghostLine));
      return;
    }
    const mesh = new THREE.Mesh(shape, solid(material));
    mesh.castShadow = mesh.receiveShadow = true;
    meshes.push(mesh);
    parent.add(mesh, new THREE.LineSegments(edges, line()));
  };

  const corners = () =>
    boxes.flatMap(([parent, { min, max }]) =>
      [0, 1, 2, 3, 4, 5, 6, 7].map((i) =>
        parent.localToWorld(
          new THREE.Vector3(i & 1 ? max.x : min.x, i & 2 ? max.y : min.y, i & 4 ? max.z : min.z),
        ),
      ),
    );

  for (const link of model.links) links.set(link.name, new THREE.Group());
  await Promise.all(
    model.links.flatMap((link) =>
      link.meshes.map(async (m) =>
      {
        const shape = await geometry(`${base}meshes/${m.file}`);
        shape.computeBoundingBox();
        boxes.push([links.get(link.name)!, shape.boundingBox!]);
        addShape(links.get(link.name)!, shape, m.material);
      }),
    ),
  );

  group.add(links.get('base')!);
  for (const joint of model.joints) {
    const child = links.get(joint.child)!;
    child.position.fromArray(joint.origin);
    links.get(joint.parent)!.add(child);
  }

  // The gripper's geared linkage, which follows the fingers.
  const hand = links.get('hand')!;
  const gear = new THREE.CylinderGeometry(0.0085, 0.0085, 0.003, 14);
  gear.rotateX(Math.PI / 2);
  const gears = [1, -1].map((side) => {
    const pivot = new THREE.Group();
    pivot.position.copy(mm(44, side * 9, 3));
    addShape(pivot, gear, 'white');
    hand.add(pivot);
    return { pivot, side };
  });
  const bar = new THREE.BoxGeometry(1, 0.0042, 0.0026);
  const bars = [1, -1].flatMap((side) =>
    [
      { from: [44, 13], to: [71, 6.5] },
      { from: [60, 13], to: [80, 6.5] },
    ].map(({ from, to }) => {
      const holder = new THREE.Group();
      addShape(holder, bar, 'white');
      hand.add(holder);
      return { holder, side, from, to };
    }),
  );

  // Cables and the rubber band are drawn again whenever the pose changes.
  const loose = new THREE.Group();
  group.add(loose);
  const cables = (options.ghost ? [] : CABLES).map(([colour, points]) => {
    const material = new THREE.MeshStandardMaterial({
      color: colour,
      roughness: 0.45,
      transparent: true,
    });
    solids.push(material);
    const mesh = new THREE.Mesh(new THREE.BufferGeometry(), material);
    mesh.castShadow = true;
    loose.add(mesh);
    return { mesh, points };
  });
  if (!options.ghost)
    cables.push(
      ...[0x35d0c0].map((colour) => {
        const material = new THREE.MeshStandardMaterial({ color: colour, transparent: true });
        solids.push(material);
        const mesh = new THREE.Mesh(new THREE.BufferGeometry(), material);
        loose.add(mesh);
        const points: [string, number, number, number][] = [
          ['turret', -27, 24, 14],
          ['upper_arm', 34, 11, -6],
        ];
        return { mesh, points };
      }),
    );

  const inverse = new THREE.Matrix4();
  const point = (link: string, x: number, y: number, z: number) =>
    links.get(link)!.localToWorld(mm(x, y, z));

  const axis = new THREE.Vector3();
  const joints = armJoints(model);
  let previous = '';

  // A link's own parts, leaving out the child links that hang from it.
  const own = (name: string) => {
    const children = new Set<THREE.Object3D>(links.values());
    return links.get(name)!.children.filter((child) => !children.has(child));
  };

  const view: ArmView = {
    group,
    point,
    corners,
    show(names, withCables) {
      for (const name of links.keys())
        for (const part of own(name)) part.visible = names.includes(name);
      loose.visible = withCables;
    },
    glow(names, amount) {
      for (const name of links.keys())
        for (const part of own(name))
          part.traverse((child) => {
            if (!(child instanceof THREE.Mesh)) return;
            const material = child.material as THREE.MeshStandardMaterial;
            material.emissive.set(0xc03f13);
            material.emissiveIntensity = names.includes(name) ? amount : 0;
          });
    },
    setPose(q, opening) {
      const key = `${q.map((a) => a.toFixed(4))}|${opening.toFixed(4)}`;
      if (key === previous) return;
      previous = key;
      joints.forEach((joint, i) =>
        links.get(joint.child)!.quaternion.setFromAxisAngle(axis.fromArray(joint.axis), q[i]!),
      );
      const half = Math.max(0, opening / 2);
      for (const joint of model.joints)
        if (joint.type !== 'revolute')
          links
            .get(joint.child)!
            .position.fromArray(joint.origin)
            .addScaledVector(axis.fromArray(joint.axis), half);
      for (const { pivot, side } of gears) pivot.rotation.z = side * half * 40;
      for (const { holder, side, from, to } of bars) {
        const a = mm(from[0]!, side * from[1]!, 4);
        const b = mm(to[0]!, side * (to[1]! + half * 1000), 4);
        holder.position.addVectors(a, b).multiplyScalar(0.5);
        holder.scale.x = a.distanceTo(b);
        holder.rotation.z = Math.atan2(b.y - a.y, b.x - a.x);
      }
      group.updateMatrixWorld(true);
      inverse.copy(group.matrixWorld).invert();
      for (const { mesh, points } of cables) {
        const path = points.map(([link, x, y, z]) => point(link, x, y, z).applyMatrix4(inverse));
        mesh.geometry.dispose();
        mesh.geometry = new THREE.TubeGeometry(
          new THREE.CatmullRomCurve3(path),
          32,
          0.0012,
          6,
          false,
        );
      }
    },
    setBuild(t) {
      for (const m of solids) {
        m.opacity = t;
        m.depthWrite = t > 0.5;
      }
      for (const m of lines) m.opacity = THREE.MathUtils.lerp(0.95, 0.12, t);
      for (const mesh of meshes) mesh.castShadow = t > 0.5;
    },
  };
  view.setPose(model.home, 0.03);
  view.setBuild(1);
  return view;
}
