// The front page build: each chapter adds a part to the arm and shows the
// problem it leaves. Motion here is illustration; the kinematics is real.
import { gsap } from 'gsap';
import * as THREE from 'three';
import modelJson from '../../../robot/generated/model.json';
import { loadArm } from '../lib/arm3d';
import { armJoints, forward, solve, type Model, type Vec } from '../lib/robot';
import { createStage, reducedMotion } from '../lib/stage';

const model = modelJson as unknown as Model;
const host = document.getElementById('story-view');
const rad = Math.PI / 180;

const EMBER = 0xc03f13;
const INK = 0x1d1d1b;

// Which chapter is which.
const [STICKS, GEARS, ANGLES, WRIST, GRIPPER, NO_BRAKES, CONTROL, ON] = [0, 1, 2, 3, 4, 5, 6, 7];

const BODY = ['base', 'turret', 'upper_arm', 'forearm', 'wrist', 'hand'];
const ALL = [...BODY, 'finger_left', 'finger_right'];
const SLUMPED = [0, 20 * rad, -55 * rad, 0, 20 * rad];
const SECONDS_PER_CHAPTER = 7;

/** A rod, two motors, gears and angle arcs: the arm before it is an arm. */
function sticks(scene: THREE.Scene) {
  const group = new THREE.Group();
  scene.add(group);
  const paint = (color: number) => new THREE.MeshStandardMaterial({ color, roughness: 0.5 });
  const solid = (geometry: THREE.BufferGeometry, color: number) => {
    const mesh = new THREE.Mesh(geometry, paint(color));
    mesh.castShadow = true;
    mesh.add(
      new THREE.LineSegments(
        new THREE.EdgesGeometry(geometry, 24),
        new THREE.LineBasicMaterial({ color: INK }),
      ),
    );
    return mesh;
  };

  const rod = () => {
    const mesh = solid(new THREE.BoxGeometry(1, 0.012, 0.012), 0xcdc6be);
    group.add(mesh);
    return mesh;
  };
  const upper = rod();
  const fore = rod();
  const post = solid(new THREE.BoxGeometry(0.03, 0.03, 0.09), INK);
  group.add(post);
  const motors = [0, 1].map(() => {
    const motor = solid(new THREE.BoxGeometry(0.04, 0.03, 0.022), 0x1547c9);
    group.add(motor);
    return motor;
  });

  const gearShape = (radius: number, teeth: number) => {
    const shape = new THREE.Shape();
    for (let i = 0; i < teeth * 4; i++) {
      const a = (i / (teeth * 4)) * Math.PI * 2;
      const r = i % 4 < 2 ? radius : radius * 0.82;
      shape[i ? 'lineTo' : 'moveTo'](r * Math.cos(a), r * Math.sin(a));
    }
    const geometry = new THREE.ExtrudeGeometry(shape, { depth: 0.005, bevelEnabled: false });
    geometry.translate(0, 0, -0.0025);
    geometry.rotateX(Math.PI / 2);
    return geometry;
  };
  const gears = [0, 1].map(() => {
    const big = solid(gearShape(0.034, 18), 0xb9bec4);
    const small = solid(gearShape(0.015, 8), EMBER);
    group.add(big, small);
    return { big, small };
  });

  const arcMaterial = new THREE.LineBasicMaterial({ color: EMBER, depthTest: false });
  const arcs = [0, 1].map(() => {
    const arc = new THREE.Line(new THREE.BufferGeometry(), arcMaterial);
    arc.renderOrder = 5;
    group.add(arc);
    return arc;
  });

  const span = (mesh: THREE.Mesh, a: THREE.Vector3, b: THREE.Vector3) => {
    mesh.position.addVectors(a, b).multiplyScalar(0.5);
    mesh.scale.x = a.distanceTo(b);
    mesh.rotation.y = -Math.atan2(b.z - a.z, b.x - a.x);
  };
  const arcAt = (line: THREE.Line, centre: THREE.Vector3, from: number, to: number) => {
    const points = Array.from({ length: 25 }, (_, i) => {
      const a = from + ((to - from) * i) / 24;
      return new THREE.Vector3(Math.cos(a), 0, Math.sin(a)).multiplyScalar(0.05).add(centre);
    });
    points.unshift(centre.clone().add(new THREE.Vector3(Math.cos(from) * 0.07, 0, Math.sin(from) * 0.07)));
    points.unshift(centre.clone());
    line.geometry.dispose();
    line.geometry = new THREE.BufferGeometry().setFromPoints(points);
  };

  return {
    group,
    pose(q: number[], chapter: number, turn: number) {
      const pose = forward(model, q);
      const shoulder = new THREE.Vector3(...pose.origins[1]!);
      const elbow = new THREE.Vector3(...pose.origins[2]!);
      const wrist = new THREE.Vector3(...pose.frames.hand!.p);
      span(upper, shoulder, elbow);
      span(fore, elbow, wrist);
      post.position.set(shoulder.x, 0, shoulder.z / 2);
      [shoulder, elbow].forEach((joint, i) => {
        motors[i]!.position.copy(joint).y = 0.022;
        const { big, small } = gears[i]!;
        big.visible = small.visible = chapter >= GEARS;
        big.position.copy(joint).y = -0.016;
        small.position.copy(joint).add(new THREE.Vector3(-0.045, -0.016, 0));
        big.rotation.y = turn;
        small.rotation.y = (-turn * 18) / 8;
        arcs[i]!.visible = chapter >= ANGLES;
      });
      arcAt(arcs[0]!, shoulder, 0, q[1]!);
      arcAt(arcs[1]!, elbow, q[1]!, q[1]! + q[2]!);
    },
  };
}

async function start(host: HTMLElement) {
  const stage = createStage(host, { position: [0.2, -0.56, 0.26], target: [0.075, 0, 0.12] });
  const arm = await loadArm(model, document.body.dataset.base!);
  stage.scene.add(arm.group);
  const rig = sticks(stage.scene);
  const joints = armJoints(model);
  const still = reducedMotion();

  const readout = document.querySelector<HTMLElement>('[data-readout]')!;
  const counter = document.querySelector<HTMLElement>('[data-counter]')!;
  const power = document.querySelector<HTMLButtonElement>('[data-power]')!;
  const play = document.querySelector<HTMLButtonElement>('[data-play]')!;
  const items = [...document.querySelectorAll<HTMLElement>('[data-chapter]')];
  const rail = [...document.querySelectorAll<HTMLButtonElement>('[data-go]')];

  // The block the gripper works on.
  const block = new THREE.Mesh(
    new THREE.BoxGeometry(0.022, 0.022, 0.022),
    new THREE.MeshStandardMaterial({ color: EMBER, roughness: 0.5 }),
  );
  block.castShadow = true;
  const target = new THREE.Mesh(
    new THREE.TorusGeometry(0.016, 0.0016, 8, 48),
    new THREE.MeshBasicMaterial({ color: EMBER, depthTest: false }),
  );
  target.renderOrder = 10;
  stage.scene.add(block, target);

  // One view that holds everything any chapter shows.
  arm.setPose(model.home, 0.03);
  const reach = [
    [-0.085, 0, 0],
    [0.29, 0, 0],
    [0.24, 0, 0.29],
    [-0.085, 0, 0.29],
  ].map(([x, y, z]) => new THREE.Vector3(x, y, z));
  stage.frame(reach);

  let chapter = -1;
  let time = 0;
  let powered = false;
  const glow = { amount: 0 };
  const q = [...model.home];
  let opening = 0.03;

  const added: Record<number, string[]> = {
    [WRIST]: ['base', 'turret', 'wrist', 'hand'],
    [GRIPPER]: ['finger_left', 'finger_right'],
  };

  function go(next: number) {
    if (next === chapter) return;
    const previous = chapter;
    chapter = next;
    time = 0;
    powered = false;
    const real = chapter >= WRIST;
    arm.group.visible = real;
    rig.group.visible = !real;
    arm.show(chapter >= GRIPPER ? ALL : BODY, chapter === ON);
    block.visible = chapter === GRIPPER;
    target.visible = chapter === CONTROL;
    power.hidden = chapter !== NO_BRAKES;
    power.textContent = 'Power back on';
    counter.textContent = String(chapter + 1);
    items.forEach((el, i) => el.toggleAttribute('data-active', i === chapter));
    rail.forEach((el, i) => {
      el.toggleAttribute('data-done', i < chapter);
      if (i === chapter) el.setAttribute('aria-current', 'step');
      else el.removeAttribute('aria-current');
    });
    gsap.killTweensOf(glow);
    const fresh = next > previous ? (added[next] ?? []) : [];
    glow.amount = still || !fresh.length ? 0 : 0.9;
    arm.glow(fresh, glow.amount);
    gsap.to(glow, { amount: 0, duration: 1.6, onUpdate: () => arm.glow(fresh, glow.amount) });
  }

  power.addEventListener('click', () => {
    powered = !powered;
    time = 0;
    power.textContent = powered ? 'Cut the power' : 'Power back on';
  });

  /** Where the joints and fingers want to be, `t` seconds into a chapter. */
  function wanted(t: number): { pose: number[]; opening: number } {
    const s = (rate: number, phase = 0) => Math.sin(t * rate + phase);
    const at = (waist: number, shoulder: number, elbow: number, roll: number, pitch: number) =>
      [waist, shoulder, elbow, roll, pitch].map((a) => a * rad);
    switch (chapter) {
      // It strains upwards, then gives up and sags.
      case STICKS:
        return { pose: at(0, 14 + 16 * Math.max(0, s(1.6)) ** 3, -34, 0, 0), opening };
      case GEARS:
        return { pose: at(0, 72 + 30 * s(0.9), -62 + 24 * s(0.9, 1), 0, 0), opening };
      case ANGLES:
        return { pose: at(0, 70 + 35 * s(0.6), -70 + 35 * s(0.8, 2), 0, 0), opening };
      case WRIST:
        return { pose: at(55 * s(0.6), 95 + 12 * s(0.5), -80, 60 * s(1.1), -40 + 30 * s(0.9)), opening };
      case GRIPPER:
        return { pose: at(0, 68, -84, 0, -60), opening: 0.022 + 0.016 * Math.max(0, s(1.8)) };
      case NO_BRAKES:
        return powered ? { pose: model.home, opening: 0.03 } : { pose: SLUMPED, opening: 0.03 };
      case CONTROL: {
        const point: Vec = [0.19 + 0.04 * s(0.7), 0.1 * s(1.1), 0.1 + 0.06 * s(0.9, 1)];
        target.position.set(...point);
        const heading = Math.atan2(point[1], point[0]);
        const approach: Vec = [0.5 * Math.cos(heading), 0.5 * Math.sin(heading), -0.866];
        const best = solve(model, point, approach)
          .filter((found) => found.within)
          .sort((a, b) => distance(a.q) - distance(b.q))[0];
        return { pose: best?.q ?? [...q], opening: 0.03 };
      }
      default:
        return { pose: at(24 * s(0.4), 100 + 9 * s(0.6), -84 + 14 * s(0.6, 1.4), 26 * s(0.5), -34 + 16 * s(0.7)), opening: 0.02 + 0.012 * s(1) };
    }
  }
  const distance = (pose: number[]) => pose.reduce((sum, a, i) => sum + Math.abs(a - q[i]!), 0);
  const degrees = (i: number) => `${joints[i]!.name.replace('_', ' ')} ${Math.round(q[i]! / rad)}°`;

  function caption() {
    if (chapter === STICKS) return 'shoulder: cannot hold the weight';
    if (chapter === GEARS) return 'slower, and stronger';
    if (chapter === ANGLES) return `${degrees(1)} · ${degrees(2)}`;
    if (chapter === NO_BRAKES) return powered ? 'power on · holding' : 'power off · falling';
    if (chapter === CONTROL) return joints.map((_, i) => degrees(i)).join(' · ');
    return 'drag to turn';
  }

  stage.onFrame((dt) => {
    time += still ? 0 : dt;
    const goal = wanted(still ? 2 : time);
    // Falling speeds up like a dropped thing; everything else eases in.
    const falling = chapter === NO_BRAKES && !powered;
    const rate = still ? 1 : 1 - Math.exp(-(falling ? Math.min(9, time * time * 6) : 7) * dt);
    goal.pose.forEach((angle, i) => (q[i] = q[i]! + (angle - q[i]!) * rate));
    opening += (goal.opening - opening) * rate;
    arm.setPose(q, opening);
    rig.pose(q, chapter, still ? 0 : time * 0.9);
    if (block.visible) block.position.set(...forward(model, q).position);
    target.quaternion.copy(stage.camera.quaternion);
    readout.textContent = caption();
    readout.toggleAttribute('data-bad', chapter === STICKS || falling);
  });

  // The chapter under the reading line is the one on screen.
  const narrow = window.matchMedia('(max-width: 900px)').matches;
  const seen = new IntersectionObserver(
    (entries) => {
      for (const entry of entries)
        if (entry.isIntersecting) go(Number((entry.target as HTMLElement).dataset.chapter));
    },
    { rootMargin: narrow ? '-75% 0px -24% 0px' : '-50% 0px -49% 0px' },
  );
  items.forEach((el) => seen.observe(el));
  go(0);

  const scrollTo = (i: number) => {
    const box = items[i]!.getBoundingClientRect();
    // On a phone the plate covers the top, so the chapter starts just under it.
    const top = narrow
      ? box.top - document.querySelector<HTMLElement>('.plate')!.offsetHeight
      : box.top + box.height / 2 - window.innerHeight / 2;
    window.scrollBy({ top, behavior: still ? 'auto' : 'smooth' });
  };
  rail.forEach((button, i) =>
    button.addEventListener('click', () => {
      halt();
      scrollTo(i);
    }),
  );

  // Play walks through the chapters until the reader takes over.
  let timer = 0;
  function halt() {
    window.clearInterval(timer);
    timer = 0;
    play.textContent = 'Play the build';
  }
  play.addEventListener('click', () => {
    if (timer) return halt();
    let next = 0;
    scrollTo(next);
    play.textContent = 'Stop';
    timer = window.setInterval(() => {
      if (++next < items.length) scrollTo(next);
      else halt();
    }, SECONDS_PER_CHAPTER * 1000);
  });
  for (const type of ['wheel', 'touchstart', 'keydown'] as const)
    window.addEventListener(
      type,
      (event) => {
        if (timer && !(event.target as Element).closest?.('[data-play]')) halt();
      },
      { passive: true },
    );
}

if (host) start(host);
