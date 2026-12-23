// Drag a target; the closed-form IK poses the arm and the meters show the load.
import * as THREE from 'three';
import modelJson from '../../../robot/generated/model.json';
import { loadArm } from '../lib/arm3d';
import { armJoints, holdingTorque, solve, type Model, type Vec } from '../lib/robot';
import { createStage } from '../lib/stage';

const model = modelJson as unknown as Model;
const host = document.getElementById('play-view');
const SAFE = 0.3;
const rad = Math.PI / 180;

async function start(host: HTMLElement) {
  const stage = createStage(host, { position: [0.4, -0.55, 0.36], target: [0.08, 0, 0.1] });
  const arm = await loadArm(model, document.body.dataset.base!);
  stage.scene.add(arm.group);
  arm.setPose(model.home, 0.03);
  // The arm plus the region the target can be dragged through.
  const reach = [
    [0.36, 0, 0],
    [0.34, 0, 0.22],
    [0.05, 0, 0.36],
    [0.1, 0.2, 0.1],
    [0.1, -0.2, 0.1],
  ].map(([x, y, z]) => new THREE.Vector3(x, y, z));
  stage.frame([...arm.corners(), ...reach]);

  const marker = new THREE.Group();
  const orange = new THREE.MeshBasicMaterial({ color: 0xc03f13, depthTest: false });
  const ball = new THREE.Mesh(new THREE.SphereGeometry(0.008, 20, 14), orange);
  const ring = new THREE.Mesh(new THREE.TorusGeometry(0.018, 0.0012, 8, 48), orange);
  marker.add(ball, ring);
  marker.renderOrder = ball.renderOrder = ring.renderOrder = 10;
  const drop = new THREE.Line(
    new THREE.BufferGeometry(),
    new THREE.LineDashedMaterial({ color: 0xc03f13, dashSize: 0.008, gapSize: 0.006 }),
  );
  stage.scene.add(marker, drop);

  const input = (name: string) => document.querySelector<HTMLInputElement>(`[data-in="${name}"]`)!;
  const inputs = { z: input('z'), r: input('r'), h: input('h'), t: input('t'), m: input('m') };
  const units = { z: ' mm', r: ' mm', h: '°', t: '° down', m: ' g' } as const;
  const status = host.querySelector<HTMLElement>('[data-status]')!;
  const meters = [...document.querySelectorAll<HTMLElement>('[data-meter]')];
  const values = [...document.querySelectorAll<HTMLElement>('[data-value]')];
  const joints = armJoints(model);

  let goal = [...model.home];
  const q = [...model.home];

  const target = (): Vec => {
    const r = +inputs.r.value / 1000;
    const h = +inputs.h.value * rad;
    return [r * Math.cos(h), r * Math.sin(h), +inputs.z.value / 1000];
  };

  function update() {
    for (const key of Object.keys(inputs) as (keyof typeof inputs)[])
      document.querySelector(`[data-out="${key}"]`)!.textContent = inputs[key].value + units[key];
    const p = target();
    const h = +inputs.h.value * rad;
    const t = +inputs.t.value * rad;
    const approach: Vec = [Math.cos(t) * Math.cos(h), Math.cos(t) * Math.sin(h), -Math.sin(t)];
    const found = solve(model, p, approach).filter((s) => s.within);
    // The branch nearest to where the arm is now.
    const cost = (s: number[]) => s.reduce((sum, a, i) => sum + Math.abs(a - q[i]!), 0);
    const best = found.sort((a, b) => cost(a.q) - cost(b.q))[0];
    if (best) goal = best.q;
    status.textContent = best
      ? `reachable · ${found.length} solution${found.length > 1 ? 's' : ''} within limits`
      : 'out of reach · try another height, reach or tilt';
    status.toggleAttribute('data-bad', !best);
    marker.position.set(...p);
    drop.geometry.setFromPoints([new THREE.Vector3(...p), new THREE.Vector3(p[0], p[1], 0)]);
    drop.computeLineDistances();
  }
  for (const el of Object.values(inputs)) el.addEventListener('input', update);

  // Dragging moves the target in the vertical plane through the waist axis.
  const ray = new THREE.Raycaster();
  const pointer = new THREE.Vector2();
  const hit = new THREE.Vector3();
  let dragging = false;
  const aim = (event: PointerEvent) => {
    const box = stage.canvas.getBoundingClientRect();
    pointer.set(
      ((event.clientX - box.left) / box.width) * 2 - 1,
      1 - ((event.clientY - box.top) / box.height) * 2,
    );
    ray.setFromCamera(pointer, stage.camera);
  };
  stage.canvas.addEventListener('pointerdown', (event) => {
    aim(event);
    const near = ray.ray.distanceToPoint(marker.position) < 0.035;
    if (!near) return;
    dragging = true;
    stage.controls.enabled = false;
    stage.canvas.setPointerCapture(event.pointerId);
    stage.canvas.style.touchAction = 'none';
  });
  stage.canvas.addEventListener('pointermove', (event) => {
    if (!dragging) return;
    aim(event);
    const h = +inputs.h.value * rad;
    const plane = new THREE.Plane(new THREE.Vector3(-Math.sin(h), Math.cos(h), 0), 0);
    if (!ray.ray.intersectPlane(plane, hit)) return;
    inputs.r.value = String(Math.round((hit.x * Math.cos(h) + hit.y * Math.sin(h)) * 1000));
    inputs.z.value = String(Math.round(hit.z * 1000));
    update();
  });
  const release = () => {
    dragging = false;
    stage.controls.enabled = true;
    stage.canvas.style.touchAction = 'pan-y';
  };
  stage.canvas.addEventListener('pointerup', release);
  stage.canvas.addEventListener('pointercancel', release);

  stage.onFrame((dt) => {
    // Move towards the goal no faster than the servos can.
    joints.forEach((joint, i) => {
      const step = (goal[i]! - q[i]!) * (1 - Math.exp(-12 * dt));
      const limit = joint.velocity * dt;
      q[i] = q[i]! + Math.max(-limit, Math.min(limit, step));
    });
    arm.setPose(q, 0.03);
    ring.quaternion.copy(stage.camera.quaternion);
    holdingTorque(model, q, +inputs.m.value / 1000).forEach((torque, i) => {
      const share = Math.abs(torque) / joints[i]!.effort;
      meters[i]!.style.transform = `scaleX(${Math.min(1, share)})`;
      meters[i]!.style.background = share > SAFE ? 'var(--ember)' : 'var(--ink)';
      values[i]!.textContent = `${Math.round(share * 100)}%`;
    });
  });
  update();
}

if (host) start(host);
