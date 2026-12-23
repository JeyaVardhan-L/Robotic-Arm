// The hero: the arm appears as a line drawing, then fills in as the printed robot.
import { gsap } from 'gsap';
import * as THREE from 'three';
import modelJson from '../../../robot/generated/model.json';
import { loadArm } from '../lib/arm3d';
import type { Model } from '../lib/robot';
import { createStage, reducedMotion } from '../lib/stage';

const model = modelJson as unknown as Model;
const host = document.getElementById('hero-view');

async function start(host: HTMLElement) {
  const stage = createStage(host, { position: [0.28, -0.53, 0.27], target: [0.075, 0, 0.12] });
  const arm = await loadArm(model, document.body.dataset.base!);
  stage.scene.add(arm.group);
  const still = reducedMotion();

  const build = { t: still ? 1 : 0 };
  arm.setBuild(build.t);
  const buildTo = (t: number, delay = 0) =>
    gsap.to(build, {
      t,
      delay,
      duration: still ? 0 : 1.4,
      ease: 'power2.inOut',
      overwrite: true,
      onUpdate: () => arm.setBuild(build.t),
    });
  if (!still) buildTo(1, 1.3);

  const buttons = document.querySelectorAll<HTMLButtonElement>('[data-build]');
  for (const button of buttons)
    button.addEventListener('click', () => {
      buttons.forEach((b) => b.setAttribute('aria-pressed', String(b === button)));
      buildTo(Number(button.dataset.build));
    });

  const svg = host.querySelector<SVGSVGElement>('.leaders')!;
  const notes = [...host.querySelectorAll<HTMLElement>('.note')].map((el) => {
    const [link, x, y, z] = el.dataset.at!.split(',') as [string, string, string, string];
    const path = document.createElementNS('http://www.w3.org/2000/svg', 'path');
    svg.appendChild(path);
    return { el, path, link, at: [+x, +y, +z] as const, dx: +el.dataset.dx!, dy: +el.dataset.dy! };
  });

  // A slow idle motion around the home pose.
  let time = 0;
  const screen = new THREE.Vector3();
  const pose = (time: number) => {
    const s = (rate: number, phase = 0) => Math.sin(time * rate + phase);
    const d = Math.PI / 180;
    arm.setPose(
      [
        22 * d * s(0.35),
        (100 + 9 * s(0.5)) * d,
        (-84 + 14 * s(0.5, 1.4)) * d,
        26 * d * s(0.42, 0.6),
        (-34 + 16 * s(0.6, 2)) * d,
      ],
      0.02 + 0.014 * s(0.9),
    );
  };
  // Centre on everything the idle motion sweeps through, so it never drifts off.
  const swept: THREE.Vector3[] = [];
  for (let t = 0; t < 36; t += 1.5) {
    pose(t);
    swept.push(...arm.corners());
  }
  stage.frame(swept);

  stage.onFrame((dt) => {
    time += still ? 0 : dt;
    pose(time);
    for (const note of notes) {
      screen.copy(arm.point(note.link, ...note.at)).project(stage.camera);
      const x = ((screen.x + 1) / 2) * host.clientWidth;
      const y = ((1 - screen.y) / 2) * host.clientHeight;
      const width = note.el.offsetWidth;
      const left = Math.max(2, Math.min(host.clientWidth - width - 2, x + note.dx));
      const top = Math.max(2, Math.min(host.clientHeight - 30, y + note.dy));
      note.el.style.transform = `translate(${left}px, ${top}px)`;
      const from = { x: left + width / 2, y: note.dy > 0 ? top + 2 : top + 28 };
      note.path.setAttribute(
        'd',
        `M${from.x} ${from.y}Q${from.x} ${y} ${x} ${y}m-3 0a3 3 0 1 0 6 0a3 3 0 1 0 -6 0`,
      );
    }
  });
}

if (host) start(host);
