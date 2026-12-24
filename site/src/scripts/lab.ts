// Plays recorded simulations: tabs, transport controls and a live error trace.
import * as THREE from 'three';
import modelJson from '../../../robot/generated/model.json';
import { loadArm } from '../lib/arm3d';
import { forward, type Model } from '../lib/robot';
import { createStage, reducedMotion } from '../lib/stage';

const model = modelJson as unknown as Model;

interface Replay {
  fps: number;
  q: number[][];
  opening: number[];
  commanded?: number[][];
  object?: number[][];
  place?: number[];
  payload_kg?: number;
  outcome?: string;
  /** Several engines' versions of one trial, drawn side by side. */
  runs?: Run[];
}

interface Run {
  engine: string;
  outcome: string;
  q: number[][];
  opening: number[];
  object: number[][];
}

const ENGINE_NAMES: Record<string, string> = {
  mujoco: 'MuJoCo',
  gazebo: 'Gazebo',
  'coppelia-bullet': 'CoppeliaSim',
};

const $ = <T extends Element = HTMLElement>(s: string) => document.querySelector(s) as unknown as T;

async function start() {
  const host = $('#lab-view');
  const base = document.body.dataset.base!;
  const stage = createStage(host, { position: [0.5, -0.68, 0.43], target: [0.11, 0, 0.09] });
  const [arm, ghost] = await Promise.all([loadArm(model, base), loadArm(model, base, { ghost: true })]);
  stage.scene.add(arm.group, ghost.group);

  const cylinder = new THREE.CylinderGeometry(0.01, 0.01, 0.05, 32);
  cylinder.rotateX(Math.PI / 2);
  const object = new THREE.Mesh(
    cylinder,
    new THREE.MeshStandardMaterial({ color: 0xc03f13, roughness: 0.4 }),
  );
  object.castShadow = true;
  const goal = new THREE.Mesh(
    new THREE.RingGeometry(0.018, 0.021, 48),
    new THREE.MeshBasicMaterial({ color: 0x1d1d1b, side: THREE.DoubleSide }),
  );
  const weight = new THREE.Mesh(
    new THREE.SphereGeometry(0.022, 24, 16),
    new THREE.MeshStandardMaterial({ color: 0x1d1d1b, roughness: 0.35, metalness: 0.3 }),
  );
  stage.scene.add(object, goal, weight);

  // One arm, object and target per engine, spread across the camera's view.
  const across = new THREE.Vector3(0.867, 0.497, 0);
  const rigs = await Promise.all(
    [-1, 0, 1].map(async (side) => {
      const rig = new THREE.Group();
      rig.position.copy(across).multiplyScalar(side * 0.4);
      const view = await loadArm(model, base);
      const item = object.clone();
      const ring = goal.clone();
      rig.add(view.group, item, ring);
      rig.visible = false;
      stage.scene.add(rig);
      return { rig, view, item, ring };
    }),
  );
  const legend = $('[data-engines]');

  const trace = $<HTMLCanvasElement>('[data-trace]');
  const scrub = $<HTMLInputElement>('[data-scrub]');
  const play = $<HTMLButtonElement>('[data-play]');
  const cache = new Map<string, Promise<Replay>>();

  let replay: Replay | undefined;
  let errors: number[] = [];
  let time = 0;
  let speed = 1;
  let playing = !reducedMotion();
  let wanted = '';
  const setPlaying = (on: boolean) => {
    playing = on;
    play.textContent = on ? 'Pause' : 'Play';
    play.setAttribute('aria-pressed', String(on));
  };
  setPlaying(playing);

  const duration = () => (replay ? (replay.q.length - 1) / replay.fps : 0);

  function drawTrace() {
    const w = (trace.width = trace.clientWidth * devicePixelRatio);
    const h = (trace.height = trace.clientHeight * devicePixelRatio);
    const g = trace.getContext('2d')!;
    g.clearRect(0, 0, w, h);
    if (!errors.length) return;
    const top = Math.max(...errors, 1) * 1.5;
    const x = (i: number) => (i / (errors.length - 1)) * w;
    g.beginPath();
    errors.forEach((e, i) => g.lineTo(x(i), h - (e / top) * h));
    g.strokeStyle = '#1d1d1b';
    g.lineWidth = 1.5 * devicePixelRatio;
    g.stroke();
    const at = duration() ? time / duration() : 0;
    g.fillStyle = '#c03f13';
    g.fillRect(at * w - devicePixelRatio, 0, 2 * devicePixelRatio, h);
    g.fillStyle = '#5b5651';
    g.font = `${10 * devicePixelRatio}px "Source Serif 4", serif`;
    g.fillText(
      `TOOL ERROR · PEAK ${Math.max(...errors).toFixed(1)} MM`,
      8 * devicePixelRatio,
      14 * devicePixelRatio,
    );
  }

  let shown = -1;
  async function load(name: string, label: string) {
    wanted = name;
    let data = cache.get(name);
    if (!data) {
      data = fetch(`${base}replays/${name}.json`).then((r) => r.json() as Promise<Replay>);
      cache.set(name, data);
    }
    const next = await data;
    if (wanted !== name) return; // another one was picked meanwhile
    const { runs } = next;
    // A comparison has its timeline in its runs.
    replay = runs ? { ...next, q: runs[0]!.q, opening: runs[0]!.opening } : next;
    time = 0;
    for (const { rig } of rigs) rig.visible = !!runs;
    arm.group.visible = !runs;
    legend.hidden = !runs;
    if (runs) {
      legend.replaceChildren(
        ...runs.map((run) => {
          const cell = document.createElement('span');
          cell.textContent = `${ENGINE_NAMES[run.engine]} · ${run.outcome}`;
          return cell;
        }),
      );
      const seen: THREE.Vector3[] = [];
      runs.forEach((run, n) => {
        const { rig, view, ring } = rigs[n]!;
        ring.position.set(next.place![0]!, next.place![1]!, 0.001);
        const step = Math.max(1, Math.floor(run.q.length / 12));
        for (let i = 0; i < run.q.length; i += step) {
          view.setPose(run.q[i]!, run.opening[i]!);
          rig.updateMatrixWorld(true);
          seen.push(...view.corners());
        }
      });
      errors = [];
      ghost.group.visible = object.visible = goal.visible = weight.visible = false;
      stage.frame(seen);
      shown = -1;
      trace.hidden = true;
      $('[data-hud="name"]').textContent = label;
      return;
    }
    errors = (next.commanded ?? []).map((c, i) => {
      const a = forward(model, next.q[i]!).position;
      const b = forward(model, c).position;
      return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) * 1000;
    });
    ghost.group.visible = !!next.commanded;
    object.visible = !!next.object;
    goal.visible = !!next.place;
    if (next.place) goal.position.set(next.place[0]!, next.place[1]!, 0.001);
    weight.visible = !!next.payload_kg;
    // Frame the whole recording, not just its first pose.
    const swept: THREE.Vector3[] = [];
    const step = Math.max(1, Math.floor(next.q.length / 20));
    for (let i = 0; i < next.q.length; i += step) {
      arm.setPose(next.q[i]!, next.opening[i]!);
      swept.push(...arm.corners());
      const o = next.object?.[i];
      if (o) swept.push(new THREE.Vector3(o[0], o[1], o[2]));
    }
    if (next.place) swept.push(new THREE.Vector3(next.place[0], next.place[1], 0));
    stage.frame(swept);
    shown = -1;
    trace.hidden = !errors.length;
    $('[data-hud="name"]').textContent = label;
    drawTrace();
  }

  const up = new THREE.Vector3(0, 0, 1);
  const axis = new THREE.Vector3();
  // Footage plays only while it is on screen.
  if (!reducedMotion()) {
    const watch = new IntersectionObserver(
      (entries) => {
        for (const { target, isIntersecting } of entries) {
          const clip = target as HTMLVideoElement;
          if (isIntersecting) clip.play().catch(() => {});
          else clip.pause();
        }
      },
      { threshold: 0.5 },
    );
    for (const clip of document.querySelectorAll('[data-clip]')) watch.observe(clip);
  }

  stage.onFrame((dt) => {
    if (!replay) return;
    const last = replay.q.length - 1;
    if (playing) {
      time += dt * speed;
      // Hold the last frame for a second before starting again.
      if (time > duration() + 1) time = 0;
    }
    const f = Math.min(last, time * replay.fps);
    const i = Math.floor(f);
    const j = Math.min(last, i + 1);
    const mix = (rows: number[][]) => rows[i]!.map((v, k) => v + (rows[j]![k]! - v) * (f - i));
    const q = mix(replay.q);
    arm.setPose(q, replay.opening[i]!);
    replay.runs?.forEach((run, n) => {
      const { view, item } = rigs[n]!;
      view.setPose(mix(run.q), run.opening[i]!);
      const [x, y, z, ux, uy, uz] = mix(run.object);
      item.position.set(x!, y!, z!);
      item.quaternion.setFromUnitVectors(up, axis.set(ux!, uy!, uz!).normalize());
    });
    if (replay.commanded) ghost.setPose(mix(replay.commanded), replay.opening[i]!);
    if (replay.object) {
      const [x, y, z, ux, uy, uz] = mix(replay.object);
      object.position.set(x!, y!, z!);
      object.quaternion.setFromUnitVectors(up, axis.set(ux!, uy!, uz!).normalize());
    }
    if (weight.visible) weight.position.set(...forward(model, q).position);
    if (f !== shown) {
      shown = f;
      scrub.value = String((f / last) * 1000);
      $('[data-time]').textContent = `${(f / replay.fps).toFixed(2)} / ${duration().toFixed(2)} s`;
      $('[data-hud="error"]').textContent = errors.length
        ? `${errors[i]!.toFixed(1)} mm off command`
        : (replay.outcome ?? '');
      drawTrace();
    }
  });

  const seek = (fraction: number) => {
    time = Math.max(0, Math.min(1, fraction)) * duration();
    setPlaying(false);
  };
  scrub.addEventListener('input', () => seek(+scrub.value / 1000));
  const seekTrace = (e: PointerEvent) => {
    const box = trace.getBoundingClientRect();
    seek((e.clientX - box.left) / box.width);
  };
  trace.addEventListener('pointerdown', (e) => {
    trace.setPointerCapture(e.pointerId);
    seekTrace(e);
  });
  trace.addEventListener('pointermove', (e) => e.buttons && seekTrace(e));
  play.addEventListener('click', () => setPlaying(!playing));
  for (const button of document.querySelectorAll<HTMLButtonElement>('[data-speed]'))
    button.addEventListener('click', () => {
      speed = Number(button.dataset.speed);
      for (const other of document.querySelectorAll('[data-speed]'))
        other.setAttribute('aria-pressed', String(other === button));
    });

  const press = (button: HTMLButtonElement) => {
    for (const other of button.parentElement!.querySelectorAll('[data-replay]'))
      other.setAttribute('aria-pressed', String(other === button));
    setPlaying(!reducedMotion());
    load(button.dataset.replay!, button.textContent!.trim());
  };
  for (const button of document.querySelectorAll<HTMLButtonElement>('[data-replay]'))
    button.addEventListener('click', () => press(button));

  const tabs = [...document.querySelectorAll<HTMLButtonElement>('[data-tab]')];
  function open(id: string) {
    const tab = tabs.find((t) => t.dataset.tab === id) ?? tabs[0]!;
    for (const t of tabs) t.setAttribute('aria-selected', String(t === tab));
    for (const panel of document.querySelectorAll<HTMLElement>('[data-panel]'))
      panel.hidden = panel.dataset.panel !== tab.dataset.tab;
    press($(`[data-panel="${tab.dataset.tab}"] [data-replay]`));
  }
  for (const tab of tabs)
    tab.addEventListener('click', () => {
      history.replaceState(null, '', `#${tab.dataset.tab}`);
      open(tab.dataset.tab!);
    });
  addEventListener('hashchange', () => open(location.hash.slice(1)));
  open(location.hash.slice(1));
}

start();
