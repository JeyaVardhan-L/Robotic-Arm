// A camera, lights and floor around the arm, rendering only while on screen.

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

export interface Stage {
  scene: THREE.Scene;
  camera: THREE.PerspectiveCamera;
  controls: OrbitControls;
  canvas: HTMLCanvasElement;
  /** Called before each frame with the seconds since the last one. */
  onFrame(callback: (dt: number) => void): void;
  /** Centre these world points in the view and fit them, now and after resizes. */
  frame(points: THREE.Vector3[]): void;
}

export function createStage(
  host: HTMLElement,
  { position = [0.34, -0.5, 0.3], target = [0.07, 0, 0.11] } = {},
): Stage {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  host.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.55;
  pmrem.dispose();

  // Robot convention: z is up.
  const camera = new THREE.PerspectiveCamera(32, 1, 0.01, 20);
  camera.up.set(0, 0, 1);
  camera.position.fromArray(position);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.fromArray(target);
  controls.enableZoom = false; // the page keeps the scroll wheel
  controls.enablePan = false;
  controls.enableDamping = true;
  controls.maxPolarAngle = Math.PI * 0.52;
  controls.update();
  renderer.domElement.style.touchAction = 'pan-y';

  const sun = new THREE.DirectionalLight(0xffffff, 2.2);
  sun.position.set(0.3, -0.35, 0.8);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  Object.assign(sun.shadow.camera, {
    left: -0.45,
    right: 0.45,
    top: 0.45,
    bottom: -0.45,
    near: 0.1,
    far: 2,
  });
  sun.shadow.normalBias = 0.002;
  scene.add(sun);

  const floor = new THREE.Mesh(
    new THREE.PlaneGeometry(2, 2),
    new THREE.ShadowMaterial({ opacity: 0.22 }),
  );
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.GridHelper(0.8, 16, 0x1d1d1b, 0x1d1d1b);
  grid.rotation.x = Math.PI / 2;
  const gridMaterial = grid.material as THREE.LineBasicMaterial;
  gridMaterial.transparent = true;
  gridMaterial.opacity = 0.16;
  scene.add(grid);

  const callbacks: ((dt: number) => void)[] = [];
  let last = performance.now();
  const frame = (now: number) => {
    const dt = Math.min(0.05, (now - last) / 1000);
    last = now;
    for (const callback of callbacks) callback(dt);
    controls.update();
    renderer.render(scene, camera);
  };

  let framed: THREE.Vector3[] = [];
  const fit = () => {
    if (!framed.length) return;
    const direction = camera.position.clone().sub(controls.target).normalize();
    const target = new THREE.Box3().setFromPoints(framed).getCenter(new THREE.Vector3());
    const tan = Math.tan(THREE.MathUtils.degToRad(camera.fov / 2));
    const seen = new THREE.Box2();
    const point = new THREE.Vector3();
    const right = new THREE.Vector3();
    const up = new THREE.Vector3();
    let distance = 1;
    for (let i = 0; i < 12; i++) {
      camera.position.copy(target).addScaledVector(direction, distance);
      camera.lookAt(target);
      camera.updateMatrixWorld();
      seen.makeEmpty();
      for (const p of framed) {
        point.copy(p).project(camera);
        seen.expandByPoint(new THREE.Vector2(point.x, point.y));
      }
      const centre = seen.getCenter(new THREE.Vector2());
      const size = seen.getSize(new THREE.Vector2());
      right.setFromMatrixColumn(camera.matrixWorld, 0);
      up.setFromMatrixColumn(camera.matrixWorld, 1);
      target
        .addScaledVector(right, centre.x * distance * tan * camera.aspect)
        .addScaledVector(up, centre.y * distance * tan);
      // Leave a small margin on the tighter side.
      distance *= Math.max(size.x, size.y) / 2 / 0.9;
    }
    controls.target.copy(target);
    camera.position.copy(target).addScaledVector(direction, distance);
    controls.update();
  };

  new ResizeObserver(() => {
    const { clientWidth: w, clientHeight: h } = host;
    if (!w || !h) return;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    fit();
    renderer.render(scene, camera);
  }).observe(host);

  new IntersectionObserver(([entry]) => {
    last = performance.now();
    renderer.setAnimationLoop(entry!.isIntersecting ? frame : null);
  }).observe(host);

  return {
    scene,
    camera,
    controls,
    canvas: renderer.domElement,
    onFrame: (callback) => callbacks.push(callback),
    frame: (points) => {
      framed = points;
      fit();
    },
  };
}

export const reducedMotion = () => window.matchMedia('(prefers-reduced-motion: reduce)').matches;
