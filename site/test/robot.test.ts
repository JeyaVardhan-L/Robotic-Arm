// The browser port must agree with armkit. Run with `npm test`.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { forward, holdingTorque, solve, type Model, type Vec } from '../src/lib/robot.ts';

// Paths are relative to site/, where npm runs the tests.
const read = (path: string) => JSON.parse(readFileSync(path, 'utf8'));
const model = read('../robot/generated/model.json') as Model;
const cases = read('test/vectors.json') as {
  q: number[];
  position: number[];
  approach: number[];
  torque: number[];
  solutions: number[][];
}[];

const close = (a: number[], b: number[], tolerance: number) =>
  a.forEach((v, i) => assert.ok(Math.abs(v - b[i]!) < tolerance, `${a} vs ${b}`));

test('forward kinematics matches armkit', () => {
  for (const c of cases) {
    const pose = forward(model, c.q);
    close(pose.position, c.position, 1e-7);
    close(pose.approach, c.approach, 1e-7);
  }
});

test('holding torque matches armkit', () => {
  for (const c of cases) close(holdingTorque(model, c.q), c.torque, 1e-6);
});

test('closed-form IK finds the same solutions as armkit', () => {
  for (const c of cases) {
    const found = solve(model, c.position as Vec, c.approach as Vec).filter((s) => s.within);
    assert.equal(found.length, c.solutions.length);
    for (const q of c.solutions)
      assert.ok(found.some((s) => s.q.every((a, i) => Math.abs(a - q[i]!) < 1e-6)));
  }
});
