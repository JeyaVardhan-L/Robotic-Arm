// Copy what the 3D views load: meshes of the arm and recorded simulations.
import { cpSync, rmSync } from 'node:fs';

for (const [from, to] of [
  ['../robot/generated/meshes', 'public/meshes'],
  ['../results/replays', 'public/replays'],
  ['../results/plots', 'public/plots'],
]) {
  rmSync(to, { recursive: true, force: true });
  cpSync(from, to, { recursive: true });
}
