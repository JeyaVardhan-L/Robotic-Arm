// Copy the lab clips next to the pages. They live in results/ and are not duplicated in git.
import { cpSync, mkdirSync } from 'node:fs';
mkdirSync('public/clips', { recursive: true });
cpSync('../results/clips', 'public/clips', { recursive: true });
