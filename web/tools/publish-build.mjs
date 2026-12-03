// Copy the single-file build to the Python package, where export_viewer
// fills it with a replay, and check that it still carries the marks that
// the export replaces.
import { copyFileSync, readFileSync, statSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const built = resolve(here, '..', 'dist', 'index.html');
const target = resolve(here, '..', '..', 'src', 'ios_mission_planner', 'viz', 'static', 'viewer.html');

const html = readFileSync(built, 'utf8');
for (const mark of ['@@IOS_REPLAY_DATA@@', '@@IOS_REPLAY_TEXTURES@@', '@@IOS_REPLAY_TITLE@@']) {
  const count = html.split(mark).length - 1;
  if (count !== 1) {
    console.error(`the build contains ${mark} ${count} times instead of once`);
    process.exit(1);
  }
}
copyFileSync(built, target);
console.log(`viewer.html: ${(statSync(target).size / 1024).toFixed(0)} kB -> ${target}`);
