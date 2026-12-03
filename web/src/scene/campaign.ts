// A Monte Carlo campaign in the scene: every run as a thin line, coloured by
// its outcome, and the selected run highlighted, with the deputy flying it.

import * as THREE from 'three';
import { lvlhArrayToScene } from '../math/frames';
import type { Replay } from '../replay/format';
import { requireChannel } from '../replay/format';

export const OUTCOME_COLORS: Record<string, string> = {
  docked: '#0aac23',
  aborted: '#fbb315',
  'contact out of limits': '#f18a59',
  collision: '#dc3c3d',
  timeout: '#8d99ab',
};

export interface CampaignRun {
  index: number;
  seed: number;
  outcome: string;
  start: number;
  end: number;
}

export class CampaignView {
  readonly group = new THREE.Group();
  readonly runs: CampaignRun[];
  private readonly lines: THREE.Line[] = [];
  private selected = -1;
  readonly t: Float32Array;
  readonly position: Float32Array;
  readonly attitude: Float32Array;
  readonly phase: Uint8Array;
  readonly duration: number;

  constructor(replay: Replay) {
    const header = replay.header;
    const offsets = requireChannel(replay, 'run_offsets').data as Uint32Array;
    this.t = requireChannel(replay, 'traj_t').data as Float32Array;
    this.position = requireChannel(replay, 'traj_pos').data as Float32Array;
    this.attitude = requireChannel(replay, 'traj_att').data as Float32Array;
    this.phase = requireChannel(replay, 'traj_phase').data as Uint8Array;
    this.runs = (header.runs ?? []).map((run, index) => ({
      index, seed: run.seed, outcome: run.outcome, start: offsets[index], end: offsets[index + 1],
    }));
    this.duration = Math.max(...this.runs.map((r) => this.t[r.end - 1] ?? 0), 1);

    const scene = new THREE.Vector3();
    for (const run of this.runs) {
      const points: THREE.Vector3[] = [];
      for (let k = run.start; k < run.end; k++) points.push(lvlhArrayToScene(this.position, 3 * k, scene).clone());
      const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), new THREE.LineBasicMaterial({
        color: new THREE.Color(OUTCOME_COLORS[run.outcome] ?? '#8d99ab'), transparent: true, opacity: 0.35, depthWrite: false,
      }));
      line.frustumCulled = false;
      line.userData.run = run.index;
      this.lines.push(line);
      this.group.add(line);
    }
  }

  select(index: number): void {
    this.selected = index;
    this.lines.forEach((line, i) => {
      const material = line.material as THREE.LineBasicMaterial;
      material.opacity = index < 0 ? 0.35 : i === index ? 1 : 0.12;
      line.renderOrder = i === index ? 5 : 0;
    });
  }

  get selection(): number {
    return this.selected;
  }

  /** Index of the run whose trajectory passes closest to a ray, within a tolerance in pixels. */
  pick(raycaster: THREE.Raycaster): number {
    const hits = raycaster.intersectObjects(this.lines, false);
    return hits.length ? (hits[0].object.userData.run as number) : -1;
  }

  /** Sample of the selected run at a time: [k, f] over its samples. */
  locate(run: CampaignRun, time: number): [number, number] {
    let low = run.start, high = run.end - 1;
    if (time <= this.t[low]) return [low, 0];
    if (time >= this.t[high]) return [high, 0];
    while (high - low > 1) {
      const middle = (low + high) >> 1;
      if (this.t[middle] <= time) low = middle; else high = middle;
    }
    const span = this.t[low + 1] - this.t[low];
    return [low, span > 0 ? (time - this.t[low]) / span : 0];
  }
}
