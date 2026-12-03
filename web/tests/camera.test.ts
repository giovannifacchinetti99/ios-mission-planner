import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { cameraLabel } from '../src/replay/camera';
import { decodeReplay } from '../src/replay/format';

const fixture = readFileSync(new URL('./fixtures/camera.iosr', import.meta.url));

describe('the label of a camera frame', () => {
  it('projects the keypoints where the simulated camera detected them', async () => {
    const replay = await decodeReplay(new Uint8Array(fixture));
    const att = replay.channels.get('att')!, chief = replay.channels.get('chief_att')!;
    const position = replay.channels.get('rel_pos')!, pixels = replay.channels.get('pose_pixels')!;
    const count = pixels.shape[1];
    let compared = 0;
    for (let k = 0; k < att.shape[0]; k++) {
      const label = cameraLabel(replay.header, att.data.subarray(4 * k, 4 * k + 4), chief.data.subarray(4 * k, 4 * k + 4),
        position.data.subarray(3 * k, 3 * k + 3))!;
      expect(label.keypoints.length).toBe(count);
      for (let j = 0; j < count; j++) {
        const u = pixels.data[(k * count + j) * 2], v = pixels.data[(k * count + j) * 2 + 1];
        if (!Number.isFinite(u)) continue;
        const projected = label.keypoints[j]!;
        // the detections carry a pixel of noise and the replay stores float32
        expect(Math.hypot(projected[0] - u, projected[1] - v)).toBeLessThan(6);
        compared++;
      }
      // a rotation
      const r = label.rotation;
      const det = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
        + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
      expect(det).toBeCloseTo(1, 5);
    }
    expect(compared).toBeGreaterThan(50);
  });
});
