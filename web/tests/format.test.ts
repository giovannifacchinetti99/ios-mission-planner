import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { decodeReplay } from '../src/replay/format';
import { quaternionAt, scalarAt, TimeIndex, vectorAt } from '../src/replay/sampler';

const fixture = readFileSync(new URL('./fixtures/small.iosr', import.meta.url));

describe('replay files written by the Python package', () => {
  it('decode with their header and every channel type', async () => {
    const replay = await decodeReplay(new Uint8Array(fixture));
    expect(replay.header.format).toBe('ios-replay');
    expect(replay.header.version).toBe(1);
    expect(replay.header.title).toBe('fixture');
    const t = replay.channels.get('t')!;
    expect(t.data).toBeInstanceOf(Float64Array);
    expect(Array.from(t.data)).toEqual([0, 1, 2.5, 4]);
    const position = replay.channels.get('rel_pos')!;
    expect(position.shape).toEqual([4, 3]);
    expect(position.width).toBe(3);
    expect(position.unit).toBe('m');
    expect(Array.from(replay.channels.get('phase')!.data)).toEqual([0, 0, 5, 6]);
    expect(Array.from(replay.channels.get('counts')!.data)).toEqual([1, -2, 3]);
  });

  it('interpolate in time', async () => {
    const replay = await decodeReplay(new Uint8Array(fixture));
    const index = new TimeIndex(replay.channels.get('t')!.data as Float64Array);
    expect(index.locate(-1)).toEqual([0, 0]);
    expect(index.locate(10)).toEqual([3, 0]);
    const [k, f] = index.locate(1.75);
    expect(k).toBe(1);
    expect(f).toBeCloseTo(0.5);
    expect(vectorAt(replay.channels.get('rel_pos')!, k, f, [0, 0, 0])[1]).toBeCloseTo(-6.5);
    expect(scalarAt(replay.channels.get('t')!, k, f)).toBeCloseTo(1.75);
    // half way between 10 and 20 degrees about z: 15 degrees
    const q = quaternionAt(replay.channels.get('att')!, k, f, [0, 0, 0, 0]);
    expect(2 * Math.atan2(q[2], q[3]) * 180 / Math.PI).toBeCloseTo(15, 3);
  });

  it('refuses what is not a replay', async () => {
    await expect(decodeReplay(new TextEncoder().encode('hello world, not a replay'))).rejects.toThrow();
  });
});
