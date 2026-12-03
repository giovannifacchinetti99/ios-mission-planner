// Time lookup and interpolation over the samples of a replay.

import type { Channel } from './format';

export class TimeIndex {
  readonly t: Float64Array | Float32Array;
  readonly count: number;
  readonly start: number;
  readonly end: number;
  private last = 0;

  constructor(t: Float64Array | Float32Array) {
    this.t = t;
    this.count = t.length;
    this.start = t[0] ?? 0;
    this.end = t[t.length - 1] ?? 0;
  }

  /** Index k and fraction f such that time = t[k] + f (t[k+1] - t[k]). */
  locate(time: number): [number, number] {
    const t = this.t;
    const n = this.count;
    if (n < 2 || time <= t[0]) return [0, 0];
    if (time >= t[n - 1]) return [n - 1, 0];
    // playback moves forward: try the last position before searching
    let k = this.last;
    if (k < n - 1 && t[k] <= time && time < t[k + 1]) {
      // same interval
    } else if (k + 1 < n - 1 && t[k + 1] <= time && time < t[k + 2]) {
      k += 1;
    } else {
      let low = 0, high = n - 1;
      while (high - low > 1) {
        const middle = (low + high) >> 1;
        if (t[middle] <= time) low = middle; else high = middle;
      }
      k = low;
    }
    this.last = k;
    const span = t[k + 1] - t[k];
    return [k, span > 0 ? Math.min(Math.max((time - t[k]) / span, 0), 1) : 0];
  }
}

/** Linear interpolation of a scalar channel. */
export function scalarAt(channel: Channel, k: number, f: number, column = 0): number {
  const w = channel.width;
  const n = channel.shape[0];
  const a = channel.data[k * w + column];
  if (f === 0 || k + 1 >= n) return a;
  const b = channel.data[(k + 1) * w + column];
  return a + f * (b - a);
}

/** Linear interpolation of a vector channel into out. */
export function vectorAt(channel: Channel, k: number, f: number, out: number[], width = channel.width): number[] {
  const w = channel.width;
  const n = channel.shape[0];
  const base = k * w;
  const next = Math.min(k + 1, n - 1) * w;
  for (let i = 0; i < width; i++) {
    const a = channel.data[base + i];
    out[i] = a + f * (channel.data[next + i] - a);
  }
  return out;
}

/** Normalized linear interpolation of unit quaternions (x, y, z, w), close to slerp for nearby samples. */
export function quaternionAt(channel: Channel, k: number, f: number, out: number[]): number[] {
  const n = channel.shape[0];
  const a = k * 4;
  const b = Math.min(k + 1, n - 1) * 4;
  const d = channel.data;
  let dot = d[a] * d[b] + d[a + 1] * d[b + 1] + d[a + 2] * d[b + 2] + d[a + 3] * d[b + 3];
  const sign = dot < 0 ? -1 : 1;
  dot = Math.abs(dot);
  let wa = 1 - f, wb = f * sign;
  if (dot < 0.9995 && f > 0) {
    const theta = Math.acos(Math.min(dot, 1));
    const s = Math.sin(theta);
    wa = Math.sin((1 - f) * theta) / s;
    wb = (Math.sin(f * theta) / s) * sign;
  }
  let norm = 0;
  for (let i = 0; i < 4; i++) {
    out[i] = wa * d[a + i] + wb * d[b + i];
    norm += out[i] * out[i];
  }
  norm = Math.sqrt(norm) || 1;
  for (let i = 0; i < 4; i++) out[i] /= norm;
  return out;
}

/** Value of a discrete channel (phase, flags) at the sample at or before the time. */
export function discreteAt(channel: Channel, k: number, column = 0): number {
  return channel.data[k * channel.width + column];
}
