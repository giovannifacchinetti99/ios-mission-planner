// The timeline: the phases flown, the events (burns, phase changes,
// aborts, supervisor actions), the moments without relative measurements,
// the eclipses, and the cursor of the playback. Drag to scrub; hover for
// what happened there.

import type { EventInfo, PhaseInfo } from '../replay/format';
import { el, formatClock, hideTooltip, showTooltip, tooltipRow } from './dom';

const EVENT_COLORS: Record<string, string> = {
  burn: '#f0a030', phase: '#cfd8e6', abort: '#b07ce8', supervisor: '#ff6b66', contact: '#4cc070', capture: '#4cc070',
};

export interface TimelineData {
  start: number;
  end: number;
  phases: PhaseInfo[];
  events: EventInfo[];
  /** Intervals without a valid relative measurement, [start, end] pairs. */
  dropouts: [number, number][];
  /** Intervals in eclipse. */
  eclipses: [number, number][];
}

export class Timeline {
  readonly element: HTMLDivElement;
  private readonly canvas: HTMLCanvasElement;
  private data: TimelineData;
  private time = 0;
  private dragging = false;

  constructor(data: TimelineData, private readonly onSeek: (time: number) => void) {
    this.data = data;
    this.canvas = el('canvas');
    this.element = el('div', { class: 'timeline', role: 'slider', 'aria-label': 'Time', tabindex: '0' }, this.canvas);
    this.element.addEventListener('pointerdown', (event) => {
      this.dragging = true;
      this.element.setPointerCapture(event.pointerId);
      this.seekTo(event.clientX);
    });
    this.element.addEventListener('pointermove', (event) => {
      if (this.dragging) this.seekTo(event.clientX);
      this.hover(event.clientX, event.clientY);
    });
    const stop = () => { this.dragging = false; };
    this.element.addEventListener('pointerup', stop);
    this.element.addEventListener('pointercancel', stop);
    this.element.addEventListener('pointerleave', hideTooltip);
    this.element.addEventListener('keydown', (event) => {
      const step = (this.data.end - this.data.start) / 200;
      if (event.key === 'ArrowRight') { this.onSeek(Math.min(this.time + step, this.data.end)); event.preventDefault(); }
      if (event.key === 'ArrowLeft') { this.onSeek(Math.max(this.time - step, this.data.start)); event.preventDefault(); }
    });
  }

  setData(data: TimelineData): void {
    this.data = data;
  }

  private x(time: number, width: number): number {
    const span = this.data.end - this.data.start || 1;
    return ((time - this.data.start) / span) * width;
  }

  private timeAt(clientX: number): number {
    const box = this.canvas.getBoundingClientRect();
    const fraction = Math.min(Math.max((clientX - box.left) / box.width, 0), 1);
    return this.data.start + fraction * (this.data.end - this.data.start);
  }

  private seekTo(clientX: number): void {
    this.onSeek(this.timeAt(clientX));
  }

  private hover(clientX: number, clientY: number): void {
    const time = this.timeAt(clientX);
    const box = this.canvas.getBoundingClientRect();
    const rows: Node[] = [];
    // nearest event within a few pixels
    let nearest: EventInfo | null = null, best = 6;
    for (const event of this.data.events) {
      const distance = Math.abs(this.x(event.t, box.width) - (clientX - box.left));
      if (distance < best) { best = distance; nearest = event; }
    }
    if (nearest) {
      rows.push(el('div', { class: 'head', text: `${formatClock(nearest.t)} · ${nearest.kind}` }));
      rows.push(tooltipRow(nearest.label, nearest.phase && nearest.phase !== nearest.label ? nearest.phase : '',
        EVENT_COLORS[nearest.kind] ?? '#cfd8e6'));
    } else {
      const phase = this.data.phases.find((p) => (p.start ?? 0) <= time && time <= (p.end ?? 0));
      rows.push(el('div', { class: 'head', text: formatClock(time) }));
      if (phase) rows.push(tooltipRow(phase.label, 'phase', phase.color));
      if (this.data.dropouts.some(([a, b]) => a <= time && time <= b)) rows.push(tooltipRow('no measurement', 'relative sensor', '#ff6b66'));
      if (this.data.eclipses.some(([a, b]) => a <= time && time <= b)) rows.push(tooltipRow('eclipse', 'lighting', '#5f6f8a'));
    }
    showTooltip(clientX, clientY, rows);
  }

  draw(time: number): void {
    this.time = time;
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    const width = this.canvas.clientWidth, height = this.canvas.clientHeight;
    if (this.canvas.width !== Math.round(width * ratio) || this.canvas.height !== Math.round(height * ratio)) {
      this.canvas.width = Math.round(width * ratio);
      this.canvas.height = Math.round(height * ratio);
    }
    const g = this.canvas.getContext('2d')!;
    g.setTransform(ratio, 0, 0, ratio, 0, 0);
    g.clearRect(0, 0, width, height);

    const barTop = 13, barHeight = 7;
    g.fillStyle = '#18233a';
    g.beginPath(); g.roundRect(0, barTop, width, barHeight, 3); g.fill();
    for (const phase of this.data.phases) {
      if (phase.start === undefined || phase.end === undefined) continue;
      const x0 = this.x(phase.start, width), x1 = Math.max(this.x(phase.end, width), x0 + 1.5);
      g.fillStyle = phase.color;
      g.fillRect(x0, barTop, x1 - x0, barHeight);
    }
    // 2px gaps between phases
    g.fillStyle = 'rgba(12,19,34,1)';
    for (const phase of this.data.phases.slice(1)) {
      if (phase.start !== undefined) g.fillRect(this.x(phase.start, width) - 1, barTop, 1.5, barHeight);
    }

    g.fillStyle = '#ff6b66';
    for (const [a, b] of this.data.dropouts) g.fillRect(this.x(a, width), barTop + barHeight + 3, Math.max(this.x(b, width) - this.x(a, width), 1.5), 2);
    g.fillStyle = '#5f6f8a';
    for (const [a, b] of this.data.eclipses) g.fillRect(this.x(a, width), barTop + barHeight + 6, Math.max(this.x(b, width) - this.x(a, width), 1.5), 2);

    for (const event of this.data.events) {
      const x = this.x(event.t, width);
      g.fillStyle = EVENT_COLORS[event.kind] ?? '#cfd8e6';
      g.beginPath();
      g.moveTo(x, 10); g.lineTo(x - 3.5, 3); g.lineTo(x + 3.5, 3); g.closePath();
      g.fill();
    }

    const x = this.x(time, width);
    g.fillStyle = '#ffffff';
    g.fillRect(x - 1.5, 1, 3, height - 2);
    this.element.setAttribute('aria-valuenow', String(Math.round(time)));
  }
}

/** Intervals where a sampled flag is set, as [start, end] pairs of times. */
export function intervals(t: ArrayLike<number>, flag: (k: number) => boolean): [number, number][] {
  const result: [number, number][] = [];
  let start: number | null = null;
  for (let k = 0; k < t.length; k++) {
    const on = flag(k);
    if (on && start === null) start = t[k];
    if (!on && start !== null) { result.push([start, t[k]]); start = null; }
  }
  if (start !== null) result.push([start, t[t.length - 1]]);
  return result;
}
