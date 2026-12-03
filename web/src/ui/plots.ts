// Small plots that follow the playback: a cursor at the current time on
// each, a crosshair and one tooltip for all the series on hover, a click to
// seek. Each plot has one y axis; quantities of different units go in
// different plots. Lines are 2px, the grid recedes, the reference curves
// (limits, bounds) are dashed grey and named in the legend.

import { el, formatClock, formatNumber, hideTooltip, showTooltip, tooltipRow } from './dom';

export const SERIES = ['#338ced', '#e76624', '#00a888'];
export const REFERENCE = '#8d99ab';

export interface PlotSeries {
  label: string;
  color: string;
  y: ArrayLike<number>;
  dashed?: boolean;
  /** Draw only the marker of the current sample, not the line (e.g. a point moving on an xy plot). */
  markerOnly?: boolean;
  /** Independent samples (the runs of a campaign): dots, not a line. */
  points?: boolean;
}

export interface PlotSpec {
  id: string;
  title: string;
  unit: string;
  t: ArrayLike<number>;
  /** Abscissa of each sample when it is not the time. */
  x?: ArrayLike<number>;
  xLabel?: string;
  xUnit?: string;
  logX?: boolean;
  logY?: boolean;
  series: PlotSeries[];
  yMin?: number;
  yMax?: number;
  /** Shaded intervals of time, such as the eclipses. */
  bands?: [number, number][];
  format?: (value: number) => string;
  /** Heading of the tooltip for a sample, instead of its time. */
  pointLabel?: (index: number) => string;
  /** Called when a sample is clicked, instead of seeking to its time. */
  onPick?: (index: number) => void;
  /** The sample to mark, when it is not the one at the current time (the selected run of a campaign). */
  cursorIndex?: () => number;
  /** Rectangle drawn on the plot, such as the limits at contact, in data units. */
  box?: { x0: number; x1: number; y0: number; y1: number; label: string };
}

type Scale = (value: number) => number;

function niceLinearTicks(min: number, max: number, count = 4): number[] {
  const span = max - min || Math.abs(max) || 1;
  const raw = span / count;
  const magnitude = Math.pow(10, Math.floor(Math.log10(raw)));
  const step = [1, 2, 5, 10].map((m) => m * magnitude).find((s) => span / s <= count + 1) ?? 10 * magnitude;
  const ticks: number[] = [];
  for (let v = Math.ceil(min / step) * step; v <= max + step * 1e-9; v += step) ticks.push(Math.abs(v) < step * 1e-9 ? 0 : v);
  return ticks;
}

function decadeTicks(min: number, max: number): number[] {
  const ticks: number[] = [];
  for (let e = Math.floor(Math.log10(min)); e <= Math.ceil(Math.log10(max)); e++) {
    const v = Math.pow(10, e);
    if (v >= min * 0.999 && v <= max * 1.001) ticks.push(v);
  }
  return ticks;
}

function timeTicks(min: number, max: number): number[] {
  const span = max - min || 1;
  const steps = [5, 10, 30, 60, 120, 300, 600, 900, 1800, 3600, 7200, 10800, 21600, 43200, 86400];
  const step = steps.find((s) => span / s <= 6) ?? 86400;
  const ticks: number[] = [];
  for (let v = Math.ceil(min / step) * step; v <= max; v += step) ticks.push(v);
  return ticks;
}

function extent(values: ArrayLike<number>, positiveOnly: boolean): [number, number] {
  let lo = Infinity, hi = -Infinity;
  for (let i = 0; i < values.length; i++) {
    const v = values[i];
    if (!Number.isFinite(v) || (positiveOnly && v <= 0)) continue;
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  return [lo, hi];
}

export class Plot {
  readonly element: HTMLDivElement;
  private readonly canvas: HTMLCanvasElement;
  private cache: HTMLCanvasElement | null = null;
  private cacheKey = '';
  private sx: Scale = (v) => v;
  private sy: Scale = (v) => v;
  private area = { left: 46, right: 8, top: 18, bottom: 18, width: 0, height: 0 };
  private time = 0;
  private hoverIndex: number | null = null;

  constructor(readonly spec: PlotSpec, private readonly onSeek: (time: number) => void) {
    this.canvas = el('canvas', { 'aria-label': spec.title, role: 'img' });
    const legend = el('div', { class: 'plot-legend' });
    const named = spec.series.filter((s) => !s.markerOnly);
    if (named.length >= 2) {
      for (const series of named) {
        const key = el('i', { class: series.dashed ? 'dashed' : '' });
        if (!series.dashed) key.style.background = series.color;
        legend.append(el('span', {}, key, series.label));
      }
    }
    this.element = el('div', { class: 'plot' }, this.canvas,
      el('div', { class: 'plot-title', text: `${spec.title}${spec.unit ? ` [${spec.unit}]` : ''}` }), legend);
    this.canvas.addEventListener('pointermove', (event) => this.hover(event));
    this.canvas.addEventListener('pointerleave', () => { this.hoverIndex = null; hideTooltip(); });
    this.canvas.addEventListener('click', (event) => {
      const index = this.nearestIndex(event);
      if (index === null) return;
      if (this.spec.onPick) this.spec.onPick(index); else this.onSeek(this.spec.t[index]);
    });
  }

  private xs(): ArrayLike<number> {
    return this.spec.x ?? this.spec.t;
  }

  private layout(width: number, height: number): void {
    const spec = this.spec;
    const a = this.area;
    a.width = width - a.left - a.right;
    a.height = height - a.top - a.bottom;
    let [x0, x1] = extent(this.xs(), Boolean(spec.logX));
    let y0 = Infinity, y1 = -Infinity;
    for (const series of spec.series) {
      const [lo, hi] = extent(series.y, Boolean(spec.logY));
      y0 = Math.min(y0, lo); y1 = Math.max(y1, hi);
    }
    if (spec.box) { y0 = Math.min(y0, spec.box.y0); y1 = Math.max(y1, spec.box.y1); }
    if (spec.yMin !== undefined) y0 = spec.yMin;
    if (spec.yMax !== undefined) y1 = spec.yMax;
    if (!Number.isFinite(x0)) { x0 = 0; x1 = 1; }
    if (!Number.isFinite(y0)) { y0 = spec.logY ? 1e-3 : 0; y1 = spec.logY ? 1 : 1; }
    if (spec.logY) {
      y0 = Math.pow(10, Math.floor(Math.log10(y0)));
      y1 = Math.pow(10, Math.ceil(Math.log10(y1)));
      if (y1 / y0 > 1e7) y0 = y1 / 1e7;
    } else {
      const pad = (y1 - y0) * 0.08 || Math.abs(y1) * 0.1 || 1;
      if (spec.yMin === undefined) y0 = y0 >= 0 && y0 - pad < 0 ? 0 : y0 - pad;
      if (spec.yMax === undefined) y1 += pad;
    }
    if (spec.logX) {
      x0 = Math.pow(10, Math.floor(Math.log10(x0)));
      x1 = Math.pow(10, Math.ceil(Math.log10(x1)));
    }
    const lx0 = spec.logX ? Math.log10(x0) : x0, lx1 = spec.logX ? Math.log10(x1) : x1;
    const ly0 = spec.logY ? Math.log10(y0) : y0, ly1 = spec.logY ? Math.log10(y1) : y1;
    this.sx = (v) => a.left + (((spec.logX ? Math.log10(v) : v) - lx0) / (lx1 - lx0 || 1)) * a.width;
    this.sy = (v) => a.top + a.height - (((spec.logY ? Math.log10(v) : v) - ly0) / (ly1 - ly0 || 1)) * a.height;
    this.ranges = { x0, x1, y0, y1 };
  }

  private ranges = { x0: 0, x1: 1, y0: 0, y1: 1 };

  private renderStatic(width: number, height: number, ratio: number): HTMLCanvasElement {
    const spec = this.spec;
    const canvas = document.createElement('canvas');
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
    const g = canvas.getContext('2d')!;
    g.setTransform(ratio, 0, 0, ratio, 0, 0);
    this.layout(width, height);
    const a = this.area, r = this.ranges;
    const format = spec.format ?? ((v: number) => formatNumber(v));

    // eclipse bands
    if (spec.bands && !spec.x) {
      g.fillStyle = 'rgba(95,111,138,0.16)';
      for (const [t0, t1] of spec.bands) {
        const x0 = Math.max(this.sx(t0), a.left), x1 = Math.min(this.sx(t1), a.left + a.width);
        if (x1 > x0) g.fillRect(x0, a.top, x1 - x0, a.height);
      }
    }

    // grid and labels
    g.font = '10px -apple-system, "Segoe UI", sans-serif';
    g.fillStyle = '#7d8ea8';
    g.strokeStyle = 'rgba(126,156,206,0.12)';
    g.lineWidth = 1;
    const yTicks = spec.logY ? decadeTicks(r.y0, r.y1) : niceLinearTicks(r.y0, r.y1);
    g.textAlign = 'right';
    g.textBaseline = 'middle';
    for (const v of yTicks) {
      const y = Math.round(this.sy(v)) + 0.5;
      g.beginPath(); g.moveTo(a.left, y); g.lineTo(a.left + a.width, y); g.stroke();
      g.fillText(spec.logY ? `1e${Math.round(Math.log10(v))}` : format(v), a.left - 5, y);
    }
    const xTicks = spec.x ? (spec.logX ? decadeTicks(r.x0, r.x1) : niceLinearTicks(r.x0, r.x1)) : timeTicks(r.x0, r.x1);
    g.textAlign = 'center';
    g.textBaseline = 'top';
    for (const v of xTicks) {
      const x = Math.round(this.sx(v)) + 0.5;
      g.beginPath(); g.moveTo(x, a.top); g.lineTo(x, a.top + a.height); g.stroke();
      const text = spec.x ? (spec.logX ? `1e${Math.round(Math.log10(v))}` : formatNumber(v)) : formatClock(v);
      g.fillText(text, x, a.top + a.height + 4);
    }
    if (spec.x && spec.xLabel) {
      g.textAlign = 'right';
      g.fillText(`${spec.xLabel}${spec.xUnit ? ` [${spec.xUnit}]` : ''}`, a.left + a.width, a.top + a.height - 12);
    }

    // a rectangle of limits, such as the acceptance box at contact
    if (spec.box) {
      const b = spec.box;
      const x0 = this.sx(Math.max(b.x0, spec.logX ? r.x0 : -Infinity)), x1 = this.sx(b.x1);
      const y0 = this.sy(b.y0), y1 = this.sy(b.y1);
      g.fillStyle = 'rgba(10,172,35,0.10)';
      g.fillRect(Math.min(x0, x1), Math.min(y0, y1), Math.abs(x1 - x0), Math.abs(y1 - y0));
      g.strokeStyle = 'rgba(10,172,35,0.6)';
      g.setLineDash([3, 3]);
      g.strokeRect(Math.min(x0, x1), Math.min(y0, y1), Math.abs(x1 - x0), Math.abs(y1 - y0));
      g.setLineDash([]);
    }

    // series
    g.save();
    g.beginPath(); g.rect(a.left, a.top - 1, a.width, a.height + 2); g.clip();
    const xs = this.xs();
    for (const series of spec.series) {
      if (series.markerOnly) continue;
      if (series.points) {
        g.fillStyle = series.color;
        g.strokeStyle = '#0c1322';
        g.lineWidth = 1.5;
        for (let i = 0; i < series.y.length; i++) {
          const xv = xs[i], yv = series.y[i];
          if (!Number.isFinite(yv) || !Number.isFinite(xv) || (spec.logY && yv <= 0) || (spec.logX && xv <= 0)) continue;
          g.beginPath(); g.arc(this.sx(xv), this.sy(yv), 4, 0, Math.PI * 2); g.fill(); g.stroke();
        }
        continue;
      }
      g.strokeStyle = series.color;
      g.lineWidth = series.dashed ? 1.5 : 2;
      g.lineJoin = 'round';
      g.setLineDash(series.dashed ? [5, 4] : []);
      g.beginPath();
      let drawing = false, lastX = -Infinity, minY = 0, maxY = 0;
      for (let i = 0; i < series.y.length; i++) {
        const xv = xs[i], yv = series.y[i];
        if (!Number.isFinite(yv) || !Number.isFinite(xv) || (spec.logY && yv <= 0) || (spec.logX && xv <= 0)) {
          drawing = false;
          continue;
        }
        const px = this.sx(xv), py = this.sy(yv);
        if (drawing && Math.abs(px - lastX) < 0.5) {
          // same pixel column: keep the extremes, draw them as a vertical stroke
          if (py < minY) { minY = py; g.lineTo(px, py); }
          if (py > maxY) { maxY = py; g.lineTo(px, py); }
          continue;
        }
        if (!drawing) { g.moveTo(px, py); drawing = true; } else g.lineTo(px, py);
        lastX = px; minY = maxY = py;
      }
      g.stroke();
    }
    g.restore();
    g.setLineDash([]);
    return canvas;
  }

  draw(time: number): void {
    this.time = time;
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    const width = this.canvas.clientWidth, height = this.canvas.clientHeight;
    if (width < 10 || height < 10) return;
    const key = `${width}x${height}x${ratio}`;
    if (key !== this.cacheKey || !this.cache) {
      this.cache = this.renderStatic(width, height, ratio);
      this.cacheKey = key;
      this.canvas.width = Math.round(width * ratio);
      this.canvas.height = Math.round(height * ratio);
    }
    const g = this.canvas.getContext('2d')!;
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.clearRect(0, 0, this.canvas.width, this.canvas.height);
    g.drawImage(this.cache, 0, 0);
    g.setTransform(ratio, 0, 0, ratio, 0, 0);

    const [k, f] = this.spec.cursorIndex ? [this.spec.cursorIndex(), 0] : this.localLocate(time);
    const index = this.hoverIndex ?? k;
    const a = this.area;
    const xs = this.xs();
    const n = this.spec.t.length;
    const lerp = (values: ArrayLike<number>) => {
      const next = Math.min(k + 1, n - 1);
      return values[k] + f * (values[next] - values[k]);
    };
    if (!this.spec.x) {
      const x = this.sx(time);
      if (x >= a.left && x <= a.left + a.width) {
        g.strokeStyle = 'rgba(255,255,255,0.75)';
        g.lineWidth = 1;
        g.beginPath(); g.moveTo(x, a.top); g.lineTo(x, a.top + a.height); g.stroke();
      }
    }
    for (const series of this.spec.series) {
      const yv = this.hoverIndex !== null ? series.y[index] : lerp(series.y);
      const xv = this.spec.x ? (this.hoverIndex !== null ? xs[index] : lerp(xs)) : (this.hoverIndex !== null ? this.spec.t[index] : time);
      if (!Number.isFinite(yv) || (this.spec.logY && yv <= 0) || (this.spec.logX && xv <= 0)) continue;
      const px = this.sx(xv), py = this.sy(yv);
      if (px < a.left - 1 || px > a.left + a.width + 1 || py < a.top - 1 || py > a.top + a.height + 1) continue;
      g.fillStyle = series.color;
      g.strokeStyle = '#0c1322';
      g.lineWidth = 2;
      g.beginPath(); g.arc(px, py, series.markerOnly ? 4.5 : 3.5, 0, Math.PI * 2); g.fill(); g.stroke();
    }
  }

  /** Sample and fraction of a time in the times of this plot, which may be a part of the run. */
  private localLocate(time: number): [number, number] {
    const t = this.spec.t;
    const n = t.length;
    if (n === 0 || time <= t[0]) return [0, 0];
    if (time >= t[n - 1]) return [n - 1, 0];
    let low = 0, high = n - 1;
    while (high - low > 1) {
      const middle = (low + high) >> 1;
      if (t[middle] <= time) low = middle; else high = middle;
    }
    const span = t[high] - t[low];
    return [low, span > 0 ? (time - t[low]) / span : 0];
  }

  private nearestIndex(event: PointerEvent | MouseEvent): number | null {
    const box = this.canvas.getBoundingClientRect();
    const px = event.clientX - box.left, py = event.clientY - box.top;
    const a = this.area;
    if (px < a.left - 4 || px > a.left + a.width + 4) return null;
    const xs = this.xs();
    const n = this.spec.t.length;
    if (!this.spec.x) {
      // the crosshair snaps to the nearest time
      let low = 0, high = n - 1;
      const target = this.ranges.x0 + ((px - a.left) / a.width) * (this.ranges.x1 - this.ranges.x0);
      while (high - low > 1) {
        const middle = (low + high) >> 1;
        if (xs[middle] <= target) low = middle; else high = middle;
      }
      return Math.abs(xs[low] - target) <= Math.abs(xs[high] - target) ? low : high;
    }
    // on an xy plot, the nearest sample of any series on screen
    let best = Infinity, index: number | null = null;
    for (const series of this.spec.series.filter((s) => !s.markerOnly)) {
      for (let i = 0; i < n; i++) {
        const xv = xs[i], yv = series.y[i];
        if (!Number.isFinite(xv) || !Number.isFinite(yv) || (this.spec.logX && xv <= 0) || (this.spec.logY && yv <= 0)) continue;
        const d = Math.hypot(this.sx(xv) - px, this.sy(yv) - py);
        if (d < best) { best = d; index = i; }
      }
    }
    return best < 24 ? index : null;
  }

  private hover(event: PointerEvent): void {
    const index = this.nearestIndex(event);
    this.hoverIndex = index;
    if (index === null) { hideTooltip(); return; }
    const format = this.spec.format ?? ((v: number) => formatNumber(v));
    const unit = this.spec.unit ? ` ${this.spec.unit}` : '';
    const head = this.spec.pointLabel ? this.spec.pointLabel(index) : `t = ${formatClock(this.spec.t[index])}`;
    const rows: Node[] = [el('div', { class: 'head', text: head +
      (this.spec.x ? ` · ${this.spec.xLabel ?? 'x'} ${formatNumber(this.xs()[index])}${this.spec.xUnit ? ' ' + this.spec.xUnit : ''}` : '') })];
    for (const series of this.spec.series) {
      const value = series.y[index];
      if (series.points && !Number.isFinite(value)) continue;
      rows.push(tooltipRow(Number.isFinite(value) ? `${format(value)}${unit}` : '-', series.label, series.color, series.dashed));
    }
    showTooltip(event.clientX, event.clientY, rows);
    this.draw(this.time);
  }

  invalidate(): void {
    this.cacheKey = '';
  }
}

/** The panel of plots, with chips to choose which are shown. */
export class PlotPanel {
  readonly element: HTMLDivElement;
  private readonly row: HTMLDivElement;
  private readonly chips: HTMLDivElement;
  private plots: Plot[] = [];
  private shown = new Set<string>();

  constructor(private readonly onSeek: (time: number) => void) {
    this.chips = el('div', { class: 'plot-chips' });
    this.row = el('div', { class: 'plot-row' });
    this.element = el('div', { class: 'panel plots' }, this.chips, this.row);
  }

  setPlots(specs: PlotSpec[], initiallyShown: string[]): void {
    this.plots = specs.map((spec) => new Plot(spec, this.onSeek));
    this.shown = new Set(initiallyShown.filter((id) => specs.some((s) => s.id === id)));
    this.chips.replaceChildren(el('span', { class: 'muted small', text: 'Plots' }));
    for (const plot of this.plots) {
      const chip = el('button', { class: `btn${this.shown.has(plot.spec.id) ? ' active' : ''}`, text: plot.spec.title, type: 'button' });
      chip.addEventListener('click', () => {
        if (this.shown.has(plot.spec.id)) this.shown.delete(plot.spec.id);
        else {
          this.shown.add(plot.spec.id);
          // at most three side by side: the oldest gives way
          if (this.shown.size > 3) this.shown.delete([...this.shown][0]);
        }
        this.layout();
      });
      plot.element.dataset.chip = plot.spec.id;
      (chip as HTMLElement).dataset.id = plot.spec.id;
      this.chips.append(chip);
    }
    this.layout();
  }

  private layout(): void {
    this.row.replaceChildren(...this.plots.filter((p) => this.shown.has(p.spec.id)).map((p) => p.element));
    for (const chip of this.chips.querySelectorAll<HTMLButtonElement>('button')) {
      chip.classList.toggle('active', this.shown.has(chip.dataset.id ?? ''));
    }
    for (const plot of this.plots) plot.invalidate();
  }

  draw(time: number): void {
    for (const plot of this.plots) if (this.shown.has(plot.spec.id)) plot.draw(time);
  }

  resize(): void {
    for (const plot of this.plots) plot.invalidate();
  }
}
