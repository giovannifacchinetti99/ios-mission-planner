// Small DOM helpers. Text that comes from a replay file is data: it goes in
// through textContent, never as markup.

export function el<K extends keyof HTMLElementTagNameMap>(
  tag: K, attributes: Record<string, string> = {}, ...children: (Node | string | null | undefined)[]
): HTMLElementTagNameMap[K] {
  const element = document.createElement(tag);
  for (const [key, value] of Object.entries(attributes)) {
    if (key === 'class') element.className = value;
    else if (key === 'text') element.textContent = value;
    else element.setAttribute(key, value);
  }
  for (const child of children) {
    if (child === null || child === undefined) continue;
    element.append(typeof child === 'string' ? document.createTextNode(child) : child);
  }
  return element;
}

export function clear(element: HTMLElement): void {
  while (element.firstChild) element.removeChild(element.firstChild);
}

/** Distance with a unit that suits its size. */
export function formatDistance(meters: number): string {
  const a = Math.abs(meters);
  if (a >= 10_000) return `${(meters / 1000).toFixed(1)} km`;
  if (a >= 1000) return `${(meters / 1000).toFixed(2)} km`;
  if (a >= 100) return `${meters.toFixed(0)} m`;
  if (a >= 1) return `${meters.toFixed(2)} m`;
  return `${(meters * 100).toFixed(1)} cm`;
}

export function formatSpeed(metersPerSecond: number): string {
  const a = Math.abs(metersPerSecond);
  if (a >= 1) return `${metersPerSecond.toFixed(2)} m/s`;
  if (a >= 0.01) return `${(metersPerSecond * 100).toFixed(1)} cm/s`;
  return `${(metersPerSecond * 1000).toFixed(1)} mm/s`;
}

/** Elapsed time as h:mm:ss or m:ss. */
export function formatClock(seconds: number): string {
  const sign = seconds < 0 ? '-' : '';
  const s = Math.floor(Math.abs(seconds));
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), r = s % 60;
  const pad = (x: number) => String(x).padStart(2, '0');
  return h > 0 ? `${sign}${h}:${pad(m)}:${pad(r)}` : `${sign}${m}:${pad(r)}`;
}

/** A number with about three significant digits. */
export function formatNumber(value: number, digits = 3): string {
  if (!Number.isFinite(value)) return '-';
  const a = Math.abs(value);
  if (a === 0) return '0';
  if (a >= 1e5 || a < 1e-3) return value.toExponential(digits - 1);
  return Number(value.toPrecision(digits)).toString();
}

export function download(name: string, data: BlobPart, type = 'application/octet-stream'): void {
  const url = URL.createObjectURL(new Blob([data], { type }));
  const link = el('a', { href: url, download: name });
  document.body.append(link);
  link.click();
  link.remove();
  setTimeout(() => URL.revokeObjectURL(url), 2000);
}

export async function copyText(text: string): Promise<boolean> {
  try {
    await navigator.clipboard.writeText(text);
    return true;
  } catch {
    return false;
  }
}

/** Shared tooltip element. */
let tooltipElement: HTMLDivElement | null = null;
export function tooltip(): HTMLDivElement {
  if (!tooltipElement) {
    tooltipElement = el('div', { class: 'tooltip', role: 'tooltip' });
    document.body.append(tooltipElement);
  }
  return tooltipElement;
}

export function showTooltip(x: number, y: number, rows: Node[]): void {
  const tip = tooltip();
  clear(tip);
  tip.append(...rows);
  tip.style.display = 'block';
  const width = tip.offsetWidth, height = tip.offsetHeight;
  const left = Math.min(x + 14, window.innerWidth - width - 8);
  const top = Math.max(8, Math.min(y - height - 10, window.innerHeight - height - 8));
  tip.style.left = `${Math.max(8, left)}px`;
  tip.style.top = `${top}px`;
}

export function hideTooltip(): void {
  if (tooltipElement) tooltipElement.style.display = 'none';
}

/** A tooltip row: value first, then the label, keyed by a short line of the series colour. */
export function tooltipRow(value: string, label: string, color?: string, dashed = false): HTMLElement {
  const row = el('div', { class: 'row' });
  if (color) {
    const key = el('i', { class: 'key' });
    key.style.background = dashed ? `repeating-linear-gradient(90deg, ${color} 0 3px, transparent 3px 5px)` : color;
    row.append(key);
  }
  row.append(el('b', { text: value }), el('span', { text: label }));
  return row;
}
