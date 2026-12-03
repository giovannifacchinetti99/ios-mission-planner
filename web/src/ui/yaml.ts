// A small YAML writer for scenario documents: mappings, lists, numbers,
// booleans, null and strings. Lists of numbers are written inline.

function scalar(value: unknown): string {
  if (value === null || value === undefined) return 'null';
  if (typeof value === 'boolean') return value ? 'true' : 'false';
  if (typeof value === 'number') {
    if (!Number.isFinite(value)) return value > 0 ? '.inf' : value < 0 ? '-.inf' : '.nan';
    // YAML 1.1 readers (PyYAML) need a dot in the mantissa to read an exponent as a float
    const text = String(value);
    return /e/i.test(text) && !text.includes('.') ? text.replace(/e/i, '.0e') : text;
  }
  const text = String(value);
  if (text === '' || /^[\s\-?:,[\]{}#&*!|>'"%@`]|:\s|\s#|^(true|false|null|yes|no|on|off|~)$/i.test(text)
      || /^[-+]?(\d|\.\d)/.test(text) || /[\n\r]/.test(text)) {
    return JSON.stringify(text);
  }
  return text;
}

function isScalarList(value: unknown[]): boolean {
  return value.every((v) => v === null || ['number', 'boolean'].includes(typeof v));
}

function emit(value: unknown, indent: number, lines: string[], key?: string): void {
  const pad = '  '.repeat(indent);
  const prefix = key !== undefined ? `${pad}${key}:` : pad;
  if (Array.isArray(value)) {
    if (value.length === 0) { lines.push(`${prefix} []`); return; }
    if (isScalarList(value) || value.every((v) => Array.isArray(v) && isScalarList(v as unknown[]))) {
      const inline = (v: unknown): string => Array.isArray(v) ? `[${v.map(inline).join(', ')}]` : scalar(v);
      lines.push(`${prefix} ${inline(value)}`);
      return;
    }
    lines.push(key !== undefined ? prefix : '');
    for (const item of value) {
      if (item !== null && typeof item === 'object' && !Array.isArray(item)) {
        const sub: string[] = [];
        emit(item, indent + 1, sub);
        const first = sub.findIndex((line) => line.trim() !== '');
        sub[first] = `${pad}- ${sub[first].trimStart()}`;
        lines.push(...sub.slice(first));
      } else {
        lines.push(`${pad}- ${scalar(item)}`);
      }
    }
    return;
  }
  if (value !== null && typeof value === 'object') {
    const entries = Object.entries(value as Record<string, unknown>);
    if (key !== undefined) {
      if (entries.length === 0) { lines.push(`${prefix} {}`); return; }
      lines.push(prefix);
    }
    for (const [k, v] of entries) emit(v, key !== undefined ? indent + 1 : indent, lines, k);
    return;
  }
  lines.push(`${prefix} ${scalar(value)}`);
}

export function toYaml(document: Record<string, unknown>): string {
  const lines: string[] = [];
  emit(document, 0, lines);
  return lines.filter((line) => line !== '').join('\n') + '\n';
}

/** Differences of a scenario from a reference one, as a nested object: what a scenario document needs. */
export function difference(value: unknown, reference: unknown): unknown {
  if (value !== null && typeof value === 'object' && !Array.isArray(value)
      && reference !== null && typeof reference === 'object' && !Array.isArray(reference)) {
    const out: Record<string, unknown> = {};
    for (const [k, v] of Object.entries(value as Record<string, unknown>)) {
      const d = difference(v, (reference as Record<string, unknown>)[k]);
      if (d !== undefined) out[k] = d;
    }
    return Object.keys(out).length ? out : undefined;
  }
  return JSON.stringify(value) === JSON.stringify(reference) ? undefined : value;
}
