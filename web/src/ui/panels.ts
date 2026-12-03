// The pages over the scene: the gallery of missions, the description of
// the current run with what it takes to reproduce it, and the scenario
// editor that runs new missions on a server.

import type { ReplayHeader } from '../replay/format';
import { clear, copyText, download, el, formatClock } from './dom';
import { defaults, follow, health, serverUrl, setServerUrl, submit } from './server';
import { difference, toYaml } from './yaml';

export interface GalleryEntry {
  id: string;
  title: string;
  description: string;
  kind: string;
  tags?: string[];
  file: string;
  scenario?: string;
  bytes?: number;
  summary?: Record<string, any>;
}

export class Modal {
  readonly element: HTMLDivElement;
  readonly sheet: HTMLDivElement;

  constructor() {
    this.sheet = el('div', { class: 'sheet', role: 'dialog', 'aria-modal': 'true' });
    this.element = el('div', { class: 'modal' }, this.sheet);
    this.element.addEventListener('click', (event) => { if (event.target === this.element) this.close(); });
    window.addEventListener('keydown', (event) => { if (event.key === 'Escape') this.close(); });
  }

  open(...children: Node[]): void {
    clear(this.sheet);
    const close = el('button', { class: 'btn close', type: 'button', text: 'Close' });
    close.addEventListener('click', () => this.close());
    this.sheet.append(close, ...children);
    this.element.classList.add('open');
  }

  close(): void {
    this.element.classList.remove('open');
  }

  get isOpen(): boolean {
    return this.element.classList.contains('open');
  }
}

function outcomeStatus(outcome: string): string {
  if (outcome === 'docked') return 'good';
  if (outcome === 'aborted') return 'warning';
  if (outcome === 'contact out of limits') return 'serious';
  return 'critical';
}

export function statusBadge(outcome: string): HTMLElement {
  return el('span', { class: `status ${outcomeStatus(outcome)}`, text: outcome });
}

function summaryLine(entry: GalleryEntry): Node {
  const s = entry.summary ?? {};
  if (entry.kind === 'campaign') {
    const [lo, hi] = s.success_interval_95 ?? [0, 1];
    return el('span', {}, `${s.runs ?? '?'} runs, success ${(100 * (s.success_rate ?? 0)).toFixed(0)}% `,
      el('span', { class: 'muted', text: `(95% ${(100 * lo).toFixed(0)}-${(100 * hi).toFixed(0)}%)` }));
  }
  return el('span', {}, statusBadge(String(s.outcome ?? '?')),
    el('span', { class: 'muted', text: `  ${formatClock(Number(s.duration ?? 0))} · Δv ${Number(s.total_delta_v ?? 0).toFixed(2)} m/s` }));
}

export function galleryPage(entries: GalleryEntry[] | null, error: string | null, onOpen: (entry: GalleryEntry) => void,
  onFile: (file: File) => void, onEditor: () => void): Node[] {
  const nodes: Node[] = [
    el('h1', { text: 'Mission replay' }),
    el('p', { text: 'Closed-loop simulations of an in-orbit servicing mission, from the approach to docking, played back in '
      + '3D: the real Earth below at the epoch of the run, the Sun where it was, the spacecraft turning and firing as the '
      + 'guidance, navigation and control decided. Every entry is reproducible: it carries its scenario, its seed and the '
      + 'version of the code that computed it.' }),
  ];
  if (error) nodes.push(el('p', { class: 'small', text: error }));
  if (entries) {
    const cards = el('div', { class: 'cards' });
    for (const entry of entries) {
      const card = el('button', { class: 'card', type: 'button' },
        el('div', { class: 'meta' }, el('span', { class: 'badge', text: entry.kind === 'campaign' ? 'Monte Carlo' : 'run' }),
          el('span', { text: entry.bytes ? `${(entry.bytes / 1024).toFixed(0)} kB` : '' })),
        el('h3', { text: entry.title }),
        el('div', { class: 'desc', text: entry.description }),
        el('div', { class: 'small' }, summaryLine(entry)));
      card.addEventListener('click', () => onOpen(entry));
      cards.append(card);
    }
    nodes.push(cards);
  }
  const input = el('input', { type: 'file', accept: '.iosr,application/octet-stream', style: 'display:none' });
  input.addEventListener('change', () => { if (input.files?.[0]) onFile(input.files[0]); });
  const pick = el('button', { class: 'btn', type: 'button', text: 'Open a replay file' });
  pick.addEventListener('click', () => input.click());
  const editor = el('button', { class: 'btn primary', type: 'button', text: 'Design a new mission' });
  editor.addEventListener('click', onEditor);
  const zone = el('div', { class: 'dropzone' }, 'Drop a replay file (.iosr) here, or ', pick, ' ', input, ' ', editor);
  zone.addEventListener('dragover', (event) => { event.preventDefault(); zone.classList.add('over'); });
  zone.addEventListener('dragleave', () => zone.classList.remove('over'));
  zone.addEventListener('drop', (event) => {
    event.preventDefault();
    zone.classList.remove('over');
    const file = event.dataTransfer?.files?.[0];
    if (file) onFile(file);
  });
  nodes.push(zone);
  return nodes;
}

function commandBlock(command: string): HTMLElement {
  const pre = el('pre', { class: 'code', text: command });
  const copy = el('button', { class: 'btn', type: 'button', text: 'Copy' });
  copy.addEventListener('click', async () => {
    copy.textContent = (await copyText(command)) ? 'Copied' : 'Select and copy';
    setTimeout(() => { copy.textContent = 'Copy'; }, 1500);
  });
  return el('div', {}, pre, copy);
}

export function scenarioDocument(header: ReplayHeader, reference?: Record<string, unknown>): Record<string, unknown> {
  const config = reference ? (difference(header.scenario, reference) ?? {}) : header.scenario;
  const document: Record<string, unknown> = {
    title: header.title, description: header.description ?? '', kind: header.kind, config,
  };
  if (header.kind === 'campaign' && header.runs) {
    document.campaign = {
      n_runs: header.runs.length, first_seed: Math.min(...header.runs.map((r) => r.seed)), dispersions: header.dispersions ?? {},
    };
  }
  return document;
}

export function infoPage(header: ReplayHeader, fileName: string, bytes: Uint8Array | null, reference?: Record<string, unknown>): Node[] {
  const provenance = header.provenance ?? {};
  const kv = el('div', { class: 'kv' });
  const add = (key: string, value: unknown) => kv.append(el('div', { text: key }), el('div', { text: String(value ?? '-') }));
  add('Kind', header.kind === 'campaign' ? 'Monte Carlo campaign' : 'single run');
  add('Computed by', `${provenance.package ?? 'ios-mission-planner'} ${provenance.version ?? ''}`);
  add('Commit', `${provenance.git_commit ?? 'unknown'}${provenance.git_dirty ? ' (with uncommitted changes)' : ''}`);
  add('Libraries', `Python ${provenance.python ?? '?'}, NumPy ${provenance.numpy ?? '?'}, SciPy ${provenance.scipy ?? '?'}, `
    + `heyoka.py ${provenance.heyoka ?? '?'}, OSQP ${provenance.osqp ?? '?'}`);
  add('Platform', provenance.platform);
  add('Created', header.created);
  add('Scenario hash', header.scenario_hash);
  add('Epoch', header.frame?.epoch);
  add('Seed', (header.scenario as any)?.seed);

  const commands = header.reproduce ?? {};
  const name = fileName || 'run.iosr';
  const nodes: Node[] = [
    el('h1', { text: header.title }),
    el('p', { text: header.description || 'A closed-loop simulation of ios-mission-planner.' }),
    kv,
    el('h2', { text: 'Reproduce it' }),
    el('p', { text: 'The file carries the full scenario and its seed. With the package installed (see the README), this '
      + 'command runs the scenario again and compares the outcome, the velocity change and the conditions at contact '
      + 'with the ones recorded here:' }),
    commandBlock((commands.reproduce ?? 'python -m ios_mission_planner.replay reproduce <file>').replace('<this file>', name)),
    el('p', { text: 'To change something, extract the scenario, edit it, and run it:' }),
    commandBlock(`${(commands.scenario ?? '').replace('<this file>', name)}\n${commands.run ?? ''}`),
  ];
  const actions = el('div', { class: 'row-actions' });
  if (bytes) {
    const save = el('button', { class: 'btn', type: 'button', text: 'Download the replay' });
    save.addEventListener('click', () => download(name, bytes as BlobPart));
    actions.append(save);
  }
  const yaml = el('button', { class: 'btn', type: 'button', text: 'Download the scenario (YAML)' });
  yaml.addEventListener('click', () => download(name.replace(/\.iosr$/, '') + '.yaml',
    toYaml(scenarioDocument(header, reference)), 'text/yaml'));
  actions.append(yaml);
  nodes.push(actions);
  return nodes;
}

interface Field {
  path: string;
  label: string;
  type: 'number' | 'int' | 'bool' | 'vector' | 'list' | 'text' | 'select';
  options?: [string, string][];
  scale?: number;
  unit?: string;
}

const FIELDS: [string, Field[]][] = [
  ['Mission', [
    { path: 'seed', label: 'Random seed', type: 'int' },
    { path: 'epoch', label: 'Epoch (UTC)', type: 'text' },
    { path: 'max_duration', label: 'Maximum duration [s]', type: 'number' },
    { path: 'chief.altitude_km', label: 'Altitude of the target [km]', type: 'number' },
    { path: 'chief.inclination_deg', label: 'Inclination [deg]', type: 'number' },
    { path: 'chief.raan_deg', label: 'Right ascension of the node [deg]', type: 'number' },
    { path: 'chief.argument_of_latitude_deg', label: 'Argument of latitude [deg]', type: 'number' },
    { path: 'initial.start_hold', label: 'Start at', type: 'select', options: [['0', 'S1 (far hold)'], ['1', 'S2'], ['2', 'S3 (near hold)']] },
    { path: 'far_range.enabled', label: 'Start from the parking orbit', type: 'bool' },
  ]],
  ['Servicer', [
    { path: 'deputy.mass', label: 'Mass [kg]', type: 'number' },
    { path: 'deputy.thrusters.max_force', label: 'Thrust per axis [N]', type: 'number' },
    { path: 'deputy.thrusters.isp', label: 'Specific impulse [s]', type: 'number' },
    { path: 'deputy.thrusters.min_impulse_bit', label: 'Minimum impulse bit [N s]', type: 'number' },
    { path: 'deputy.thrusters.layout', label: 'Thruster layout', type: 'select', options: [['ideal', 'ideal, along the axes'], ['pairs', 'twelve thrusters in pairs']] },
    { path: 'deputy.wheels.max_momentum', label: 'Wheel capacity [N m s]', type: 'number' },
  ]],
  ['Target', [
    { path: 'chief.angular_velocity', label: 'Tumble rate (body) [deg/s]', type: 'vector', scale: 180 / Math.PI },
    { path: 'chief.mass', label: 'Mass [kg]', type: 'number' },
    { path: 'chief.attitude_error', label: 'Attitude error [deg]', type: 'vector', scale: 180 / Math.PI },
  ]],
  ['Navigation sensors', [
    { path: 'deputy.sensors.relative_range_noise_fraction', label: 'Range noise (fraction)', type: 'number' },
    { path: 'deputy.sensors.relative_angle_noise_std', label: 'Angle noise [mrad]', type: 'number', scale: 1000 },
    { path: 'deputy.sensors.relative_fov_half_angle_deg', label: 'Field of view, half angle [deg]', type: 'number' },
    { path: 'deputy.sensors.relative_max_range', label: 'Maximum range [m]', type: 'number' },
    { path: 'deputy.sensors.star_tracker_noise_std', label: 'Star tracker noise [mrad]', type: 'number', scale: 1000 },
  ]],
  ['Guidance', [
    { path: 'guidance.hold_distances', label: 'Hold points S1, S2, S3 [m]', type: 'list' },
    { path: 'guidance.docking_speed', label: 'Docking speed [m/s]', type: 'number' },
    { path: 'guidance.approach_v_max', label: 'Approach speed, max [m/s]', type: 'number' },
    { path: 'guidance.corridor_half_angle_deg', label: 'Corridor half angle [deg]', type: 'number' },
    { path: 'guidance.lighting_gate', label: 'Wait for good lighting', type: 'bool' },
    { path: 'guidance.abort_enabled', label: 'Collision avoidance enabled', type: 'bool' },
  ]],
  ['Fidelity', [
    { path: 'environment.solar_radiation_pressure', label: 'Solar radiation pressure', type: 'bool' },
    { path: 'environment.third_body', label: 'Sun and Moon gravity', type: 'bool' },
    { path: 'deputy.thrusters.plume_impingement', label: 'Plume impingement on the target', type: 'bool' },
    { path: 'capture.enabled', label: 'Simulate capture after contact', type: 'bool' },
  ]],
  ['Failures', [
    { path: 'failures.sensor_outage_start', label: 'Sensor outage from [s]', type: 'number' },
    { path: 'failures.sensor_outage_duration', label: 'Sensor outage for [s]', type: 'number' },
    { path: 'failures.stuck_thruster_start', label: 'Thruster stuck from [s]', type: 'number' },
    { path: 'failures.stuck_thruster_duration', label: 'Thruster stuck for [s]', type: 'number' },
    { path: 'failures.stuck_thruster_force', label: 'Stuck force, body [N]', type: 'vector' },
    { path: 'failures.navigation_velocity_bias_start', label: 'Velocity bias from [s]', type: 'number' },
    { path: 'failures.navigation_velocity_bias_duration', label: 'Velocity bias for [s]', type: 'number' },
    { path: 'failures.navigation_velocity_bias', label: 'Velocity bias, LVLH [m/s]', type: 'vector' },
  ]],
];

function getPath(object: any, path: string): unknown {
  return path.split('.').reduce((o, k) => (o === undefined || o === null ? undefined : o[k]), object);
}

function setPath(object: any, path: string, value: unknown): void {
  const keys = path.split('.');
  let o = object;
  for (const k of keys.slice(0, -1)) o = o[k] ??= {};
  o[keys[keys.length - 1]] = value;
}

/** The scenario editor: a form over the parameters most often changed, and the YAML of the document. */
export function editorPage(base: Record<string, unknown>, reference: Record<string, unknown>,
  onReplay: (url: string, title: string) => void): Node[] {
  const config = JSON.parse(JSON.stringify(base));
  const form = el('div', { class: 'form' });
  const yaml = el('textarea', { class: 'yaml', spellcheck: 'false' });
  const title = el('input', { value: 'My mission', style: 'width: 100%' });
  const kind = el('select', {}, el('option', { value: 'run', text: 'single run' }), el('option', { value: 'campaign', text: 'Monte Carlo campaign' }));
  const runs = el('input', { type: 'number', value: '50', min: '1', max: '500', style: 'width: 90px' });

  const document = (): Record<string, unknown> => {
    const doc: Record<string, unknown> = { title: title.value, kind: kind.value, config: difference(config, reference) ?? {} };
    if (kind.value === 'campaign') doc.campaign = { n_runs: Number(runs.value), first_seed: 1 };
    return doc;
  };
  const refresh = () => { yaml.value = toYaml(document()); };

  for (const [group, fields] of FIELDS) {
    const available = fields.filter((field) => getPath(reference, field.path) !== undefined);
    if (!available.length) continue;
    const box = el('div', { class: 'fieldset' }, el('h3', { text: group }));
    for (const field of available) {
      const current = getPath(config, field.path);
      const scale = field.scale ?? 1;
      let input: HTMLInputElement | HTMLSelectElement;
      if (field.type === 'bool') {
        input = el('input', { type: 'checkbox' });
        (input as HTMLInputElement).checked = Boolean(current);
      } else if (field.type === 'select') {
        input = el('select', {}, ...(field.options ?? []).map(([value, label]) => el('option', { value, text: label })));
        input.value = String(current);
      } else {
        input = el('input', { type: 'text' });
        if (field.type === 'vector' || field.type === 'list') {
          input.value = ((current as number[]) ?? []).map((v) => Number((v * scale).toPrecision(6))).join(', ');
        } else if (current === null || current === undefined) {
          input.value = '';
          input.placeholder = 'off';
        } else {
          input.value = typeof current === 'number' ? String(Number((current * scale).toPrecision(8))) : String(current);
        }
      }
      input.addEventListener('change', () => {
        let value: unknown;
        if (field.type === 'bool') value = (input as HTMLInputElement).checked;
        else if (field.type === 'select') value = /^\d+$/.test(input.value) ? Number(input.value) : input.value;
        else if (field.type === 'vector' || field.type === 'list') {
          value = input.value.split(/[,\s]+/).filter(Boolean).map((v) => Number(v) / scale);
        } else if (field.type === 'text') value = input.value;
        else value = input.value.trim() === '' ? null : Number(input.value) / scale;
        setPath(config, field.path, value);
        refresh();
      });
      box.append(el('label', { class: 'field' }, el('span', { text: field.label }), input));
    }
    form.append(box);
  }
  title.addEventListener('input', refresh);
  kind.addEventListener('change', refresh);
  runs.addEventListener('change', refresh);
  refresh();

  const status = el('span', { class: 'muted small' });
  const serverInput = el('input', { type: 'text', placeholder: 'https://your-server (optional)', value: serverUrl() ?? '', style: 'width: 280px' });
  const run = el('button', { class: 'btn primary', type: 'button', text: 'Run on the server' });
  const save = el('button', { class: 'btn', type: 'button', text: 'Download the scenario' });
  save.addEventListener('click', () => download('scenario.yaml', yaml.value, 'text/yaml'));
  run.addEventListener('click', async () => {
    const base = serverInput.value.trim().replace(/\/$/, '');
    if (!base) {
      status.textContent = 'No server: download the scenario and run it with the command below.';
      return;
    }
    setServerUrl(base);
    run.setAttribute('disabled', '');
    try {
      status.textContent = 'Connecting...';
      await health(base);
      const started = await submit(base, document());
      const url = await follow(base, started.id, (s) => {
        status.textContent = s.status === 'running'
          ? `Running: ${Math.round(100 * (s.progress ?? 0))}% ${s.message ?? ''}` : `${s.status} ${s.message ?? ''}`;
      });
      status.textContent = 'Done.';
      onReplay(url, title.value);
    } catch (error) {
      status.textContent = `The server answered: ${(error as Error).message}`;
    } finally {
      run.removeAttribute('disabled');
    }
  });

  return [
    el('h1', { text: 'Design a mission' }),
    el('p', { text: 'Start from the scenario shown and change what you want. The document below records only the changes '
      + 'from the reference mission; run it on a simulation server, or download it and run it on your machine.' }),
    el('div', { class: 'row-actions' }, el('span', { text: 'Title' }), title, el('span', { text: 'Kind' }), kind,
      el('span', { text: 'Runs' }), runs),
    el('h2', { text: 'Parameters' }),
    form,
    el('h2', { text: 'Scenario document' }),
    yaml,
    el('div', { class: 'row-actions' }, save, el('span', { class: 'muted', text: 'Server' }), serverInput, run, status),
    el('p', { text: 'On your machine, with the package installed:' }),
    commandBlock('python -m ios_mission_planner.replay run scenario.yaml -o run.iosr --html run.html'),
  ];
}

/** Defaults of the scenario: from the server if one is set, else from the website, else none. */
export async function loadReference(): Promise<Record<string, unknown> | null> {
  const base = serverUrl();
  if (base) {
    try {
      return (await defaults(base)).config;
    } catch { /* fall back */ }
  }
  try {
    const response = await fetch('defaults.json');
    if (response.ok) return (await response.json()).config ?? null;
  } catch { /* offline page */ }
  return null;
}
