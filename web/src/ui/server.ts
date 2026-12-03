// Client of the simulation server (ios_mission_planner.server): submit a
// scenario document, follow the run, fetch its replay.

export interface RunStatus {
  id: string;
  status: 'queued' | 'running' | 'done' | 'failed';
  progress?: number;
  message?: string;
  title?: string;
  error?: string;
  replay?: string;
}

const STORAGE_KEY = 'ios-replay-server';
let detected: string | null = null;

/**
 * Look for a server at the address of the page itself, as when the viewer
 * is served by the Docker image of the server.
 */
export async function detectServer(): Promise<string | null> {
  if (location.protocol === 'file:') return null;
  const base = new URL('.', location.href).href.replace(/\/$/, '');
  try {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), 1500);
    const response = await fetch(`${base}/api/health`, { signal: controller.signal });
    clearTimeout(timer);
    if (response.ok && (await response.json()).status === 'ok') detected = base;
  } catch { /* a static site */ }
  return detected;
}

export function serverUrl(): string | null {
  const fromQuery = new URLSearchParams(location.search).get('server');
  if (fromQuery) {
    localStorage.setItem(STORAGE_KEY, fromQuery);
    return fromQuery.replace(/\/$/, '');
  }
  const stored = localStorage.getItem(STORAGE_KEY);
  return stored ? stored.replace(/\/$/, '') : detected;
}

export function setServerUrl(url: string | null): void {
  if (url) localStorage.setItem(STORAGE_KEY, url.replace(/\/$/, ''));
  else localStorage.removeItem(STORAGE_KEY);
}

async function json<T>(response: Response): Promise<T> {
  if (!response.ok) {
    let detail = `${response.status} ${response.statusText}`;
    try {
      const body = await response.json();
      detail = body.detail ?? body.error ?? detail;
    } catch { /* not JSON */ }
    throw new Error(typeof detail === 'string' ? detail : JSON.stringify(detail));
  }
  return response.json() as Promise<T>;
}

export async function health(base: string): Promise<Record<string, unknown>> {
  return json(await fetch(`${base}/api/health`));
}

export async function defaults(base: string): Promise<{ config: Record<string, unknown>; dispersions: Record<string, number> }> {
  return json(await fetch(`${base}/api/defaults`));
}

export async function submit(base: string, document: Record<string, unknown>): Promise<RunStatus> {
  return json(await fetch(`${base}/api/runs`, {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ document }),
  }));
}

export async function submitCampaignRun(base: string, scenario: Record<string, unknown>,
  dispersions: Record<string, number> | undefined, seed: number, title: string): Promise<RunStatus> {
  return json(await fetch(`${base}/api/campaign-runs`, {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ scenario, dispersions, seed, title }),
  }));
}

export async function status(base: string, id: string): Promise<RunStatus> {
  return json(await fetch(`${base}/api/runs/${encodeURIComponent(id)}`));
}

/** Follow a run until it ends; returns the URL of its replay. */
export async function follow(base: string, id: string, onProgress: (s: RunStatus) => void): Promise<string> {
  for (;;) {
    const current = await status(base, id);
    onProgress(current);
    if (current.status === 'done') return `${base}/api/runs/${encodeURIComponent(id)}/replay`;
    if (current.status === 'failed') throw new Error(current.error ?? 'the run failed');
    await new Promise((resolve) => setTimeout(resolve, 1000));
  }
}
