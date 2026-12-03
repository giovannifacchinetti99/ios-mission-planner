// Reader of the replay files written by ios_mission_planner.replay.container.
//
// Layout (little-endian, gzip-compressed as a whole):
//   0   magic "IOSRPLY1"
//   8   uint32 format version
//   12  uint32 header length H
//   16  header, UTF-8 JSON padded to a multiple of 8
//   16+H  channel data, each channel aligned to 8 bytes

export const FORMAT_VERSION = 1;
const MAGIC = 'IOSRPLY1';

export type TypedArray =
  | Float32Array | Float64Array | Uint8Array | Int16Array | Uint16Array | Int32Array | Uint32Array;

export interface ChannelEntry {
  name: string;
  dtype: 'f4' | 'f8' | 'u1' | 'i2' | 'u2' | 'i4' | 'u4';
  shape: number[];
  offset: number;
  nbytes: number;
  unit?: string;
  description?: string;
}

export interface Channel {
  data: TypedArray;
  shape: number[];
  /** Number of values per sample: the product of the trailing dimensions. */
  width: number;
  unit: string;
  description: string;
}

export interface PhaseInfo { id: number; label: string; color: string; start?: number; end?: number }
export interface EventInfo { t: number; phase?: string; label: string; kind: string }
export interface ContactRow { name: string; value: number; limit: number | [number, number]; ok: boolean }

export interface SpacecraftGeometry {
  body_size: number[];
  wing_axis: number[];
  wing_normal: number[];
  wing_length: number;
  wing_width: number;
  wing_gap: number;
  port_position: number[];
  port_axis: number[];
  mass?: number;
  [key: string]: unknown;
}

export interface ReplayHeader {
  format: string;
  version: number;
  kind: 'run' | 'campaign' | string;
  title: string;
  description?: string;
  created?: string;
  provenance?: Record<string, string | boolean | null>;
  scenario?: Record<string, unknown>;
  scenario_hash?: string;
  reproduce?: Record<string, string>;
  summary?: Record<string, any>;
  frame?: {
    epoch: string; jd0: number; gmst0: number; earth_rate: number; mu: number;
    earth_radius_km: number; altitude_km: number; inclination_deg: number; raan_deg: number; mean_motion: number;
  };
  geometry?: {
    chief: SpacecraftGeometry;
    deputy: SpacecraftGeometry & Record<string, any>;
    tumbling?: boolean;
    pose_camera?: { focal: number; width: number; height: number; position_body: number[]; body_to_camera: number[][] };
    keypoints?: number[][];
  };
  phases?: PhaseInfo[];
  events?: EventInfo[];
  hold_points?: number[][];
  contact_position?: number[] | null;
  corridor?: { half_angle_deg: number; radius: number; abort_half_angle_deg?: number; abort_radius?: number };
  closing_speed_limit?: { floor: number; slope: number };
  docking_limits?: Record<string, number>;
  series?: { channel: string; label: string; unit?: string; group?: string; column?: number }[];
  runs?: { seed: number; outcome: string; abort_reason: string | null; violations: string[]; delta_v: number; duration: number }[];
  dispersions?: Record<string, number>;
  contact_quantities?: string[];
  limits?: Record<string, number | [number, number]>;
  channels: ChannelEntry[];
  [key: string]: unknown;
}

export interface Replay {
  header: ReplayHeader;
  channels: Map<string, Channel>;
}

const CONSTRUCTORS = {
  f4: Float32Array, f8: Float64Array, u1: Uint8Array, i2: Int16Array, u2: Uint16Array, i4: Int32Array, u4: Uint32Array,
} as const;

async function gunzip(bytes: Uint8Array): Promise<Uint8Array> {
  const stream = new Blob([bytes as BlobPart]).stream().pipeThrough(new DecompressionStream('gzip'));
  return new Uint8Array(await new Response(stream).arrayBuffer());
}

/** Decode a replay file, compressed or not. */
export async function decodeReplay(input: ArrayBuffer | Uint8Array): Promise<Replay> {
  let bytes = input instanceof Uint8Array ? input : new Uint8Array(input);
  if (bytes[0] === 0x1f && bytes[1] === 0x8b) bytes = await gunzip(bytes);

  const magic = new TextDecoder('ascii').decode(bytes.subarray(0, 8));
  if (magic !== MAGIC) throw new Error('This file is not a replay of ios-mission-planner.');
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const version = view.getUint32(8, true);
  if (version > FORMAT_VERSION) {
    throw new Error(`This replay uses format version ${version}; this viewer reads up to ${FORMAT_VERSION}.`);
  }
  const length = view.getUint32(12, true);
  const header = JSON.parse(new TextDecoder('utf-8').decode(bytes.subarray(16, 16 + length))) as ReplayHeader;
  const start = 16 + length;

  const channels = new Map<string, Channel>();
  for (const entry of header.channels ?? []) {
    const Constructor = CONSTRUCTORS[entry.dtype];
    if (!Constructor) continue; // a newer data type: ignore the channel
    const count = entry.shape.reduce((a, b) => a * b, 1);
    // copy into an aligned buffer: the offset of a channel in the file is a
    // multiple of 8, but the decompressed array may start anywhere
    const raw = bytes.slice(start + entry.offset, start + entry.offset + count * Constructor.BYTES_PER_ELEMENT);
    const data = new Constructor(raw.buffer, raw.byteOffset, count);
    channels.set(entry.name, {
      data,
      shape: entry.shape,
      width: entry.shape.slice(1).reduce((a, b) => a * b, 1),
      unit: entry.unit ?? '',
      description: entry.description ?? '',
    });
  }
  return { header, channels };
}

/** Decode the base64 text that export_viewer embeds in the page. */
export function base64ToBytes(text: string): Uint8Array {
  const clean = text.replace(/\s+/g, '');
  const binary = atob(clean);
  const bytes = new Uint8Array(binary.length);
  for (let i = 0; i < binary.length; i++) bytes[i] = binary.charCodeAt(i);
  return bytes;
}

export function channel(replay: Replay, name: string): Channel | undefined {
  return replay.channels.get(name);
}

export function requireChannel(replay: Replay, name: string): Channel {
  const found = replay.channels.get(name);
  if (!found) throw new Error(`The replay has no channel "${name}".`);
  return found;
}
