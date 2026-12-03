// Procedural textures of the spacecraft: crinkled multi-layer insulation,
// solar cells, painted radiators and the docking target. Generated once on
// a canvas, deterministic, and small enough to keep the page light.

import * as THREE from 'three';

export function seededRandom(seed: number): () => number {
  let s = seed >>> 0;
  return () => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = s;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function canvas(width: number, height: number): [HTMLCanvasElement, CanvasRenderingContext2D] {
  const element = document.createElement('canvas');
  element.width = width;
  element.height = height;
  return [element, element.getContext('2d', { willReadFrequently: true })!];
}

/** Height field of crumpled foil: soft folds plus sharp creases. */
function foilHeight(size: number, seed: number): Float32Array {
  const random = seededRandom(seed);
  const height = new Float32Array(size * size);
  // folds: sums of oriented sinusoids with random phases
  for (let k = 0; k < 18; k++) {
    const angle = random() * Math.PI;
    const frequency = (2 + random() * 9) * (2 * Math.PI) / size;
    const amplitude = 0.6 / (1 + k * 0.25);
    const phase = random() * 6.28;
    const cx = Math.cos(angle) * frequency, cy = Math.sin(angle) * frequency;
    for (let y = 0; y < size; y++) {
      for (let x = 0; x < size; x++) height[y * size + x] += amplitude * Math.sin(x * cx + y * cy + phase);
    }
  }
  // creases: a few long ridges, sharp in one direction
  for (let k = 0; k < 40; k++) {
    const x0 = random() * size, y0 = random() * size;
    const angle = random() * Math.PI;
    const length = size * (0.1 + random() * 0.5);
    const depth = (random() - 0.5) * 1.6;
    const nx = -Math.sin(angle), ny = Math.cos(angle);
    const steps = Math.ceil(length);
    for (let s = 0; s < steps; s++) {
      const px = x0 + Math.cos(angle) * s, py = y0 + Math.sin(angle) * s;
      for (let w = -3; w <= 3; w++) {
        const x = Math.round(px + nx * w), y = Math.round(py + ny * w);
        const xi = ((x % size) + size) % size, yi = ((y % size) + size) % size;
        height[yi * size + xi] += depth * Math.exp(-Math.abs(w) * 0.9) * Math.sin((Math.PI * s) / steps);
      }
    }
  }
  return height;
}

/** Normal map of crinkled foil. */
export function foilNormalMap(size = 512, seed = 3): THREE.Texture {
  const height = foilHeight(size, seed);
  const [element, g] = canvas(size, size);
  const image = g.createImageData(size, size);
  const strength = 2.2;
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const left = height[y * size + ((x - 1 + size) % size)], right = height[y * size + ((x + 1) % size)];
      const up = height[((y - 1 + size) % size) * size + x], down = height[((y + 1) % size) * size + x];
      let nx = (left - right) * strength, ny = (up - down) * strength, nz = 1;
      const norm = Math.hypot(nx, ny, nz);
      nx /= norm; ny /= norm; nz /= norm;
      const i = (y * size + x) * 4;
      image.data[i] = (nx * 0.5 + 0.5) * 255;
      image.data[i + 1] = (ny * 0.5 + 0.5) * 255;
      image.data[i + 2] = (nz * 0.5 + 0.5) * 255;
      image.data[i + 3] = 255;
    }
  }
  g.putImageData(image, 0, 0);
  const texture = new THREE.CanvasTexture(element);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.NoColorSpace;
  texture.anisotropy = 4;
  return texture;
}

/** Roughness variation of the foil: polished patches and dull ones. */
export function foilRoughnessMap(size = 256, seed = 5): THREE.Texture {
  const height = foilHeight(size, seed);
  const [element, g] = canvas(size, size);
  const image = g.createImageData(size, size);
  for (let i = 0; i < size * size; i++) {
    const value = 120 + 70 * Math.tanh(height[i] * 0.8);
    image.data[4 * i] = image.data[4 * i + 1] = image.data[4 * i + 2] = value;
    image.data[4 * i + 3] = 255;
  }
  g.putImageData(image, 0, 0);
  const texture = new THREE.CanvasTexture(element);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.NoColorSpace;
  return texture;
}

/**
 * Solar cells: a grid of dark blue cells with silver gridlines and
 * interconnects. One texture tile covers columns x rows cells.
 */
export function solarCellTexture(columns = 8, rows = 4): THREE.Texture {
  const cell = 64;
  const [element, g] = canvas(columns * cell, rows * cell);
  const random = seededRandom(11);
  g.fillStyle = '#c9ced6';
  g.fillRect(0, 0, element.width, element.height);
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < columns; c++) {
      const x = c * cell + 2, y = r * cell + 2, w = cell - 4, h = cell - 4;
      const tone = 0.9 + random() * 0.2;
      const gradient = g.createLinearGradient(x, y, x + w, y + h);
      gradient.addColorStop(0, `rgb(${18 * tone},${30 * tone},${78 * tone})`);
      gradient.addColorStop(1, `rgb(${10 * tone},${18 * tone},${52 * tone})`);
      g.fillStyle = gradient;
      // cut corners, as on cells cut from round wafers
      g.beginPath();
      g.moveTo(x + 6, y); g.lineTo(x + w - 6, y); g.lineTo(x + w, y + 6); g.lineTo(x + w, y + h - 6);
      g.lineTo(x + w - 6, y + h); g.lineTo(x + 6, y + h); g.lineTo(x, y + h - 6); g.lineTo(x, y + 6);
      g.closePath();
      g.fill();
      // fingers and busbars
      g.strokeStyle = 'rgba(190,200,215,0.35)';
      g.lineWidth = 0.6;
      for (let f = 1; f < 12; f++) {
        g.beginPath(); g.moveTo(x + 2, y + (f * h) / 12); g.lineTo(x + w - 2, y + (f * h) / 12); g.stroke();
      }
      g.strokeStyle = 'rgba(215,222,232,0.85)';
      g.lineWidth = 1.6;
      for (const b of [0.33, 0.67]) {
        g.beginPath(); g.moveTo(x + w * b, y + 1); g.lineTo(x + w * b, y + h - 1); g.stroke();
      }
    }
  }
  const texture = new THREE.CanvasTexture(element);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  return texture;
}

/** Back of a solar panel: the face sheet of the honeycomb substrate, with its inserts. */
export function panelBackTexture(): THREE.Texture {
  const [element, g] = canvas(256, 128);
  g.fillStyle = '#7b828c';
  g.fillRect(0, 0, 256, 128);
  g.strokeStyle = 'rgba(40,46,56,0.35)';
  g.lineWidth = 1;
  for (let x = 0; x <= 256; x += 32) { g.beginPath(); g.moveTo(x, 0); g.lineTo(x, 128); g.stroke(); }
  for (let y = 0; y <= 128; y += 32) { g.beginPath(); g.moveTo(0, y); g.lineTo(256, y); g.stroke(); }
  g.fillStyle = 'rgba(205,210,218,0.7)';
  for (let x = 16; x < 256; x += 64) for (let y = 16; y < 128; y += 64) g.fillRect(x - 3, y - 3, 6, 6);
  const texture = new THREE.CanvasTexture(element);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

/** White paint of a radiator, with panel seams and fasteners. */
export function radiatorTexture(): THREE.Texture {
  const [element, g] = canvas(256, 256);
  g.fillStyle = '#e9ecef';
  g.fillRect(0, 0, 256, 256);
  g.strokeStyle = 'rgba(120,128,140,0.55)';
  g.lineWidth = 1.5;
  for (const p of [64, 128, 192]) {
    g.beginPath(); g.moveTo(p, 0); g.lineTo(p, 256); g.stroke();
  }
  g.fillStyle = 'rgba(110,118,130,0.6)';
  for (let y = 8; y < 256; y += 24) {
    for (const x of [4, 60, 68, 124, 132, 188, 196, 252]) g.fillRect(x - 1, y - 1, 2, 2);
  }
  const texture = new THREE.CanvasTexture(element);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

/** Visual docking target: a black plate with white reflectors. */
export function dockingTargetTexture(): THREE.Texture {
  const [element, g] = canvas(256, 256);
  g.fillStyle = '#0b0d10';
  g.fillRect(0, 0, 256, 256);
  g.fillStyle = '#f4f6f8';
  const dots: [number, number, number][] = [[128, 128, 22], [40, 40, 14], [216, 40, 14], [40, 216, 14], [216, 216, 14],
    [128, 30, 9], [226, 128, 9]];
  for (const [x, y, r] of dots) {
    g.beginPath(); g.arc(x, y, r, 0, Math.PI * 2); g.fill();
  }
  g.strokeStyle = '#f4f6f8';
  g.lineWidth = 3;
  g.strokeRect(6, 6, 244, 244);
  const texture = new THREE.CanvasTexture(element);
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

/** Radial glow for the Sun and for markers. */
export function glowTexture(inner = 'rgba(255,250,235,1)', outer = 'rgba(255,200,120,0)'): THREE.Texture {
  const [element, g] = canvas(256, 256);
  const gradient = g.createRadialGradient(128, 128, 0, 128, 128, 128);
  gradient.addColorStop(0, inner);
  gradient.addColorStop(0.08, inner);
  gradient.addColorStop(0.25, 'rgba(255,236,200,0.35)');
  gradient.addColorStop(1, outer);
  g.fillStyle = gradient;
  g.fillRect(0, 0, 256, 256);
  const texture = new THREE.CanvasTexture(element);
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

/** A plain Earth when the textures are not available: oceans and a hint of land. */
export function fallbackEarthTexture(): THREE.Texture {
  const [element, g] = canvas(512, 256);
  const sea = g.createLinearGradient(0, 0, 0, 256);
  sea.addColorStop(0, '#dfe8f0'); sea.addColorStop(0.08, '#0b2a52'); sea.addColorStop(0.5, '#0f3462');
  sea.addColorStop(0.92, '#0b2a52'); sea.addColorStop(1, '#e8eef4');
  g.fillStyle = sea;
  g.fillRect(0, 0, 512, 256);
  const texture = new THREE.CanvasTexture(element);
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}
