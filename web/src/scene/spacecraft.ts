// Models of the two spacecraft, built from the geometry recorded in the
// replay (the same box and wings that the simulation uses for the plumes
// and the camera), with the details that make them read as spacecraft:
// insulation, radiators, docking mechanisms, sensors, thrusters.
//
// Everything is built in body axes, in metres; the caller orients the
// group with the attitude of the spacecraft.

import * as THREE from 'three';
import type { SpacecraftGeometry } from '../replay/format';
import {
  dockingTargetTexture,
  foilNormalMap,
  foilRoughnessMap,
  panelBackTexture,
  radiatorTexture,
  solarCellTexture,
} from './textures';

export interface Materials {
  gold: THREE.MeshPhysicalMaterial;
  amber: THREE.MeshPhysicalMaterial;
  white: THREE.MeshStandardMaterial;
  aluminum: THREE.MeshStandardMaterial;
  dark: THREE.MeshStandardMaterial;
  cells: THREE.Texture;
  panelBack: THREE.MeshStandardMaterial;
  lens: THREE.MeshPhysicalMaterial;
  nozzle: THREE.MeshStandardMaterial;
  target: THREE.MeshStandardMaterial;
}

export function createMaterials(): Materials {
  const normal = foilNormalMap();
  const roughness = foilRoughnessMap();
  normal.repeat.set(1.6, 1.6);
  roughness.repeat.set(1.6, 1.6);
  return {
    gold: new THREE.MeshPhysicalMaterial({
      color: 0xd9a441, metalness: 0.4, roughness: 0.42, normalMap: normal, normalScale: new THREE.Vector2(0.32, 0.32),
      clearcoat: 0.45, clearcoatRoughness: 0.28,
      roughnessMap: roughness,
    }),
    amber: new THREE.MeshPhysicalMaterial({
      color: 0xc98a3c, metalness: 0.35, roughness: 0.45, normalMap: normal, normalScale: new THREE.Vector2(0.3, 0.3),
      clearcoat: 0.4, clearcoatRoughness: 0.3,
      roughnessMap: roughness,
    }),
    white: new THREE.MeshStandardMaterial({ color: 0xe9ecef, roughness: 0.62, metalness: 0.02, map: radiatorTexture() }),
    aluminum: new THREE.MeshStandardMaterial({ color: 0xbfc5cd, metalness: 0.92, roughness: 0.32 }),
    dark: new THREE.MeshStandardMaterial({ color: 0x24282f, metalness: 0.45, roughness: 0.6 }),
    cells: solarCellTexture(),
    panelBack: new THREE.MeshStandardMaterial({ map: panelBackTexture(), metalness: 0.3, roughness: 0.62 }),
    lens: new THREE.MeshPhysicalMaterial({ color: 0x07090d, metalness: 0, roughness: 0.04, clearcoat: 1, clearcoatRoughness: 0.03 }),
    nozzle: new THREE.MeshStandardMaterial({ color: 0x777d86, metalness: 0.95, roughness: 0.38, side: THREE.DoubleSide }),
    target: new THREE.MeshStandardMaterial({ map: dockingTargetTexture(), roughness: 0.5, metalness: 0 }),
  };
}

const v3 = (a: ArrayLike<number>) => new THREE.Vector3(a[0], a[1], a[2]);

function shadowed<T extends THREE.Object3D>(object: T): T {
  object.traverse((child) => {
    if ((child as THREE.Mesh).isMesh) {
      child.castShadow = true;
      child.receiveShadow = true;
    }
  });
  return object;
}

/** A cylinder whose axis runs along a unit vector, between two distances along it. */
function tube(radius: number, from: number, to: number, axis: THREE.Vector3, material: THREE.Material,
  radiusEnd = radius, segments = 40, origin = new THREE.Vector3()): THREE.Mesh {
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radiusEnd, radius, Math.abs(to - from), segments), material);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), axis);
  mesh.position.copy(origin).addScaledVector(axis, 0.5 * (from + to));
  return mesh;
}

/** A frame that maps local (x, y, z) to the given axes. */
function frame(x: THREE.Vector3, y: THREE.Vector3, z: THREE.Vector3): THREE.Quaternion {
  return new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(x, y, z));
}

/** Any unit vector perpendicular to the given one. */
function perpendicular(axis: THREE.Vector3): THREE.Vector3 {
  const helper = Math.abs(axis.z) < 0.9 ? new THREE.Vector3(0, 0, 1) : new THREE.Vector3(1, 0, 0);
  return new THREE.Vector3().crossVectors(axis, helper).normalize();
}

function bodyBox(size: THREE.Vector3, faces: THREE.Material[], materials: Materials): THREE.Group {
  const group = new THREE.Group();
  group.add(new THREE.Mesh(new THREE.BoxGeometry(size.x, size.y, size.z), faces));
  // structural edges
  const bar = 0.025;
  const half = size.clone().multiplyScalar(0.5);
  for (const [axis, length] of [[0, size.x], [1, size.y], [2, size.z]] as [number, number][]) {
    const dims = [bar, bar, bar];
    dims[axis] = length + bar;
    const others = [0, 1, 2].filter((a) => a !== axis);
    for (const sa of [-1, 1]) {
      for (const sb of [-1, 1]) {
        const edge = new THREE.Mesh(new THREE.BoxGeometry(dims[0], dims[1], dims[2]), materials.aluminum);
        const position = [0, 0, 0];
        position[others[0]] = sa * half.getComponent(others[0]);
        position[others[1]] = sb * half.getComponent(others[1]);
        edge.position.fromArray(position);
        group.add(edge);
      }
    }
  }
  return group;
}

/** Index of the box face (+x, -x, +y, -y, +z, -z) whose normal is closest to a direction. */
function faceIndex(direction: THREE.Vector3): number {
  const a = [Math.abs(direction.x), Math.abs(direction.y), Math.abs(direction.z)];
  const axis = a.indexOf(Math.max(...a));
  return 2 * axis + (direction.getComponent(axis) >= 0 ? 0 : 1);
}

function halfExtent(size: THREE.Vector3, direction: THREE.Vector3): number {
  return 0.5 * (Math.abs(direction.x) * size.x + Math.abs(direction.y) * size.y + Math.abs(direction.z) * size.z);
}

/** Two solar wings, each of three hinged panels, on yokes. */
function wings(geometry: SpacecraftGeometry, size: THREE.Vector3, materials: Materials): THREE.Group {
  const group = new THREE.Group();
  const axis = v3(geometry.wing_axis).normalize();
  const normal = v3(geometry.wing_normal).normalize();
  const across = new THREE.Vector3().crossVectors(normal, axis).normalize();
  const root = halfExtent(size, axis) + geometry.wing_gap;
  const panels = 3, gap = 0.025, thickness = 0.028;
  const length = (geometry.wing_length - (panels - 1) * gap) / panels;
  const width = geometry.wing_width;

  const cells = materials.cells.clone();
  cells.needsUpdate = true;
  cells.repeat.set(length / 0.56, width / 0.28);
  const cellMaterial = new THREE.MeshPhysicalMaterial({
    map: cells, metalness: 0.35, roughness: 0.22, clearcoat: 0.7, clearcoatRoughness: 0.12,
  });
  const edge = materials.aluminum;

  for (const side of [1, -1]) {
    const out = axis.clone().multiplyScalar(side);
    const sideAcross = across.clone().multiplyScalar(side);
    const orientation = frame(out, sideAcross, normal);
    for (let p = 0; p < panels; p++) {
      const panel = new THREE.Mesh(new THREE.BoxGeometry(length, width, thickness),
        [edge, edge, edge, edge, cellMaterial, materials.panelBack]);
      panel.quaternion.copy(orientation);
      panel.position.copy(out).multiplyScalar(root + p * (length + gap) + length / 2);
      group.add(panel);
      if (p > 0) {
        for (const s of [-0.35, 0.35]) {
          const hinge = tube(0.012, -0.03, 0.03, out, edge, 0.012, 12,
            out.clone().multiplyScalar(root + p * (length + gap) - gap / 2).addScaledVector(sideAcross, s * width));
          group.add(hinge);
        }
      }
    }
    // yoke: two struts from the body to the root of the wing, and the drive
    const base = out.clone().multiplyScalar(halfExtent(size, axis));
    group.add(tube(0.045, 0, 0.05, out, materials.dark, 0.045, 24, base));
    for (const s of [-0.3, 0.3]) {
      const start = base.clone().addScaledVector(out, 0.04);
      const end = out.clone().multiplyScalar(root).addScaledVector(sideAcross, s * width);
      const strut = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, start.distanceTo(end), 10), edge);
      strut.position.copy(start).add(end).multiplyScalar(0.5);
      strut.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), end.clone().sub(start).normalize());
      group.add(strut);
    }
  }
  return group;
}

export interface PortParts {
  group: THREE.Group;
  /** Moving part of a soft-capture system, displaced along the axis during capture. */
  ring: THREE.Group;
}

/** Docking mechanism: base, ring with three guide petals, hatch and latches. */
function dockingPort(position: THREE.Vector3, axis: THREE.Vector3, faceDistance: number, materials: Materials,
  softCapture: boolean): PortParts {
  const group = new THREE.Group();
  const portDistance = position.dot(axis);
  const offset = position.clone().addScaledVector(axis, -portDistance);
  const length = Math.max(portDistance - faceDistance, 0.04);
  const base = faceDistance;
  const ringPlane = portDistance;
  const ringRadius = 0.24;
  const side = perpendicular(axis);
  const side2 = new THREE.Vector3().crossVectors(axis, side);

  group.add(tube(0.33, base - 0.01, base + 0.03, axis, materials.aluminum, 0.33, 48, offset));
  group.add(tube(0.27, base, base + length * 0.55, axis, materials.dark, 0.27, 48, offset));

  const ring = new THREE.Group();
  const torus = new THREE.Mesh(new THREE.TorusGeometry(ringRadius, 0.022, 14, 64), materials.aluminum);
  torus.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
  torus.position.copy(offset).addScaledVector(axis, ringPlane - 0.02);
  ring.add(torus);
  const hatch = new THREE.Mesh(new THREE.CircleGeometry(ringRadius - 0.02, 48), materials.dark);
  hatch.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
  hatch.position.copy(offset).addScaledVector(axis, ringPlane - 0.035);
  ring.add(hatch);

  // three guide petals leaning outward, and three latches between them
  const petalShape = new THREE.Shape();
  petalShape.moveTo(-0.07, 0); petalShape.lineTo(0.07, 0); petalShape.lineTo(0.025, 0.11); petalShape.lineTo(-0.025, 0.11);
  petalShape.closePath();
  const petalGeometry = new THREE.ExtrudeGeometry(petalShape, { depth: 0.012, bevelEnabled: false });
  for (let k = 0; k < 3; k++) {
    const angle = (2 * Math.PI * k) / 3;
    const radial = side.clone().multiplyScalar(Math.cos(angle)).addScaledVector(side2, Math.sin(angle));
    const tangent = new THREE.Vector3().crossVectors(axis, radial);
    const petal = new THREE.Mesh(petalGeometry, materials.aluminum);
    // local x along the tangent, y along the axis tilted outward, z radial
    const up = axis.clone().multiplyScalar(Math.cos(0.45)).addScaledVector(radial, Math.sin(0.45)).normalize();
    const outward = new THREE.Vector3().crossVectors(tangent, up);
    petal.quaternion.copy(frame(tangent, up, outward));
    petal.position.copy(offset).addScaledVector(axis, ringPlane - 0.03).addScaledVector(radial, ringRadius - 0.05);
    ring.add(petal);
    const latchAngle = angle + Math.PI / 3;
    const latchRadial = side.clone().multiplyScalar(Math.cos(latchAngle)).addScaledVector(side2, Math.sin(latchAngle));
    const latch = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.04, 0.05), materials.dark);
    latch.quaternion.copy(frame(new THREE.Vector3().crossVectors(axis, latchRadial), latchRadial, axis));
    latch.position.copy(offset).addScaledVector(axis, ringPlane - 0.03).addScaledVector(latchRadial, ringRadius + 0.01);
    ring.add(latch);
  }
  group.add(ring);

  if (softCapture) {
    // six struts of the soft-capture platform between the base and the ring
    for (let k = 0; k < 6; k++) {
      const a0 = (2 * Math.PI * Math.floor(k / 2)) / 3 + (k % 2 ? 0.25 : -0.25);
      const a1 = (2 * Math.PI * Math.floor(((k + 1) % 6) / 2)) / 3 + (k % 2 ? -0.25 : 0.25) + (k % 2 ? 0 : 0);
      const p0 = offset.clone().addScaledVector(axis, base + 0.03)
        .addScaledVector(side, 0.22 * Math.cos(a0)).addScaledVector(side2, 0.22 * Math.sin(a0));
      const p1 = offset.clone().addScaledVector(axis, ringPlane - 0.04)
        .addScaledVector(side, 0.2 * Math.cos(a1)).addScaledVector(side2, 0.2 * Math.sin(a1));
      const strut = new THREE.Mesh(new THREE.CylinderGeometry(0.01, 0.01, p0.distanceTo(p1), 8), materials.aluminum);
      strut.position.copy(p0).add(p1).multiplyScalar(0.5);
      strut.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), p1.clone().sub(p0).normalize());
      group.add(strut);
    }
  }
  return { group, ring };
}

/** A small rocket nozzle, exit toward the given direction. */
function nozzle(position: THREE.Vector3, exhaust: THREE.Vector3, materials: Materials, scale = 1): THREE.Mesh {
  const points = [];
  for (let i = 0; i <= 10; i++) {
    const s = i / 10;
    points.push(new THREE.Vector2((0.012 + 0.03 * s * s) * scale, s * 0.06 * scale));
  }
  const mesh = new THREE.Mesh(new THREE.LatheGeometry(points, 20), materials.nozzle);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), exhaust);
  mesh.position.copy(position);
  return mesh;
}

export interface ChiefModel {
  group: THREE.Group;
  port: PortParts;
}

export function buildChief(geometry: SpacecraftGeometry, materials: Materials): ChiefModel {
  const size = v3(geometry.body_size);
  const portAxis = v3(geometry.port_axis).normalize();
  const faces: THREE.Material[] = [materials.gold, materials.gold, materials.gold, materials.gold, materials.gold,
    materials.gold];
  faces[0] = materials.white;              // +x: zenith radiator
  faces[faceIndex(portAxis)] = materials.dark;
  const group = new THREE.Group();
  group.name = 'chief';
  group.add(bodyBox(size, faces, materials));
  group.add(wings(geometry, size, materials));

  const port = dockingPort(v3(geometry.port_position), portAxis, halfExtent(size, portAxis), materials, false);
  group.add(port.group);

  // visual target next to the port, on a short standoff
  const target = v3((geometry.target_position as number[]) ?? geometry.port_position);
  const face = halfExtent(size, portAxis);
  const lateral = target.clone().addScaledVector(portAxis, -target.dot(portAxis));
  const plate = new THREE.Mesh(new THREE.PlaneGeometry(0.12, 0.12), materials.target);
  plate.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), portAxis);
  plate.position.copy(target).addScaledVector(portAxis, 0.003);
  group.add(plate);
  group.add(tube(0.012, face, target.dot(portAxis), portAxis, materials.aluminum, 0.012, 12, lateral));

  // high-gain antenna under the body, toward the Earth
  const down = new THREE.Vector3(-1, 0, 0);
  const dishPoints = [];
  for (let i = 0; i <= 16; i++) {
    const r = 0.34 * (i / 16);
    dishPoints.push(new THREE.Vector2(r, (r * r) / (4 * 0.28)));
  }
  const dish = new THREE.Mesh(new THREE.LatheGeometry(dishPoints, 40), new THREE.MeshStandardMaterial({
    color: 0xeef0f2, roughness: 0.5, metalness: 0.05, side: THREE.DoubleSide,
  }));
  const dishBase = down.clone().multiplyScalar(size.x / 2 + 0.25).add(new THREE.Vector3(0, size.y * 0.15, 0));
  dish.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), down);
  dish.position.copy(dishBase);
  group.add(dish);
  group.add(tube(0.025, size.x / 2, size.x / 2 + 0.25, down, materials.aluminum, 0.02, 12,
    new THREE.Vector3(0, size.y * 0.15, 0).sub(new THREE.Vector3(0, 0, 0))));

  // star trackers with their baffles, on the zenith face
  for (const [y, z, tilt] of [[0.45, 0.5, 0.4], [0.45, -0.5, -0.4]] as [number, number, number][]) {
    const direction = new THREE.Vector3(1, 0, tilt).normalize();
    const origin = new THREE.Vector3(size.x / 2, y * size.y / 2, z * size.z / 2);
    group.add(tube(0.045, 0, 0.08, direction, materials.dark, 0.045, 20, origin));
    group.add(tube(0.05, 0.08, 0.2, direction, materials.dark, 0.08, 20, origin));
  }

  // attitude thrusters at the corners of the faces normal to the orbit
  for (const sz of [1, -1]) {
    for (const sy of [1, -1]) {
      const corner = new THREE.Vector3(-size.x / 2 + 0.08, sy * (size.y / 2 - 0.08), sz * size.z / 2);
      group.add(nozzle(corner, new THREE.Vector3(0, 0, sz), materials, 0.9));
    }
  }
  shadowed(group);
  return { group, port };
}

export interface Thruster {
  position: THREE.Vector3;
  /** Direction in which the exhaust leaves (opposite to the force). */
  exhaust: THREE.Vector3;
  axis: number;
  sign: number;
}

/** Thruster layout of the deputy: from the replay, or two balanced thrusters per direction of each axis. */
export function deputyThrusters(geometry: SpacecraftGeometry): Thruster[] {
  const recorded = geometry.thrusters as { position: number[]; direction: number[] }[] | undefined;
  if (recorded?.length) {
    return recorded.map((t) => {
      const force = v3(t.direction).normalize();
      const a = [Math.abs(force.x), Math.abs(force.y), Math.abs(force.z)];
      const axis = a.indexOf(Math.max(...a));
      return { position: v3(t.position), exhaust: force.clone().negate(), axis, sign: Math.sign(force.getComponent(axis)) };
    });
  }
  const size = v3(geometry.body_size);
  const thrusters: Thruster[] = [];
  for (let axis = 0; axis < 3; axis++) {
    for (const sign of [1, -1]) {
      const exhaust = new THREE.Vector3().setComponent(axis, -sign);
      const other = (axis + 1) % 3, third = (axis + 2) % 3;
      // a balanced pair on diagonally opposite corners, as in sim.plume.pairs_layout
      for (const s of [1, -1]) {
        const position = exhaust.clone().multiplyScalar(size.getComponent(axis) / 2);
        position.setComponent(other, s * size.getComponent(other) * 0.36);
        position.setComponent(third, s * size.getComponent(third) * 0.36);
        thrusters.push({ position, exhaust, axis, sign });
      }
    }
  }
  return thrusters;
}

const PLUME_VERTEX = /* glsl */ `
#include <common>
#include <logdepthbuf_pars_vertex>
varying vec2 vUv;
void main() {
  vUv = uv;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  #include <logdepthbuf_vertex>
}`;

const PLUME_FRAGMENT = /* glsl */ `
#include <common>
#include <logdepthbuf_pars_fragment>
uniform float level;
uniform float time;
varying vec2 vUv;
void main() {
  #include <logdepthbuf_fragment>
  // vUv.y runs from the exit plane (1) to the tip of the plume (0)
  float along = 1.0 - vUv.y;
  float core = exp(-along * 3.2);
  float flicker = 0.85 + 0.15 * sin(time * 53.0 + vUv.x * 40.0) * sin(time * 31.0);
  vec3 hot = vec3(1.0, 0.82, 0.55);
  vec3 cool = vec3(0.55, 0.65, 1.0);
  vec3 color = mix(cool, hot, core) * (0.2 + 1.7 * core) * level * flicker;
  float alpha = clamp(core * level * 0.8, 0.0, 1.0);
  gl_FragColor = vec4(color, alpha);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

export interface Plume {
  mesh: THREE.Mesh;
  material: THREE.ShaderMaterial;
  thruster: Thruster;
}

export interface DeputyModel {
  group: THREE.Group;
  port: PortParts;
  plumes: Plume[];
  sensorFront: THREE.Vector3;
  thrusters: Thruster[];
}

export function buildDeputy(geometry: SpacecraftGeometry & Record<string, any>, materials: Materials): DeputyModel {
  const size = v3(geometry.body_size);
  const portAxis = v3(geometry.port_axis).normalize();
  const faces: THREE.Material[] = [materials.dark, materials.amber, materials.white, materials.white, materials.amber,
    materials.amber];
  faces[faceIndex(portAxis)] = materials.dark;
  const group = new THREE.Group();
  group.name = 'deputy';
  group.add(bodyBox(size, faces, materials));
  group.add(wings(geometry, size, materials));
  const port = dockingPort(v3(geometry.port_position), portAxis, halfExtent(size, portAxis), materials, true);
  group.add(port.group);

  // relative-navigation sensor: a camera and rangefinder head looking along the boresight
  const sensor = v3(geometry.sensor_position ?? [size.x / 2, 0, 0]);
  const boresight = v3(geometry.sensor_boresight ?? [1, 0, 0]).normalize();
  const head = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.11, 0.11), materials.dark);
  head.quaternion.copy(frame(boresight, perpendicular(boresight), new THREE.Vector3().crossVectors(boresight, perpendicular(boresight))));
  const back = halfExtent(size, boresight);
  const headCenter = sensor.clone().addScaledVector(boresight, back - sensor.dot(boresight) + 0.07);
  head.position.copy(headCenter);
  group.add(head);
  const lensCenter = headCenter.clone().addScaledVector(boresight, 0.07);
  group.add(tube(0.04, 0, 0.03, boresight, materials.aluminum, 0.045, 24, lensCenter));
  const lens = new THREE.Mesh(new THREE.CircleGeometry(0.032, 24), materials.lens);
  lens.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), boresight);
  lens.position.copy(lensCenter).addScaledVector(boresight, 0.031);
  group.add(lens);
  const sensorFront = lensCenter.clone().addScaledVector(boresight, 0.035);

  // star tracker and antennas
  const zenith = new THREE.Vector3(0, 0, 1);
  group.add(tube(0.035, size.z / 2, size.z / 2 + 0.12, zenith, materials.dark, 0.055, 16,
    new THREE.Vector3(-size.x * 0.25, size.y * 0.25, 0)));
  for (const s of [1, -1]) {
    group.add(tube(0.006, size.y / 2, size.y / 2 + 0.22, new THREE.Vector3(0, s, 0), materials.aluminum, 0.004, 8,
      new THREE.Vector3(-size.x * 0.3, 0, -size.z * 0.3)));
  }

  const thrusters = deputyThrusters(geometry);
  const plumes: Plume[] = [];
  for (const thruster of thrusters) {
    group.add(nozzle(thruster.position, thruster.exhaust, materials));
    const material = new THREE.ShaderMaterial({
      uniforms: { level: { value: 0 }, time: { value: 0 } },
      vertexShader: PLUME_VERTEX,
      fragmentShader: PLUME_FRAGMENT,
      transparent: true,
      depthWrite: false,
      blending: THREE.AdditiveBlending,
      side: THREE.DoubleSide,
    });
    const length = 0.9;
    const cone = new THREE.Mesh(new THREE.ConeGeometry(0.16, length, 24, 1, true), material);
    // the apex of the cone geometry is at +y; put it at the nozzle and the base downstream
    cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, -1, 0), thruster.exhaust);
    cone.position.copy(thruster.position).addScaledVector(thruster.exhaust, 0.06 + length / 2);
    cone.visible = false;
    cone.renderOrder = 3;
    group.add(cone);
    plumes.push({ mesh: cone, material, thruster });
  }
  shadowed(group);
  for (const plume of plumes) {
    plume.mesh.castShadow = false;
    plume.mesh.receiveShadow = false;
  }
  return { group, port, plumes, sensorFront, thrusters };
}

/** Outline of the chief at its estimated attitude: what the navigation believes. */
export function buildChiefGhost(geometry: SpacecraftGeometry, color = 0x6ff0a8): THREE.Group {
  const size = v3(geometry.body_size);
  const group = new THREE.Group();
  const material = new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.8, depthWrite: false });
  group.add(new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(size.x * 1.01, size.y * 1.01, size.z * 1.01)), material));
  const axis = v3(geometry.port_axis).normalize();
  const port = v3(geometry.port_position);
  group.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([port, port.clone().addScaledVector(axis, 2.5)]), material));
  return group;
}

/** Outline of the deputy at another attitude: the commanded one. */
export function buildGhost(geometry: SpacecraftGeometry, color = 0x6fe3ff): THREE.Group {
  const size = v3(geometry.body_size);
  const group = new THREE.Group();
  const material = new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.85, depthWrite: false });
  group.add(new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(size.x, size.y, size.z)), material));
  const axis = v3(geometry.port_axis).normalize();
  const tip = axis.clone().multiplyScalar(halfExtent(size, axis) + 0.6);
  group.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), tip]), material));
  const head = new THREE.Mesh(new THREE.ConeGeometry(0.05, 0.14, 12),
    new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.85 }));
  head.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), axis);
  head.position.copy(tip);
  group.add(head);
  return group;
}
