// What the simulation knows and plans, drawn in the scene: the trajectory,
// the approach corridor, the field of view of the relative sensor, the line
// of sight when it measures, the hold points, the navigation estimate with
// its uncertainty, and the commanded attitude.

import * as THREE from 'three';
import { Line2 } from 'three/addons/lines/Line2.js';
import { LineGeometry } from 'three/addons/lines/LineGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { LVLH_TO_SCENE, lvlhArrayToScene, lvlhToScene } from '../math/frames';
import type { Channel, PhaseInfo, ReplayHeader } from '../replay/format';

/** Eigenvalues and eigenvectors of a symmetric 3x3 matrix, by Jacobi rotations. */
export function symmetricEigen(m: number[][]): { values: number[]; vectors: THREE.Vector3[] } {
  const a = m.map((row) => row.slice());
  const v = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  for (let sweep = 0; sweep < 32; sweep++) {
    let off = 0;
    for (let p = 0; p < 3; p++) for (let q = p + 1; q < 3; q++) off += a[p][q] * a[p][q];
    if (off < 1e-30) break;
    for (let p = 0; p < 3; p++) {
      for (let q = p + 1; q < 3; q++) {
        if (Math.abs(a[p][q]) < 1e-300) continue;
        const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
        const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
        const c = 1 / Math.sqrt(t * t + 1), s = t * c;
        for (let k = 0; k < 3; k++) {
          const akp = a[k][p], akq = a[k][q];
          a[k][p] = c * akp - s * akq;
          a[k][q] = s * akp + c * akq;
        }
        for (let k = 0; k < 3; k++) {
          const apk = a[p][k], aqk = a[q][k];
          a[p][k] = c * apk - s * aqk;
          a[q][k] = s * apk + c * aqk;
        }
        for (let k = 0; k < 3; k++) {
          const vkp = v[k][p], vkq = v[k][q];
          v[k][p] = c * vkp - s * vkq;
          v[k][q] = s * vkp + c * vkq;
        }
      }
    }
  }
  return {
    values: [a[0][0], a[1][1], a[2][2]],
    vectors: [0, 1, 2].map((j) => new THREE.Vector3(v[0][j], v[1][j], v[2][j])),
  };
}

function phaseColor(phases: PhaseInfo[], id: number): THREE.Color {
  const phase = phases.find((p) => p.id === id);
  return new THREE.Color(phase?.color ?? '#9aa5b5');
}

export class Aids {
  readonly group = new THREE.Group();
  readonly trajectory: Line2;
  readonly path: THREE.Line;
  readonly corridor = new THREE.Group();
  readonly holdPoints = new THREE.Group();
  readonly estimate = new THREE.Group();
  readonly ellipsoid: THREE.Mesh;
  readonly lineOfSight: THREE.Line;
  readonly fov: THREE.Mesh;
  /** V-bar and R-bar with distance ticks, for the views kilometres wide. */
  readonly grid = new THREE.Group();
  readonly gridTicks: { position: THREE.Vector3; text: string }[] = [];
  private readonly trajectoryMaterial: LineMaterial;
  private readonly count: number;
  private readonly fovLength = 30;

  constructor(header: ReplayHeader, t: ArrayLike<number>, position: Channel, phase: Channel | undefined) {
    this.count = t.length;
    const points: number[] = [];
    const colors: number[] = [];
    const scene = new THREE.Vector3();
    const phases = header.phases ?? [];
    for (let k = 0; k < this.count; k++) {
      lvlhArrayToScene(position.data, 3 * k, scene);
      points.push(scene.x, scene.y, scene.z);
      const color = phaseColor(phases, phase ? phase.data[k] : -1);
      colors.push(color.r, color.g, color.b);
    }
    // the whole path, faint, and the part flown, in the colours of the phases
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
    this.path = new THREE.Line(geometry, new THREE.LineBasicMaterial({
      color: 0x9aa5b5, transparent: true, opacity: 0.22, depthWrite: false,
    }));
    this.path.frustumCulled = false;
    this.group.add(this.path);

    const lineGeometry = new LineGeometry();
    lineGeometry.setPositions(points);
    lineGeometry.setColors(colors);
    this.trajectoryMaterial = new LineMaterial({ linewidth: 2.2, vertexColors: true, transparent: true, opacity: 0.95 });
    this.trajectory = new Line2(lineGeometry, this.trajectoryMaterial);
    this.trajectory.frustumCulled = false;
    this.group.add(this.trajectory);

    this.buildCorridor(header);
    this.buildHoldPoints(header);

    this.ellipsoid = new THREE.Mesh(new THREE.SphereGeometry(1, 32, 16), new THREE.MeshBasicMaterial({
      color: 0x6ff0a8, transparent: true, opacity: 0.16, depthWrite: false,
    }));
    const rings = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.SphereGeometry(1, 16, 8), 30),
      new THREE.LineBasicMaterial({ color: 0x6ff0a8, transparent: true, opacity: 0.35, depthWrite: false }));
    this.ellipsoid.add(rings);
    const dot = new THREE.Mesh(new THREE.SphereGeometry(0.06, 12, 8), new THREE.MeshBasicMaterial({ color: 0x6ff0a8 }));
    this.estimate.add(this.ellipsoid, dot);
    this.group.add(this.estimate);

    this.lineOfSight = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      new THREE.LineDashedMaterial({ color: 0x7dffa0, dashSize: 0.4, gapSize: 0.25, transparent: true, opacity: 0.8 }));
    this.lineOfSight.frustumCulled = false;
    this.group.add(this.lineOfSight);

    const fovAngle = THREE.MathUtils.degToRad(Number(header.geometry?.deputy?.sensor_fov_deg ?? 20));
    const fovRadius = Math.tan(fovAngle) * this.fovLength;
    this.fov = new THREE.Mesh(
      new THREE.ConeGeometry(fovRadius, this.fovLength, 48, 1, true),
      new THREE.MeshBasicMaterial({ color: 0x7dffa0, transparent: true, opacity: 0.025, side: THREE.DoubleSide, depthWrite: false }),
    );
    // outline: four generatrices and the rim at the far end (the cone geometry has its apex at +y)
    const outline: THREE.Vector3[] = [];
    const apex = new THREE.Vector3(0, this.fovLength / 2, 0);
    for (let i = 0; i < 4; i++) {
      const angle = (i * Math.PI) / 2 + Math.PI / 4;
      outline.push(apex, new THREE.Vector3(fovRadius * Math.cos(angle), -this.fovLength / 2, fovRadius * Math.sin(angle)));
    }
    for (let i = 0; i < 64; i++) {
      const a0 = (2 * Math.PI * i) / 64, a1 = (2 * Math.PI * (i + 1)) / 64;
      outline.push(new THREE.Vector3(fovRadius * Math.cos(a0), -this.fovLength / 2, fovRadius * Math.sin(a0)),
        new THREE.Vector3(fovRadius * Math.cos(a1), -this.fovLength / 2, fovRadius * Math.sin(a1)));
    }
    const edges = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(outline),
      new THREE.LineBasicMaterial({ color: 0x7dffa0, transparent: true, opacity: 0.4, depthWrite: false }));
    this.fov.add(edges);
  }

  /** Axes of the LVLH frame through the target, ticked every step metres over the extent. */
  buildGrid(extent: number): void {
    const step = [100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000].find((s) => extent / s <= 8) ?? 100000;
    const reach = Math.ceil(extent / step) * step;
    const points: THREE.Vector3[] = [];
    // V-bar (along-track, scene X) and R-bar (radial, scene Y)
    points.push(new THREE.Vector3(-reach, 0, 0), new THREE.Vector3(reach, 0, 0));
    points.push(new THREE.Vector3(0, -reach / 2, 0), new THREE.Vector3(0, reach / 2, 0));
    const tick = step * 0.06;
    for (let d = -reach; d <= reach; d += step) {
      if (d === 0) continue;
      points.push(new THREE.Vector3(d, -tick, 0), new THREE.Vector3(d, tick, 0));
      this.gridTicks.push({ position: new THREE.Vector3(d, -tick * 2.5, 0), text: `${d / 1000} km` });
      if (Math.abs(d) <= reach / 2) {
        points.push(new THREE.Vector3(-tick, d, 0), new THREE.Vector3(tick, d, 0));
      }
    }
    const lines = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(points),
      new THREE.LineBasicMaterial({ color: 0x5f7396, transparent: true, opacity: 0.55, depthWrite: false }));
    lines.frustumCulled = false;
    this.grid.add(lines);
    this.grid.visible = false;
    this.group.add(this.grid);
  }

  setResolution(width: number, height: number): void {
    this.trajectoryMaterial.resolution.set(width, height);
  }

  private buildCorridor(header: ReplayHeader): void {
    const corridor = header.corridor;
    const port = header.geometry?.chief?.port_position;
    const axisLvlh = header.geometry?.chief?.port_axis;
    if (!corridor || !port || !axisLvlh) return;
    const axis = lvlhToScene(axisLvlh[0], axisLvlh[1], axisLvlh[2]).normalize();
    const origin = lvlhToScene(port[0], port[1], port[2]);
    const length = 150;
    const slope = Math.tan(THREE.MathUtils.degToRad(corridor.half_angle_deg));
    const radiusEnd = corridor.radius + slope * length;
    const surface = new THREE.Mesh(
      new THREE.CylinderGeometry(corridor.radius, radiusEnd, length, 64, 1, true),
      new THREE.ShaderMaterial({
        uniforms: { color: { value: new THREE.Color(0xb48cff) } },
        vertexShader: `#include <common>
#include <logdepthbuf_pars_vertex>
varying float vAlong;
void main() { vAlong = uv.y; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
#include <logdepthbuf_vertex>
}`,
        fragmentShader: `#include <common>
#include <logdepthbuf_pars_fragment>
uniform vec3 color; varying float vAlong;
void main() {
#include <logdepthbuf_fragment>
  gl_FragColor = vec4(color, 0.10 * (1.0 - vAlong) + 0.02); }`,
        transparent: true, depthWrite: false, side: THREE.DoubleSide,
      }),
    );
    // the cylinder geometry runs along +y with its first radius at the top
    surface.quaternion.setFromUnitVectors(new THREE.Vector3(0, -1, 0), axis);
    surface.position.copy(origin).addScaledVector(axis, length / 2);
    this.corridor.add(surface);

    const ringMaterial = new THREE.LineBasicMaterial({ color: 0xb48cff, transparent: true, opacity: 0.45 });
    const abortMaterial = new THREE.LineDashedMaterial({ color: 0xff8a7a, transparent: true, opacity: 0.4, dashSize: 0.3, gapSize: 0.3 });
    const abortSlope = Math.tan(THREE.MathUtils.degToRad(corridor.abort_half_angle_deg ?? corridor.half_angle_deg));
    for (const distance of [2, 5, 10, 20, 40, 70, 100, 150]) {
      for (const [radius, material] of [[corridor.radius + slope * distance, ringMaterial],
        [(corridor.abort_radius ?? corridor.radius) + abortSlope * distance, abortMaterial]] as [number, THREE.Material][]) {
        const rim: THREE.Vector3[] = [];
        for (let i = 0; i <= 64; i++) {
          const angle = (2 * Math.PI * i) / 64;
          rim.push(new THREE.Vector3(radius * Math.cos(angle), radius * Math.sin(angle), 0));
        }
        const circle = new THREE.Line(new THREE.BufferGeometry().setFromPoints(rim), material);
        circle.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
        circle.position.copy(origin).addScaledVector(axis, distance);
        if (material instanceof THREE.LineDashedMaterial) circle.computeLineDistances();
        this.corridor.add(circle);
      }
    }
    this.group.add(this.corridor);
  }

  private buildHoldPoints(header: ReplayHeader): void {
    const material = new THREE.MeshBasicMaterial({ color: 0xcfe0ff, transparent: true, opacity: 0.85 });
    for (const point of header.hold_points ?? []) {
      const marker = new THREE.Mesh(new THREE.OctahedronGeometry(0.25), material);
      marker.position.copy(lvlhToScene(point[0], point[1], point[2]));
      marker.userData.scaleWithDistance = true;
      this.holdPoints.add(marker);
    }
    this.group.add(this.holdPoints);
  }

  /** The flown part of the trajectory goes up to sample k. */
  setProgress(k: number): void {
    // one instance per segment between consecutive samples
    this.trajectory.geometry.instanceCount = Math.max(0, Math.min(k, this.count - 1));
  }

  /** Estimate and its 3-sigma ellipsoid; covariance in LVLH as (xx, xy, xz, yy, yz, zz) [m^2]. */
  setEstimate(positionScene: THREE.Vector3, covariance: number[] | null, sigma = 3): void {
    this.estimate.position.copy(positionScene);
    if (!covariance) {
      this.ellipsoid.visible = false;
      return;
    }
    this.ellipsoid.visible = true;
    const [xx, xy, xz, yy, yz, zz] = covariance;
    const c = new THREE.Matrix3().set(xx, xy, xz, xy, yy, yz, xz, yz, zz);
    // to scene axes: C' = M C M^T
    const m = LVLH_TO_SCENE.clone();
    const s = m.clone().multiply(c).multiply(m.clone().transpose());
    const e = s.elements; // column-major
    const { values, vectors } = symmetricEigen([[e[0], e[3], e[6]], [e[1], e[4], e[7]], [e[2], e[5], e[8]]]);
    const z = new THREE.Vector3().crossVectors(vectors[0], vectors[1]);
    if (z.dot(vectors[2]) < 0) vectors[2].negate();
    this.ellipsoid.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(vectors[0], vectors[1], vectors[2]));
    this.ellipsoid.scale.set(
      sigma * Math.sqrt(Math.max(values[0], 1e-12)),
      sigma * Math.sqrt(Math.max(values[1], 1e-12)),
      sigma * Math.sqrt(Math.max(values[2], 1e-12)),
    );
  }

  /** The line of sight from the sensor to the target, solid when the sensor measured. */
  setLineOfSight(from: THREE.Vector3, to: THREE.Vector3, valid: boolean, visible: boolean): void {
    const positions = this.lineOfSight.geometry.getAttribute('position') as THREE.BufferAttribute;
    positions.setXYZ(0, from.x, from.y, from.z);
    positions.setXYZ(1, to.x, to.y, to.z);
    positions.needsUpdate = true;
    this.lineOfSight.computeLineDistances();
    const material = this.lineOfSight.material as THREE.LineDashedMaterial;
    material.color.set(valid ? 0x7dffa0 : 0xff6b66);
    material.opacity = valid ? 0.8 : 0.35;
    this.lineOfSight.visible = visible;
  }

  /** Length of the field-of-view cone, attached to the deputy along +x of its sensor. */
  placeFov(sensorFront: THREE.Vector3, boresight: THREE.Vector3, reach: number): void {
    const length = Math.min(Math.max(reach, 0.5), this.fovLength);
    const scale = length / this.fovLength;
    this.fov.scale.setScalar(scale);
    this.fov.quaternion.setFromUnitVectors(new THREE.Vector3(0, -1, 0), boresight);
    this.fov.position.copy(sensorFront).addScaledVector(boresight, length / 2);
  }
}
