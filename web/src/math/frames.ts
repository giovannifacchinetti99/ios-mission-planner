// Frames of the replay and of the scene.
//
// The scene is drawn in the LVLH frame of the chief, mapped to the axes of
// the graphics library with the flight direction to the right and the
// radial direction up: (X, Y, Z)_scene = (y, x, -z)_LVLH. The mapping is a
// proper rotation (determinant +1). Things fixed in inertial space (the
// Earth, the stars, the Sun) are placed with the rotation from the
// Earth-centered inertial frame to LVLH, computed from the state of the
// chief at each instant.

import * as THREE from 'three';

/** LVLH to scene, as a matrix acting on column vectors. */
export const LVLH_TO_SCENE = new THREE.Matrix3().set(0, 1, 0, 1, 0, 0, 0, 0, -1);
export const LVLH_TO_SCENE_Q = new THREE.Quaternion().setFromRotationMatrix(
  new THREE.Matrix4().setFromMatrix3(LVLH_TO_SCENE),
);

export function lvlhToScene(x: number, y: number, z: number, out = new THREE.Vector3()): THREE.Vector3 {
  return out.set(y, x, -z);
}

export function lvlhArrayToScene(a: ArrayLike<number>, offset = 0, out = new THREE.Vector3()): THREE.Vector3 {
  return out.set(a[offset + 1], a[offset], -a[offset + 2]);
}

/** Attitude body -> LVLH (x, y, z, w) to body -> scene. */
export function bodyToSceneQuaternion(q: ArrayLike<number>, out = new THREE.Quaternion()): THREE.Quaternion {
  out.set(q[0], q[1], q[2], q[3]);
  return out.premultiply(LVLH_TO_SCENE_Q);
}

/** Rows of the rotation from inertial to LVLH, from the inertial state of the chief (any length unit). */
export function lvlhAxes(state: ArrayLike<number>): [THREE.Vector3, THREE.Vector3, THREE.Vector3] {
  const r = new THREE.Vector3(state[0], state[1], state[2]);
  const v = new THREE.Vector3(state[3], state[4], state[5]);
  const rHat = r.clone().normalize();
  const h = new THREE.Vector3().crossVectors(r, v).normalize();
  const theta = new THREE.Vector3().crossVectors(h, rHat);
  return [rHat, theta, h];
}

/** Matrix from inertial (ECI) to scene axes, for the chief state given. */
export function inertialToScene(state: ArrayLike<number>, out = new THREE.Matrix4()): THREE.Matrix4 {
  const [x, y, z] = lvlhAxes(state);
  // rows of inertial->LVLH are x, y, z; scene rows are (y, x, -z)
  return out.set(
    y.x, y.y, y.z, 0,
    x.x, x.y, x.z, 0,
    -z.x, -z.y, -z.z, 0,
    0, 0, 0, 1,
  );
}

/** Rotation from the Earth-fixed to the inertial frame at a sidereal angle. */
export function earthFixedToInertial(theta: number, out = new THREE.Matrix4()): THREE.Matrix4 {
  const c = Math.cos(theta), s = Math.sin(theta);
  return out.set(
    c, -s, 0, 0,
    s, c, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1,
  );
}

/**
 * Sphere geometry of three.js to Earth-fixed axes: the sphere has its poles
 * on its local Y axis and longitude 0 of an equirectangular texture on +X,
 * 90 degrees west on +Z. Earth-fixed axes have the pole on Z and 90 degrees
 * east on Y.
 */
export const SPHERE_TO_EARTH_FIXED = new THREE.Matrix4().set(
  1, 0, 0, 0,
  0, 0, -1, 0,
  0, 1, 0, 0,
  0, 0, 0, 1,
);

/** Points of the osculating two-body orbit through a state [km, km/s], in the frame of the state [km]. */
export function orbitPoints(state: ArrayLike<number>, mu: number, count = 256): THREE.Vector3[] {
  const r = new THREE.Vector3(state[0], state[1], state[2]);
  const v = new THREE.Vector3(state[3], state[4], state[5]);
  const h = new THREE.Vector3().crossVectors(r, v);
  const rNorm = r.length();
  const eVec = new THREE.Vector3().crossVectors(v, h).divideScalar(mu).sub(r.clone().divideScalar(rNorm));
  const e = eVec.length();
  const p = h.lengthSq() / mu;
  // perifocal basis: toward periapsis (or the current position for a circle), and 90 degrees ahead
  const pHat = e > 1e-7 ? eVec.clone().normalize() : r.clone().normalize();
  const wHat = h.clone().normalize();
  const qHat = new THREE.Vector3().crossVectors(wHat, pHat);
  const points: THREE.Vector3[] = [];
  for (let i = 0; i <= count; i++) {
    const nu = (2 * Math.PI * i) / count;
    const radius = p / (1 + e * Math.cos(nu));
    points.push(pHat.clone().multiplyScalar(radius * Math.cos(nu)).addScaledVector(qHat, radius * Math.sin(nu)));
  }
  return points;
}

/** Inertial position [km] of the deputy from the chief state and its LVLH position [m]. */
export function deputyInertial(chief: ArrayLike<number>, relative: ArrayLike<number>, out = new THREE.Vector3()): THREE.Vector3 {
  const [x, y, z] = lvlhAxes(chief);
  out.set(chief[0], chief[1], chief[2]);
  out.addScaledVector(x, relative[0] * 1e-3).addScaledVector(y, relative[1] * 1e-3).addScaledVector(z, relative[2] * 1e-3);
  return out;
}
