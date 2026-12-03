// The label of a frame of the pose camera: the true pose of the chief in
// the camera frame and the pixels of its keypoints, computed from a replay
// as ios_mission_planner.gnc.pose computes them in the simulation.

import * as THREE from 'three';
import type { ReplayHeader } from './format';

export interface CameraLabel {
  /** Rotation from the chief body to the camera frame, row-major. */
  rotation: number[][];
  /** Center of the chief in the camera frame [m]. */
  translation: number[];
  /** Pixels (u, v) of each keypoint, or null when behind the camera. */
  keypoints: (number[] | null)[];
}

function rotation(q: ArrayLike<number>): THREE.Matrix3 {
  return new THREE.Matrix3().setFromMatrix4(new THREE.Matrix4().makeRotationFromQuaternion(
    new THREE.Quaternion(q[0], q[1], q[2], q[3])));
}

/**
 * @param deputy attitude of the deputy, body to LVLH (x, y, z, w)
 * @param chief attitude of the chief, body to LVLH (x, y, z, w); identity for a cooperative chief
 * @param position position of the deputy relative to the chief, LVLH [m]
 */
export function cameraLabel(header: ReplayHeader, deputy: ArrayLike<number>, chief: ArrayLike<number> | null,
  position: ArrayLike<number>): CameraLabel | null {
  const pose = header.geometry?.pose_camera;
  if (!pose) return null;
  const deputyT = rotation(deputy).transpose();
  const chiefRotation = chief ? rotation(chief) : new THREE.Matrix3();
  const b = pose.body_to_camera;
  const bodyToCamera = new THREE.Matrix3().set(b[0][0], b[0][1], b[0][2], b[1][0], b[1][1], b[1][2], b[2][0], b[2][1], b[2][2]);
  const chiefToCamera = bodyToCamera.clone().multiply(deputyT).multiply(chiefRotation);
  const translation = new THREE.Vector3(-position[0], -position[1], -position[2]).applyMatrix3(deputyT)
    .sub(new THREE.Vector3(pose.position_body[0], pose.position_body[1], pose.position_body[2]))
    .applyMatrix3(bodyToCamera);
  const keypoints = (header.geometry?.keypoints ?? []).map((p) => {
    const c = new THREE.Vector3(p[0], p[1], p[2]).applyMatrix3(chiefToCamera).add(translation);
    return c.z > 0 ? [pose.focal * c.x / c.z + pose.width / 2, pose.focal * c.y / c.z + pose.height / 2] : null;
  });
  const e = chiefToCamera.elements; // column-major
  return {
    rotation: [0, 1, 2].map((r) => [0, 1, 2].map((c) => e[c * 3 + r])),
    translation: translation.toArray(),
    keypoints,
  };
}
