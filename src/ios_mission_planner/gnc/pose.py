"""
Pose of the chief from a camera: the measurement that makes a docking with
a tumbling, non-cooperative target possible.

A tumbling target carries no cooperative marker that stays in view; what a
camera sees is the target itself. The camera of the deputy observes a set
of recognizable points of the chief (the corners of its body and of its
solar wings, the rim of its docking port, its docking target), whose
positions on the chief are known from its design. From the pixels of six
or more of them, the perspective-n-point problem gives the pose of the
chief in the camera frame: its attitude and the position of its center of
mass. This is the measurement chain of ios-pose-estimation, where a
keypoint detector finds the points in real images; here the points are
projected from the true geometry, with the pixel noise and the losses of a
detector, so that the closed loop sees the accuracy such a chain delivers.

The pinhole camera has no distortion. A point is seen when it is in front
of the camera, inside the image, and not hidden by the body of the chief.

Author: Giovanni Facchinetti, 2026
Reference: Hartley, Zisserman, Multiple View Geometry in Computer Vision;
Sharma, D'Amico, "Pose Estimation for Non-Cooperative Rendezvous Using
Neural Networks," AAS 19-350, 2019
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class PinholeCamera:
    """
    A pinhole camera: focal length and principal point in pixels, image
    size, and its mounting on the deputy.

    The camera frame has z along the boresight, x to the right of the
    image and y down; with the boresight along body x and the up direction
    of the image along body z, image right is body -y.

    Author: Giovanni Facchinetti, 2026
    """

    focal: float
    width: int
    height: int
    position_body: np.ndarray
    body_to_camera: np.ndarray

    @classmethod
    def from_sensor(cls, position_body, boresight_body, up_body, half_angle, size=1024):
        forward = np.asarray(boresight_body, dtype=float)
        forward = forward / np.linalg.norm(forward)
        up = np.asarray(up_body, dtype=float)
        up = up - (up @ forward) * forward
        up = up / np.linalg.norm(up)
        right = np.cross(forward, up)
        focal = 0.5 * size / np.tan(half_angle)
        return cls(focal, size, size, np.asarray(position_body, dtype=float), np.array([right, -up, forward]))

    def project(self, points_camera):
        """Pixels (u, v) of points given in the camera frame."""

        p = np.atleast_2d(points_camera)
        return np.column_stack([self.focal * p[:, 0] / p[:, 2] + 0.5 * self.width,
                                self.focal * p[:, 1] / p[:, 2] + 0.5 * self.height])

    def normalized(self, pixels):
        """Normalized image coordinates (x / z, y / z) of pixels."""

        pixels = np.atleast_2d(pixels)
        return (pixels - [0.5 * self.width, 0.5 * self.height]) / self.focal


def chief_keypoints(shape, port_position, port_axis, target_position):
    """
    The recognizable points of the chief, in its body axes [m]: the eight
    corners of the body, four points on the rim of the docking port, the
    docking target, and the outer corners of the two wings.

    Author: Giovanni Facchinetti, 2026
    """

    half = 0.5 * np.asarray(shape.body_size, dtype=float)
    corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * half
    axis = np.asarray(port_axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    helper = np.array([0.0, 0.0, 1.0]) if abs(axis[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    side = np.cross(axis, helper)
    side /= np.linalg.norm(side)
    other = np.cross(axis, side)
    rim = np.array([np.asarray(port_position, dtype=float) + 0.24 * d for d in (side, -side, other, -other)])

    wing_axis = np.asarray(shape.wing_axis, dtype=float) / np.linalg.norm(shape.wing_axis)
    normal = np.asarray(shape.wing_normal, dtype=float) / np.linalg.norm(shape.wing_normal)
    across = np.cross(normal, wing_axis)
    root = 0.5 * np.abs(wing_axis) @ np.asarray(shape.body_size, dtype=float) + shape.wing_gap
    tips = []
    for s in (1.0, -1.0):
        for w in (0.5, -0.5):
            tips.append(s * wing_axis * (root + shape.wing_length) + w * shape.wing_width * across)
    return np.vstack([corners, rim, np.asarray(target_position, dtype=float)[None, :], np.array(tips)])


def visible_points(camera_in_chief, points, half_size, margin=1e-3):
    """
    Which points are not hidden by the body box of the chief, seen from a
    camera at camera_in_chief (both in chief body axes): the segment from
    the camera to a point must not cross the box, shrunk by a margin so
    that points on its surface are not hidden by themselves.
    """

    origin = np.asarray(camera_in_chief, dtype=float)
    half = np.asarray(half_size, dtype=float) - margin
    seen = np.ones(len(points), dtype=bool)
    for i, point in enumerate(points):
        direction = point - origin
        t_low, t_high = 0.0, 1.0
        for k in range(3):
            if abs(direction[k]) < 1e-12:
                if abs(origin[k]) > half[k]:
                    t_low, t_high = 1.0, 0.0
                    break
                continue
            t1 = (-half[k] - origin[k]) / direction[k]
            t2 = (half[k] - origin[k]) / direction[k]
            t_low = max(t_low, min(t1, t2))
            t_high = min(t_high, max(t1, t2))
        if t_low < t_high and t_low < 1.0 - 1e-9:
            seen[i] = False
    return seen


def _rotation_vector_to_matrix(v):
    """Active rotation matrix of a rotation vector (Rodrigues)."""

    angle = np.linalg.norm(v)
    if angle < 1e-12:
        k = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
        return np.eye(3) + k
    axis = v / angle
    k = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * k @ k


def _nearest_rotation(m):
    u, _, vt = np.linalg.svd(m)
    return u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt


def dlt_pose(points, normalized):
    """
    Linear pose by the direct linear transformation, from six or more
    non-coplanar points: rotation from the body of the points to the
    camera, and translation.

    Author: Giovanni Facchinetti, 2026
    Reference: Hartley, Zisserman, Multiple View Geometry in Computer
    Vision, chapter 7
    """

    points = np.asarray(points, dtype=float)
    x, y = normalized[:, 0], normalized[:, 1]
    n = len(points)
    center = points.mean(axis=0)
    scale = np.sqrt(3.0) / np.mean(np.linalg.norm(points - center, axis=1))
    scaled = (points - center) * scale
    homogeneous = np.column_stack([scaled, np.ones(n)])
    a = np.zeros((2 * n, 12))
    a[0::2, 0:4] = homogeneous
    a[0::2, 8:12] = -x[:, None] * homogeneous
    a[1::2, 4:8] = homogeneous
    a[1::2, 8:12] = -y[:, None] * homogeneous
    p = np.linalg.svd(a)[2][-1].reshape(3, 4)
    m = p[:, :3] * scale
    t = p[:, 3] - m @ center
    norm = np.cbrt(np.linalg.det(m))
    m, t = m / norm, t / norm
    if np.median(points @ m[2] + t[2]) < 0:
        m, t = -m, -t
    rotation = _nearest_rotation(m)
    b = np.zeros((2 * n, 3))
    rhs = np.zeros(2 * n)
    rotated = points @ rotation.T
    b[0::2] = [1.0, 0.0, 0.0] - np.outer(x, [0.0, 0.0, 1.0])
    b[1::2] = [0.0, 1.0, 0.0] - np.outer(y, [0.0, 0.0, 1.0])
    rhs[0::2] = x * rotated[:, 2] - rotated[:, 0]
    rhs[1::2] = y * rotated[:, 2] - rotated[:, 1]
    return rotation, np.linalg.lstsq(b, rhs, rcond=None)[0]


@dataclass
class PoseSolution:
    """
    Pose of the chief in the camera frame, with the covariance of its
    errors: a small rotation of the chief expressed in the camera frame,
    then the translation (6 x 6, rad and m).
    """

    rotation: np.ndarray
    translation: np.ndarray
    covariance: np.ndarray
    rms_pixels: float
    points_used: int


def solve_pnp(camera, points, pixels, pixel_std, iterations=30):
    """
    Pose from pixels: linear estimate, then Gauss-Newton with
    Levenberg-Marquardt damping on the reprojection error, and the
    covariance pixel_std^2 (J'J)^-1 of the result.

    Author: Giovanni Facchinetti, 2026
    Reference: Hartley, Zisserman, Multiple View Geometry in Computer
    Vision, appendix 6
    """

    points = np.asarray(points, dtype=float)
    observed = np.asarray(pixels, dtype=float).ravel()
    rotation, translation = dlt_pose(points, camera.normalized(pixels))

    def project(r, t):
        return camera.project(points @ r.T + t).ravel()

    def jacobian(r, t):
        base = project(r, t)
        jac = np.zeros((base.size, 6))
        for k in range(6):
            delta = np.zeros(6)
            delta[k] = 1e-7
            moved = project(_rotation_vector_to_matrix(delta[:3]) @ r, t + delta[3:])
            jac[:, k] = (moved - base) / 1e-7
        return jac

    residual = observed - project(rotation, translation)
    cost = residual @ residual
    damping = 1e-3
    for _ in range(iterations):
        jac = jacobian(rotation, translation)
        normal = jac.T @ jac
        step = np.linalg.solve(normal + damping * np.diag(np.diag(normal) + 1e-12), jac.T @ residual)
        candidate_r = _rotation_vector_to_matrix(step[:3]) @ rotation
        candidate_t = translation + step[3:]
        candidate = observed - project(candidate_r, candidate_t)
        new_cost = candidate @ candidate
        if new_cost < cost:
            improvement = cost - new_cost
            rotation, translation, residual, cost = candidate_r, candidate_t, candidate, new_cost
            damping = max(damping / 10.0, 1e-12)
            if improvement < 1e-12 * max(cost, 1e-12) or np.abs(step).max() < 1e-12:
                break
        else:
            damping *= 10.0
            if damping > 1e10:
                break

    jac = jacobian(rotation, translation)
    covariance = pixel_std**2 * np.linalg.inv(jac.T @ jac)
    return PoseSolution(rotation, translation, covariance, float(np.sqrt(cost / len(points))), len(points))


class PoseCamera:
    """
    The camera chain of the deputy: projection of the keypoints of the
    chief, losses and noise of the detection, and the perspective-n-point
    solution.

    Parameters
    ----------
    camera : PinholeCamera
    keypoints : numpy.ndarray, shape (k, 3)
        Points of the chief, body axes [m].
    half_size : array_like, shape (3,)
        Half the edges of the body box of the chief, for the occlusion.
    pixel_std : float
        Error of a detected keypoint, per coordinate [px].
    dropout : float
        Probability that a visible keypoint is not detected.
    max_range : float
        Beyond this distance the keypoints are too small to detect [m].
    min_points : int

    Author: Giovanni Facchinetti, 2026
    """

    def __init__(self, camera, keypoints, half_size, pixel_std=1.0, dropout=0.05, max_range=40.0, min_points=6):
        self.camera = camera
        self.keypoints = np.asarray(keypoints, dtype=float)
        self.half_size = np.asarray(half_size, dtype=float)
        self.pixel_std = pixel_std
        self.dropout = dropout
        self.max_range = max_range
        self.min_points = min_points

    def observe(self, chief_to_camera, chief_in_camera, rng):
        """
        Detected keypoints for a true pose of the chief in the camera
        frame.

        Returns
        -------
        indices : numpy.ndarray of int
            Keypoints detected.
        pixels : numpy.ndarray, shape (m, 2)
        """

        points_camera = self.keypoints @ chief_to_camera.T + chief_in_camera
        camera_in_chief = chief_to_camera.T @ (-np.asarray(chief_in_camera))
        pixels = self.camera.project(points_camera)
        seen = (
            (points_camera[:, 2] > 0.2)
            & (pixels[:, 0] >= 0) & (pixels[:, 0] < self.camera.width)
            & (pixels[:, 1] >= 0) & (pixels[:, 1] < self.camera.height)
            & visible_points(camera_in_chief, self.keypoints, self.half_size)
            & (rng.random(len(self.keypoints)) >= self.dropout)
        )
        indices = np.flatnonzero(seen)
        return indices, pixels[indices] + self.pixel_std * rng.standard_normal((len(indices), 2))

    def measure(self, chief_to_camera, chief_in_camera, rng):
        """
        Pose measurement for a true pose, or None if the chief is out of
        range or too few keypoints are detected.

        Returns
        -------
        PoseSolution or None, and the detected keypoints (indices, pixels).
        """

        if np.linalg.norm(chief_in_camera) > self.max_range:
            return None, (np.zeros(0, dtype=int), np.zeros((0, 2)))
        indices, pixels = self.observe(chief_to_camera, chief_in_camera, rng)
        if len(indices) < self.min_points:
            return None, (indices, pixels)
        try:
            solution = solve_pnp(self.camera, self.keypoints[indices], pixels, self.pixel_std)
        except (np.linalg.LinAlgError, ValueError):
            return None, (indices, pixels)
        # a pose that does not explain the pixels to within their noise is a
        # wrong solution (a local minimum, a mirrored pose): drop it
        if solution.rms_pixels > 4.0 * self.pixel_std or solution.translation[2] <= 0.0:
            return None, (indices, pixels)
        return solution, (indices, pixels)
