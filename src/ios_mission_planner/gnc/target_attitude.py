"""
Attitude and angular velocity of a tumbling chief, estimated from the
attitude measurements of the pose camera.

The filter is a multiplicative extended Kalman filter, as the one of the
attitude chapters, with the angular velocity of the chief in its state
instead of a gyro bias: the chief has no gyro to lend. Its model is a
rotation at constant rate with respect to the LVLH frame, the angular
velocity following a random walk that stands for what the model leaves
out (the torque-free nutation of a body that does not spin about a
principal axis, the change of the LVLH frame itself, small torques).

State: the rotation R from the chief body to the LVLH frame, and the
angular velocity w of the chief with respect to LVLH in its body axes.
Error state: a small rotation of the body, d theta, and d w.

Author: Giovanni Facchinetti, 2026
Reference: Markley, Crassidis, Fundamentals of Spacecraft Attitude
Determination and Control, chapter 7
"""

import numpy as np

from ios_mission_planner.gnc.pose import _rotation_vector_to_matrix


def rotation_log(r):
    """Rotation vector of a rotation matrix."""

    cos_angle = np.clip(0.5 * (np.trace(r) - 1.0), -1.0, 1.0)
    angle = np.arccos(cos_angle)
    vector = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    if angle < 1e-8:
        return 0.5 * vector
    if np.pi - angle < 1e-6:
        # near half a turn: the axis is the column of R + I with the largest norm
        m = r + np.eye(3)
        axis = m[:, np.argmax(np.linalg.norm(m, axis=0))]
        return np.pi * axis / np.linalg.norm(axis)
    return angle / (2.0 * np.sin(angle)) * vector


class TargetAttitudeFilter:
    """
    Parameters
    ----------
    rate_walk_std : float
        Random walk of the angular velocity [rad/s/sqrt(s)].
    initial_rate_std : float
        Uncertainty of the angular velocity at the first measurement [rad/s].

    Author: Giovanni Facchinetti, 2026
    """

    def __init__(self, rate_walk_std=2e-5, initial_rate_std=np.deg2rad(2.0), gate=16.3):
        self.rate_walk_std = rate_walk_std
        self.initial_rate_std = initial_rate_std
        # normalized innovation squared beyond which a measurement is
        # rejected: the 99.9 % point of a chi-square with three degrees
        self.gate = gate
        self.rejections = 0
        self.rotation = None
        self.rate = np.zeros(3)
        self.covariance = None

    @property
    def initialized(self):
        return self.rotation is not None

    def predict(self, dt):
        if not self.initialized:
            return
        self.rotation = self.rotation @ _rotation_vector_to_matrix(self.rate * dt)
        w = self.rate
        skew = np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])
        f = np.eye(6)
        f[:3, :3] = np.eye(3) - skew * dt
        f[:3, 3:] = np.eye(3) * dt
        q = np.zeros((6, 6))
        q[3:, 3:] = np.eye(3) * self.rate_walk_std**2 * dt
        q[:3, :3] = np.eye(3) * self.rate_walk_std**2 * dt**3 / 3.0
        q[:3, 3:] = q[3:, :3] = np.eye(3) * self.rate_walk_std**2 * dt**2 / 2.0
        self.covariance = f @ self.covariance @ f.T + q

    def update(self, measured_rotation, rotation_covariance):
        """
        Correct with a measured rotation from the chief body to LVLH, whose
        error is a small rotation of the body with the given covariance
        (body axes) [rad^2].

        Returns
        -------
        bool
            Whether the measurement was used; one too far from the
            prediction is rejected, unless several in a row are, which
            means the estimate itself is wrong and starts again from the
            measurement.
        """

        measured_rotation = np.asarray(measured_rotation, dtype=float)
        if not self.initialized:
            self.rotation = measured_rotation.copy()
            self.rate = np.zeros(3)
            self.covariance = np.zeros((6, 6))
            self.covariance[:3, :3] = rotation_covariance
            self.covariance[3:, 3:] = np.eye(3) * self.initial_rate_std**2
            return True
        innovation = rotation_log(self.rotation.T @ measured_rotation)
        h = np.hstack([np.eye(3), np.zeros((3, 3))])
        s = h @ self.covariance @ h.T + rotation_covariance
        if innovation @ np.linalg.solve(s, innovation) > self.gate:
            self.rejections += 1
            if self.rejections >= 5:
                self.rotation = None
                return self.update(measured_rotation, rotation_covariance)
            return False
        self.rejections = 0
        gain = self.covariance @ h.T @ np.linalg.inv(s)
        correction = gain @ innovation
        self.rotation = self.rotation @ _rotation_vector_to_matrix(correction[:3])
        self.rate = self.rate + correction[3:]
        joseph = np.eye(6) - gain @ h
        self.covariance = joseph @ self.covariance @ joseph.T + gain @ rotation_covariance @ gain.T
        return True
