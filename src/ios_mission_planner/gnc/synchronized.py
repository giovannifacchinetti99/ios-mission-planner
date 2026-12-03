"""
Guidance for docking with a rotating chief: a reference that rides on its
port.

When the chief turns, its port moves on a circle and its axis sweeps
around. To dock, the deputy has to hold a point on the axis of the port,
turning with it, and then move along that axis while it turns, matching
the motion of the port as well as its position. The reference here is
that point: at a distance d along the axis of the port, from the position
of the center of mass of the deputy at contact, with d constant during
the hold and decreasing at the docking speed during the final approach.

Its future positions come from the estimated attitude and angular
velocity of the chief, propagated at constant rate over the horizon of
the predictive controller; the feedforward is the acceleration of the
reference less the natural acceleration of the Clohessy-Wiltshire model,
which for a point turning with the chief is mostly centripetal.

Author: Giovanni Facchinetti, 2026
Reference: Fehse, Automated Rendezvous and Docking of Spacecraft, 5.4;
Boyarko, Yakimenko, Romano, "Optimal Rendezvous Trajectories of a
Controlled Spacecraft and a Tumbling Object," Journal of Guidance,
Control, and Dynamics, 34(4), 2011
"""

import numpy as np

from ios_mission_planner.gnc.pose import _rotation_vector_to_matrix


class SynchronizedReference:
    """
    Parameters
    ----------
    port_position, port_axis : array_like, shape (3,)
        Port of the chief in its body axes [m].
    arm : array_like, shape (3,)
        Position of the port of the deputy from its center of mass when
        aligned with the port of the chief, in chief body axes [m].
    lateral : array_like, shape (3,)
        Second lateral direction of the port in chief body axes, along
        which the roll axis of the deputy is kept.
    distance : float
        Initial distance along the axis [m].
    end_distance : float
        Distance at which the motion stops [m].
    speed : float
        Rate at which the distance decreases [m/s]; zero for a hold.

    Author: Giovanni Facchinetti, 2026
    """

    def __init__(self, port_position, port_axis, arm, lateral, distance, end_distance=None, speed=0.0):
        self.port_position = np.asarray(port_position, dtype=float)
        axis = np.asarray(port_axis, dtype=float)
        self.axis = axis / np.linalg.norm(axis)
        self.arm = np.asarray(arm, dtype=float)
        self.lateral = np.asarray(lateral, dtype=float)
        self.distance = float(distance)
        self.end_distance = self.distance if end_distance is None else float(end_distance)
        self.speed = float(speed)
        self.rotation = np.eye(3)
        self.rate = np.zeros(3)

    def set_chief(self, rotation, rate):
        """Estimated rotation from the chief body to LVLH, and angular velocity (body) [rad/s]."""

        self.rotation = np.asarray(rotation, dtype=float)
        self.rate = np.asarray(rate, dtype=float)

    @property
    def arrived(self):
        return self.distance <= self.end_distance + 1e-9

    def advance(self, dt):
        self.distance = max(self.end_distance, self.distance - self.speed * dt)

    def _point(self, tau):
        rotation = self.rotation @ _rotation_vector_to_matrix(self.rate * tau)
        distance = max(self.end_distance, self.distance - self.speed * tau)
        return rotation @ (self.port_position - self.arm + distance * self.axis)

    def state(self, tau=0.0, epsilon=0.5):
        """Reference position and velocity in LVLH, tau seconds ahead [m, m/s]."""

        position = self._point(tau)
        velocity = (self._point(tau + epsilon) - self._point(tau - epsilon)) / (2.0 * epsilon)
        return np.concatenate([position, velocity])

    def directions(self, tau=0.0):
        """Axis of the port and its lateral direction, in LVLH."""

        rotation = self.rotation @ _rotation_vector_to_matrix(self.rate * tau)
        return rotation @ self.axis, rotation @ self.lateral

    def horizon(self, dt, steps, n, epsilon=0.5):
        """
        Reference states over the horizon and the feedforward that follows
        them, as GlideslopeReference.horizon.
        """

        reference = np.array([self.state(k * dt, epsilon) for k in range(steps + 1)])
        feedforward = np.empty((steps, 3))
        for k in range(steps):
            tau = k * dt
            acceleration = (self._point(tau + epsilon) - 2.0 * self._point(tau) + self._point(tau - epsilon)) / epsilon**2
            x, _, z = reference[k, :3]
            vx, vy, _ = reference[k, 3:]
            natural = np.array([3.0 * n**2 * x + 2.0 * n * vy, -2.0 * n * vx, -(n**2) * z])
            feedforward[k] = acceleration - natural
        return reference, feedforward
