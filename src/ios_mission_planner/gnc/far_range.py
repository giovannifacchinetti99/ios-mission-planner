"""
Far-range guidance: from a lower orbit tens of kilometres behind the chief
to the first hold point S1, before the relative sensor can see the chief.

The deputy drifts on its lower, faster orbit toward the chief (phasing).
Every minute the guidance solves Lambert's problem from the estimated
state of the deputy to S1 for a transfer of fixed duration, and starts the
transfer (homing) at the departure time that costs the least velocity
change: the minimum of the cost over the drift. During the transfer,
mid-course corrections retarget S1 from the latest estimate; at arrival a
braking burn stops the deputy in the frame of the chief, and the approach
continues from the hold at S1.

Everything is computed in the inertial frame with the two-body solutions
of dynamics.orbital.lambert, from the navigation estimate of the relative
state and the orbit of the chief, which is known on board. The truth
model adds J2 and drag, which the guidance ignores; the corrections and
the hold at S1 absorb what they cause.

Author: Giovanni Facchinetti, 2026
Reference: Fehse, Automated Rendezvous and Docking of Spacecraft,
chapter 2
"""

import numpy as np

from ios_mission_planner.dynamics.orbital.lambert import kepler_propagate, lambert


def lvlh_frame(chief_state):
    """Rotation from inertial to LVLH axes and the rate of the frame, from a chief state [km, km/s]."""

    r, v = np.asarray(chief_state[:3], dtype=float), np.asarray(chief_state[3:], dtype=float)
    h = np.cross(r, v)
    r_hat, h_hat = r / np.linalg.norm(r), h / np.linalg.norm(h)
    return np.array([r_hat, np.cross(h_hat, r_hat), h_hat]), np.linalg.norm(h) / (r @ r)


def relative_to_inertial(chief_state, relative):
    """Inertial state [km, km/s] of a point given by its LVLH state relative to the chief [m, m/s]."""

    rotation, rate = lvlh_frame(chief_state)
    position = np.asarray(relative[:3], dtype=float)
    velocity = np.asarray(relative[3:], dtype=float) + np.cross([0.0, 0.0, rate], position)
    return np.concatenate([chief_state[:3] + rotation.T @ position * 1e-3,
                           chief_state[3:] + rotation.T @ velocity * 1e-3])


def inertial_to_relative(chief_state, state):
    """LVLH state relative to the chief [m, m/s] of an inertial state [km, km/s]."""

    rotation, rate = lvlh_frame(chief_state)
    position = rotation @ (np.asarray(state[:3]) - chief_state[:3]) * 1e3
    velocity = rotation @ (np.asarray(state[3:]) - chief_state[3:]) * 1e3 - np.cross([0.0, 0.0, rate], position)
    return np.concatenate([position, velocity])


class FarRangeGuidance:
    """
    Phasing, homing transfer and arrival at S1.

    Parameters
    ----------
    config : ios_mission_planner.sim.config.FarRangeConfig
    target : array_like, shape (3,)
        The hold point S1 in the LVLH frame of the chief [m].
    mu : float
        Gravitational parameter [km^3/s^2].
    max_acceleration : float
        Acceleration available on each body axis [m/s^2].
    dt : float
        Period of the updates [s].

    Author: Giovanni Facchinetti, 2026
    """

    def __init__(self, config, target, mu, max_acceleration, dt):
        self.config = config
        self.target = np.asarray(target, dtype=float)
        self.mu = mu
        self.max_acceleration = max_acceleration
        self.dt = dt
        self.stage = "phasing"
        self.events = []
        self.burn = None                 # remaining velocity change, inertial [m/s]
        self.arrival_time = None
        self.corrections = []
        self.braking = False
        self.done = False
        self.next_window = 0.0
        self.previous_cost = np.inf
        self.costs = []

    def plan(self, chief_state, estimate, time_of_flight):
        """
        Departure and arrival velocity changes [m/s], inertial, of the
        transfer from the estimated state to S1 in time_of_flight.
        """

        deputy = relative_to_inertial(chief_state, estimate)
        chief_r, chief_v = kepler_propagate(chief_state[:3], chief_state[3:], time_of_flight, self.mu)
        chief_at_arrival = np.concatenate([chief_r, chief_v])
        aim = relative_to_inertial(chief_at_arrival, np.concatenate([self.target, np.zeros(3)]))
        normal = np.cross(chief_state[:3], chief_state[3:])
        v1, v2 = lambert(deputy[:3], aim[:3], time_of_flight, self.mu, normal=normal)
        return (v1 - deputy[3:]) * 1e3, (aim[3:] - v2) * 1e3

    def _burn_command(self, rotation):
        remaining = np.linalg.norm(self.burn)
        if remaining < 5e-4:
            self.burn = None
            return np.zeros(3)
        return rotation @ (self.burn / remaining) * min(self.max_acceleration, remaining / self.dt)

    def update(self, t, chief_state, estimate, applied_acceleration):
        """
        Acceleration command in the LVLH frame [m/s^2] for one step.

        Parameters
        ----------
        t : float
        chief_state : array_like, shape (6,)
            Inertial state of the chief [km, km/s].
        estimate : array_like, shape (6,)
            Navigation estimate of the relative state [m, m/s].
        applied_acceleration : array_like, shape (3,)
            Acceleration commanded during the previous step, LVLH [m/s^2].
        """

        c = self.config
        chief_state = np.asarray(chief_state, dtype=float)
        estimate = np.asarray(estimate, dtype=float)
        rotation, _ = lvlh_frame(chief_state)
        if self.burn is not None:
            self.burn = self.burn - rotation.T @ np.asarray(applied_acceleration, dtype=float) * self.dt

        period = 2.0 * np.pi * np.sqrt(np.linalg.norm(chief_state[:3]) ** 3 / self.mu)
        time_of_flight = c.transfer_orbit_fraction * period

        if self.stage == "phasing":
            if t + 1e-9 >= self.next_window:
                self.next_window = t + c.window_step
                dv1, dv2 = self.plan(chief_state, estimate, time_of_flight)
                cost = np.linalg.norm(dv1) + np.linalg.norm(dv2)
                self.costs.append((t, cost))
                # the cost falls as the drift brings the deputy toward the
                # right phase, and rises past it: leave at the minimum
                if cost > self.previous_cost:
                    self.stage = "homing"
                    self.burn = dv1
                    self.arrival_time = t + time_of_flight
                    self.corrections = [t + f * time_of_flight for f in c.correction_fractions]
                    self.events.append((t, "homing", f"homing burn {np.linalg.norm(dv1):.2f} m/s, "
                                                     f"arrival burn {np.linalg.norm(dv2):.2f} m/s planned"))
                    return self._burn_command(rotation)
                self.previous_cost = cost
            return np.zeros(3)

        if self.stage == "homing":
            time_to_go = self.arrival_time - t
            speed = np.linalg.norm(estimate[3:])
            if self.braking:
                if speed <= c.arrival_speed_tolerance or t - self.brake_start > 900.0:
                    self.stage = "arrived"
                    self.done = True
                    self.events.append((t, "arrival", f"arrival at S1, {np.linalg.norm(estimate[:3] - self.target):.0f} m away"))
                    return np.zeros(3)
                return -estimate[3:] / speed * min(self.max_acceleration, speed / self.dt)
            if self.burn is None and time_to_go <= 0.5 * speed / self.max_acceleration + self.dt:
                self.braking = True
                self.brake_start = t
                self.events.append((t, "homing", f"arrival burn {speed:.2f} m/s"))
                return -estimate[3:] / speed * min(self.max_acceleration, speed / self.dt)
            if self.burn is None and self.corrections and t >= self.corrections[0]:
                self.corrections.pop(0)
                dv1, _ = self.plan(chief_state, estimate, time_to_go)
                if np.linalg.norm(dv1) > c.correction_threshold:
                    self.burn = dv1
                    self.events.append((t, "homing", f"correction burn {np.linalg.norm(dv1):.3f} m/s"))
            if self.burn is not None:
                return self._burn_command(rotation)
        return np.zeros(3)
