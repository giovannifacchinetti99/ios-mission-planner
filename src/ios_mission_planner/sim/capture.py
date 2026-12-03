"""
What happens after the docking ports touch: capture, attenuation,
retraction.

The docking mechanism of the deputy carries a capture ring on a compliant
platform, the soft-capture system. At first contact the ring meets the
port of the chief and the motion of the deputy compresses the platform.
Guide petals push the ring toward the axis of the port and turn it into
alignment. If the compression reaches the stroke at which the latches
engage, while the lateral offset and the angle are within the capture
envelope, the ring is latched to the chief: the two spacecraft are now
joined through the platform, whose springs and dampers absorb their
relative motion. Once the motion has settled the platform retracts,
pulling the deputy in until the structural interfaces of the two ports
meet: the hard dock. If the latches do not engage, the compressed
platform pushes the deputy back and it rebounds.

Both spacecraft are free rigid bodies, joined only by the force and
torque of the interface, which act on each with opposite signs at the
same point; linear and angular momentum are therefore conserved exactly,
and the tests check it. The orbital motion is neglected over the minute
the capture takes: the LVLH frame at contact is taken as inertial, which
over 60 s changes the relative accelerations by less than a thousandth.

The interface is a linear spring-damper in the axial, lateral and angular
directions; before latching it pushes only (contact), after latching it
pulls as well. The parameters are representative of a small androgynous
mechanism; a real study takes them from the interface definition of its
mechanism.

Author: Giovanni Facchinetti, 2026
Reference: Fehse, Automated Rendezvous and Docking of Spacecraft,
chapter 8; International Docking System Standard, Interface Definition
Document
"""

from dataclasses import dataclass, field

import numpy as np

# phases of the capture, as recorded
CONTACT, ATTENUATION, RETRACTION, HARD_DOCKED, REBOUND = 0, 1, 2, 3, 4
PHASE_NAMES = {CONTACT: "contact", ATTENUATION: "attenuation", RETRACTION: "retraction",
               HARD_DOCKED: "hard docked", REBOUND: "rebound"}


def _quat_to_matrix(q):
    """Active rotation (body to frame) of a scalar-first unit quaternion."""

    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def _matrix_to_quat(m):
    trace = np.trace(m)
    if trace > 0:
        s = 2.0 * np.sqrt(1.0 + trace)
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def _quat_rate(q, w_body):
    w0, x, y, z = q
    wx, wy, wz = w_body
    return 0.5 * np.array([
        -x * wx - y * wy - z * wz,
        w0 * wx + y * wz - z * wy,
        w0 * wy + z * wx - x * wz,
        w0 * wz + x * wy - y * wx,
    ])


@dataclass
class CaptureBody:
    """Mass properties and docking port of one spacecraft, in its body axes."""

    mass: float
    inertia: np.ndarray
    port_position: np.ndarray
    port_axis: np.ndarray


@dataclass
class CaptureResult:
    """
    Time histories and outcome of a capture.

    Attributes
    ----------
    t : numpy.ndarray
        Time since first contact [s].
    phase : numpy.ndarray of int
        CONTACT, ATTENUATION, RETRACTION, HARD_DOCKED or REBOUND.
    deputy_position, deputy_velocity : numpy.ndarray, shape (n, 3)
        Center of mass of the deputy relative to that of the chief, in
        the axes of the LVLH frame at contact [m, m/s].
    deputy_rotation : numpy.ndarray, shape (n, 3, 3)
        Attitude of the deputy relative to the chief: from the deputy
        body to the axes of the LVLH frame, as seen by the chief, which
        keeps its attitude at contact as reference.
    stroke : numpy.ndarray
        Compression of the soft-capture platform [m]: positive when the
        ports overlap.
    force, torque : numpy.ndarray
        Magnitude of the interface force [N] and torque [N m].
    outcome : str
        "hard docked", "captured" (latched, not yet retracted at the end),
        or "rebound".
    latch_time, settle_time, hard_dock_time : float or None
    peak_force, peak_torque, max_stroke : float
    energy : numpy.ndarray
        Mechanical energy of the relative motion: kinetic energy about
        the common center of mass plus the energy in the springs of the
        interface [J].

    Author: Giovanni Facchinetti, 2026
    """

    t: np.ndarray
    phase: np.ndarray
    deputy_position: np.ndarray
    deputy_velocity: np.ndarray
    deputy_rotation: np.ndarray
    stroke: np.ndarray
    force: np.ndarray
    torque: np.ndarray
    energy: np.ndarray
    outcome: str
    latch_time: float = None
    settle_time: float = None
    hard_dock_time: float = None
    peak_force: float = 0.0
    peak_torque: float = 0.0
    max_stroke: float = 0.0
    momentum_error: float = 0.0
    angular_momentum_error: float = 0.0
    notes: list = field(default_factory=list)

    @property
    def captured(self):
        return self.outcome in ("hard docked", "captured")

    def summary(self):
        return {
            "outcome": self.outcome, "captured": self.captured,
            "latch_time": self.latch_time, "settle_time": self.settle_time, "hard_dock_time": self.hard_dock_time,
            "peak_force": float(self.peak_force), "peak_torque": float(self.peak_torque),
            "max_stroke": float(self.max_stroke), "duration": float(self.t[-1]),
        }


class _Interface:
    """Force and torque of the docking interface, and its state machine."""

    def __init__(self, config):
        self.c = config
        self.latched = False
        self.rest = 0.0

    def potential(self, s, lateral, misalignment):
        """Energy stored in the springs of the interface [J]."""

        c = self.c
        if not self.latched and s <= 0.0:
            return 0.0
        return 0.5 * (c.axial_stiffness * (s - self.rest) ** 2 + c.lateral_stiffness * lateral @ lateral
                      + c.angular_stiffness * misalignment @ misalignment)

    def loads(self, s, s_dot, lateral, lateral_velocity, misalignment, relative_rate, axis):
        c = self.c
        if not self.latched and s <= 0.0:
            return np.zeros(3), np.zeros(3)
        axial = c.axial_stiffness * (s - self.rest) + c.axial_damping * s_dot
        if not self.latched:
            axial = max(axial, 0.0)              # a contact only pushes
        force = axial * axis - c.lateral_stiffness * lateral - c.lateral_damping * lateral_velocity
        torque = c.angular_stiffness * misalignment - c.angular_damping * relative_rate
        return force, torque


def simulate_capture(config, deputy, chief, position, velocity, deputy_rotation, deputy_rate,
                     chief_rotation, chief_rate=(0.0, 0.0, 0.0)):
    """
    Capture after first contact.

    Parameters
    ----------
    config : ios_mission_planner.sim.config.CaptureConfig
    deputy, chief : CaptureBody
    position, velocity : array_like, shape (3,)
        Center of mass of the deputy relative to that of the chief, LVLH
        axes, at first contact [m, m/s].
    deputy_rotation, chief_rotation : array_like, shape (3, 3)
        Rotation from the body axes of each spacecraft to the LVLH axes.
    deputy_rate, chief_rate : array_like, shape (3,)
        Angular velocity of each with respect to the LVLH frame, in its
        own body axes [rad/s].

    Returns
    -------
    CaptureResult

    Author: Giovanni Facchinetti, 2026
    """

    c = config
    md, mc = float(deputy.mass), float(chief.mass)
    Id, Ic = np.asarray(deputy.inertia, dtype=float), np.asarray(chief.inertia, dtype=float)
    pd, pc = np.asarray(deputy.port_position, dtype=float), np.asarray(chief.port_position, dtype=float)
    ad_body = np.asarray(deputy.port_axis, dtype=float) / np.linalg.norm(deputy.port_axis)
    ac_body = np.asarray(chief.port_axis, dtype=float) / np.linalg.norm(chief.port_axis)

    # state: r_d, v_d, r_c, v_c, q_d, w_d, q_c, w_c (frame of the LVLH axes at contact, origin at
    # the center of mass of the chief at contact)
    y = np.concatenate([
        np.asarray(position, dtype=float), np.asarray(velocity, dtype=float), np.zeros(3), np.zeros(3),
        _matrix_to_quat(np.asarray(deputy_rotation, dtype=float)), np.asarray(deputy_rate, dtype=float),
        _matrix_to_quat(np.asarray(chief_rotation, dtype=float)), np.asarray(chief_rate, dtype=float),
    ])
    interface = _Interface(c)
    capture_angle = np.deg2rad(c.capture_angle_deg)

    def geometry(state):
        rd, vd, rc, vc = state[0:3], state[3:6], state[6:9], state[9:12]
        Rd, Rc = _quat_to_matrix(state[12:16]), _quat_to_matrix(state[19:23])
        wd, wc = Rd @ state[16:19], Rc @ state[23:26]
        Pd, Pc = rd + Rd @ pd, rc + Rc @ pc
        a_d, a_c = Rd @ ad_body, Rc @ ac_body
        delta = Pd - Pc
        d = delta @ a_c
        lateral = delta - d * a_c
        v_rel = (vd + np.cross(wd, Pd - rd)) - (vc + np.cross(wc, Pc - rc))
        s_dot = -(v_rel @ a_c)
        lateral_velocity = v_rel - (v_rel @ a_c) * a_c
        misalignment = np.cross(a_d, -a_c)
        return rd, rc, Rd, Rc, wd, wc, Pd, Pc, a_c, -d, s_dot, lateral, lateral_velocity, misalignment, wd - wc, v_rel

    def rhs(state, shape=None):
        shape = geometry(state) if shape is None else shape
        (rd, rc, Rd, Rc, wd, wc, Pd, Pc, a_c, s, s_dot, lateral, lateral_velocity, misalignment, w_rel,
         _) = shape
        force, torque = interface.loads(s, s_dot, lateral, lateral_velocity, misalignment, w_rel, a_c)
        middle = 0.5 * (Pd + Pc)
        torque_d = np.cross(middle - rd, force) + torque
        torque_c = np.cross(middle - rc, -force) - torque
        wd_body, wc_body = state[16:19], state[23:26]
        dw_d = (Rd.T @ torque_d - np.cross(wd_body, Id * wd_body)) / Id
        dw_c = (Rc.T @ torque_c - np.cross(wc_body, Ic * wc_body)) / Ic
        return np.concatenate([
            state[3:6], force / md, state[9:12], -force / mc,
            _quat_rate(state[12:16], wd_body), dw_d, _quat_rate(state[19:23], wc_body), dw_c,
        ]), force, torque

    def momenta(state):
        rd, vd, rc, vc = state[0:3], state[3:6], state[6:9], state[9:12]
        Rd, Rc = _quat_to_matrix(state[12:16]), _quat_to_matrix(state[19:23])
        linear = md * vd + mc * vc
        angular = md * np.cross(rd, vd) + mc * np.cross(rc, vc) + Rd @ (Id * state[16:19]) + Rc @ (Ic * state[23:26])
        return linear, angular

    def relative_energy(state):
        vd, vc = state[3:6], state[9:12]
        total = 0.5 * md * vd @ vd + 0.5 * mc * vc @ vc + 0.5 * state[16:19] @ (Id * state[16:19]) \
            + 0.5 * state[23:26] @ (Ic * state[23:26])
        center = (md * vd + mc * vc) / (md + mc)
        return total - 0.5 * (md + mc) * center @ center

    linear0, angular0 = momenta(y)
    dt = float(c.step)
    record_every = max(1, int(round(c.sample / dt)))
    records = {key: [] for key in ("t", "phase", "position", "velocity", "rotation", "stroke", "force", "torque", "energy")}
    phase = CONTACT
    latch_time = settle_time = hard_dock_time = None
    contact_seen = False
    outcome = None
    end_time = None
    t = 0.0
    step = 0
    peak_force = peak_torque = max_stroke = 0.0
    momentum_error = angular_error = 0.0

    while True:
        shape = geometry(y)
        (rd, rc, Rd, Rc, wd, wc, Pd, Pc, a_c, s, s_dot, lateral, lateral_velocity, misalignment, w_rel,
         v_rel) = shape
        k1, force, torque = rhs(y, shape)
        peak_force = max(peak_force, float(np.linalg.norm(force)))
        peak_torque = max(peak_torque, float(np.linalg.norm(torque)))
        max_stroke = max(max_stroke, float(s))
        contact_seen = contact_seen or s > 0.0
        latched_before, rest_before = interface.latched, interface.rest

        # the state machine of the mechanism
        if phase == CONTACT:
            angle = np.arcsin(min(np.linalg.norm(misalignment), 1.0))
            if s >= c.latch_stroke and np.linalg.norm(lateral) <= c.capture_radius and angle <= capture_angle:
                interface.latched = True
                phase = ATTENUATION
                latch_time = t
            elif contact_seen and s < -c.rebound_distance and s_dot < 0.0:
                phase, outcome = REBOUND, "rebound"
        elif phase == ATTENUATION:
            if (np.linalg.norm(v_rel) < c.settle_speed and np.linalg.norm(w_rel) < np.deg2rad(c.settle_rate_deg_s)
                    and t - latch_time > 1.0):
                phase = RETRACTION
                settle_time = t
        elif phase == RETRACTION:
            interface.rest = min(c.max_stroke, (t - settle_time) * c.retraction_speed)
            if (interface.rest >= c.max_stroke and abs(s - c.max_stroke) < 0.002
                    and np.linalg.norm(v_rel) < c.settle_speed):
                phase, outcome = HARD_DOCKED, "hard docked"
                hard_dock_time = t

        if step % record_every == 0 or (outcome is not None and end_time is None):
            # relative pose, in the axes the chief had at contact
            reference = Rc @ np.asarray(chief_rotation, dtype=float).T
            records["t"].append(t)
            records["phase"].append(phase)
            records["position"].append(reference.T @ (rd - rc))
            records["velocity"].append(reference.T @ (y[3:6] - y[9:12]))
            records["rotation"].append(reference.T @ Rd)
            records["stroke"].append(s)
            records["force"].append(np.linalg.norm(force))
            records["torque"].append(np.linalg.norm(torque))
            records["energy"].append(relative_energy(y) + interface.potential(s, lateral, misalignment))
            linear, angular = momenta(y)
            momentum_error = max(momentum_error, float(np.linalg.norm(linear - linear0)))
            angular_error = max(angular_error, float(np.linalg.norm(angular - angular0)))

        if outcome is not None:
            # a little more after the end, to see the deputy settle or fly away
            if end_time is None:
                end_time = t + (3.0 if outcome == "rebound" else 1.0)
            if t >= end_time:
                break
        if t >= c.max_duration:
            outcome = outcome or ("captured" if interface.latched else "no capture")
            break

        # fourth-order Runge-Kutta over one step; the state machine above may
        # have changed the interface, so the first slope is evaluated again
        if interface.latched != latched_before or interface.rest != rest_before:
            k1, _, _ = rhs(y)
        k2, _, _ = rhs(y + 0.5 * dt * k1)
        k3, _, _ = rhs(y + 0.5 * dt * k2)
        k4, _, _ = rhs(y + dt * k3)
        y = y + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        y[12:16] /= np.linalg.norm(y[12:16])
        y[19:23] /= np.linalg.norm(y[19:23])
        t += dt
        step += 1

    return CaptureResult(
        t=np.array(records["t"]), phase=np.array(records["phase"], dtype=int),
        deputy_position=np.array(records["position"]), deputy_velocity=np.array(records["velocity"]),
        deputy_rotation=np.array(records["rotation"]), stroke=np.array(records["stroke"]),
        force=np.array(records["force"]), torque=np.array(records["torque"]), energy=np.array(records["energy"]),
        outcome=outcome, latch_time=latch_time, settle_time=settle_time, hard_dock_time=hard_dock_time,
        peak_force=peak_force, peak_torque=peak_torque, max_stroke=max_stroke,
        momentum_error=momentum_error, angular_momentum_error=angular_error,
    )
