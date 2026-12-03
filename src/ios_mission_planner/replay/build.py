"""
From a simulation result to a replay: the time histories that the viewer
plays back, sampled, in the frames and conventions of the replay format,
and the header that describes the run and how to reproduce it.

Conventions of the replay, which the viewer relies on:

- positions and velocities relative to the chief are in its LVLH frame,
  x radial, y along-track, z along the orbit normal [m, m/s];
- an attitude is the active rotation from the body frame of a spacecraft
  to the LVLH frame, v_lvlh = R v_body, as a unit quaternion (x, y, z, w),
  the convention of 3D graphics libraries; successive quaternions are kept
  on the same hemisphere, so that interpolating between them takes the
  short way;
- the state of the chief is inertial (Earth-centered), in km and km/s,
  which with the sidereal angle in the header places the Earth;
- angles are in radians unless the name of the channel says otherwise.
"""

from datetime import datetime, timezone

import numpy as np

from ios_mission_planner.dynamics.orbital.frames import greenwich_mean_sidereal_time
from ios_mission_planner.gnc.mission_manager import PHASE_LABELS, Phase
from ios_mission_planner.illumination.sun import julian_date_from_datetime
from ios_mission_planner.replay.container import Channel, Replay
from ios_mission_planner.replay.provenance import provenance
from ios_mission_planner.gnc.pose import PinholeCamera, chief_keypoints
from ios_mission_planner.sim.plume import pairs_layout
from ios_mission_planner.sim.serialization import config_hash, config_to_dict

PHASE_COLORS = {
    Phase.HOLD_FAR: "#8a94a0", Phase.TRANSFER: "#4c9be8", Phase.HOLD_MID: "#8a94a0",
    Phase.APPROACH: "#f0a030", Phase.HOLD_NEAR: "#8a94a0", Phase.FINAL_APPROACH: "#e8504c",
    Phase.DOCKED: "#4cc070", Phase.ABORT: "#b07ce8",
    Phase.PHASING: "#5d6f93", Phase.HOMING: "#7fb2ff", Phase.CAPTURE: "#9be15d", Phase.RETRACTION: "#2fbf71",
}

# tolerances of a reproduction: a run repeated on another machine follows
# the same path up to rounding, which a closed loop can amplify a little
REPRODUCTION_TOLERANCES = {
    "duration": (0.01, 30.0),
    "total_delta_v": (0.02, 0.01),
    "propellant": (0.02, 0.005),
    "lateral misalignment [m]": (0.0, 0.01),
    "axial speed [m/s]": (0.0, 0.005),
    "lateral speed [m/s]": (0.0, 0.005),
    "angular misalignment [deg]": (0.0, 0.2),
    "roll misalignment [deg]": (0.0, 0.2),
    "angular rate [deg/s]": (0.0, 0.05),
}


def phase_color(phase):
    return PHASE_COLORS.get(Phase(phase), "#8a94a0")


def quaternions_from_matrices(matrices):
    """
    Unit quaternions (x, y, z, w) of a stack of rotation matrices in the
    active convention, v_out = R v_in, with consecutive quaternions on the
    same hemisphere.

    Parameters
    ----------
    matrices : array_like, shape (n, 3, 3)

    Returns
    -------
    numpy.ndarray, shape (n, 4)

    Author: Giovanni Facchinetti, 2026
    Reference: Shepperd, "Quaternion from Rotation Matrix," Journal of
    Guidance and Control, 1(3), 1978
    """

    r = np.asarray(matrices, dtype=float).reshape(-1, 3, 3)
    n = len(r)
    q = np.empty((n, 4))
    trace = r[:, 0, 0] + r[:, 1, 1] + r[:, 2, 2]
    diagonal = np.stack([r[:, 0, 0], r[:, 1, 1], r[:, 2, 2]], axis=1)
    largest = np.argmax(np.column_stack([trace, diagonal]), axis=1)

    for k in range(n):
        m = r[k]
        if largest[k] == 0:
            s = 2.0 * np.sqrt(1.0 + trace[k])
            q[k] = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
        elif largest[k] == 1:
            s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
            q[k] = [0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
        elif largest[k] == 2:
            s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
            q[k] = [(m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
        else:
            s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
            q[k] = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s]

    q /= np.linalg.norm(q, axis=1, keepdims=True)
    for k in range(1, n):
        if q[k] @ q[k - 1] < 0.0:
            q[k] = -q[k]
    return q


def inertial_to_body_matrices(quaternions):
    """
    Rotation matrices from the inertial to the body frame, v_body = R
    v_inertial, of a stack of scalar-first quaternions, the convention of
    the attitude modules of this package.
    """

    q = np.asarray(quaternions, dtype=float)
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    q0, q1, q2, q3 = q.T
    return np.stack([
        np.stack([1 - 2 * (q2**2 + q3**2), 2 * (q1 * q2 + q0 * q3), 2 * (q1 * q3 - q0 * q2)], axis=1),
        np.stack([2 * (q1 * q2 - q0 * q3), 1 - 2 * (q1**2 + q3**2), 2 * (q2 * q3 + q0 * q1)], axis=1),
        np.stack([2 * (q1 * q3 + q0 * q2), 2 * (q2 * q3 - q0 * q1), 1 - 2 * (q1**2 + q2**2)], axis=1),
    ], axis=1)


def lvlh_matrices(chief_states):
    """Rotation matrices from the inertial to the LVLH frame of a stack of chief states."""

    states = np.asarray(chief_states, dtype=float)
    r, v = states[:, :3], states[:, 3:]
    r_hat = r / np.linalg.norm(r, axis=1, keepdims=True)
    h = np.cross(r, v)
    h_hat = h / np.linalg.norm(h, axis=1, keepdims=True)
    return np.stack([r_hat, np.cross(h_hat, r_hat), h_hat], axis=1)


def sample_indices(result, far_step=5, near_range=100.0):
    """
    Steps kept in the replay: all of them when the ports are closer than
    near_range, one in far_step farther away, and always the first, the
    last and the two sides of every change of phase.

    Author: Giovanni Facchinetti, 2026
    """

    count = len(result.t)
    keep = (result.port_axial < near_range) | (np.arange(count) % max(1, int(far_step)) == 0)
    changes = np.flatnonzero(np.diff(result.phase) != 0)
    keep[changes] = True
    keep[np.minimum(changes + 1, count - 1)] = True
    keep[0] = keep[-1] = True
    return np.flatnonzero(keep)


def _event_kind(phase_label, note):
    text = (note or "").lower()
    if text.startswith("supervisor"):
        return "supervisor"
    if text.startswith("capture"):
        return "capture"
    if "burn" in text:
        return "burn"
    if phase_label == PHASE_LABELS[Phase.ABORT]:
        return "abort"
    if phase_label == PHASE_LABELS[Phase.DOCKED]:
        return "contact"
    return "phase"


def phase_table(result, t=None, phase=None):
    """Phases flown, with label, colour and time span, in the order flown."""

    t = result.t if t is None else t
    phase = result.phase if phase is None else phase
    phases = []
    changes = np.concatenate([[0], np.flatnonzero(np.diff(phase) != 0) + 1, [len(t)]])
    for start, end in zip(changes[:-1], changes[1:]):
        current = Phase(int(phase[start]))
        phases.append({
            "id": int(current), "label": PHASE_LABELS[current], "color": phase_color(current),
            "start": float(t[start]), "end": float(t[min(end, len(t) - 1)]),
        })
    return phases


_CAPTURE_PHASES = {0: Phase.CAPTURE, 1: Phase.CAPTURE, 2: Phase.RETRACTION, 3: Phase.DOCKED, 4: Phase.CAPTURE}


def _append_capture(result, data):
    """
    Continue the channels of a replay past first contact with the capture:
    the relative pose and the stroke from sim.capture, the other channels
    held at their last value, the chief moving on along its orbit.
    """

    capture, start = result.capture, result.contact_time
    last_time = float(data["t"].data[-1])
    keep = start + capture.t > last_time + 1e-9
    times = start + capture.t[keep]
    m = int(keep.sum())
    if m == 0:
        return
    n = len(data["t"].data)

    def extend(name, values):
        channel = data[name]
        values = np.asarray(values, dtype=channel.data.dtype).reshape((m,) + channel.data.shape[1:])
        data[name] = Channel(np.concatenate([channel.data, values]), channel.unit, channel.description)

    quaternions = quaternions_from_matrices(capture.deputy_rotation[keep])
    if quaternions[0] @ data["att"].data[-1] < 0.0:
        quaternions = -quaternions
    stroke = capture.stroke[keep]
    rate = np.gradient(capture.stroke, capture.t)[keep] if len(capture.t) > 1 else np.zeros(m)
    overrides = {
        "t": times, "phase": [int(_CAPTURE_PHASES[p]) for p in capture.phase[keep]],
        "rel_pos": capture.deputy_position[keep], "rel_vel": capture.deputy_velocity[keep],
        "est_pos": capture.deputy_position[keep], "est_vel": capture.deputy_velocity[keep],
        "att": quaternions, "att_cmd": quaternions, "att_est": quaternions,
        "thrust": np.zeros((m, 3)), "acc_cmd": np.zeros((m, 3)),
        "port_axial": -stroke, "port_closing": rate,
    }
    if "chief_eci" in data:
        # the chief keeps flying: a rotation about its orbit normal at the mean motion
        last = data["chief_eci"].data[-1].astype(float)
        r, v = last[:3], last[3:]
        h = np.cross(r, v)
        axis = h / np.linalg.norm(h)
        rate_orbit = np.linalg.norm(h) / (r @ r)
        rows = []
        for tau in times - last_time:
            angle = rate_orbit * tau
            c, s_ = np.cos(angle), np.sin(angle)
            rotate = lambda x: x * c + np.cross(axis, x) * s_ + axis * (axis @ x) * (1 - c)
            rows.append(np.concatenate([rotate(r), rotate(v)]))
        overrides["chief_eci"] = np.array(rows)
    for name in list(data):
        if name in overrides:
            extend(name, overrides[name])
        else:
            extend(name, np.repeat(data[name].data[-1:], m, axis=0))

    data["capture_stroke"] = Channel(np.concatenate([np.zeros(n), np.maximum(stroke, 0.0)]).astype(np.float32), "m",
                                     "compression of the soft-capture platform")
    data["capture_force"] = Channel(np.concatenate([np.zeros(n), capture.force[keep]]).astype(np.float32), "N",
                                    "magnitude of the force at the docking interface")
    data["capture_torque"] = Channel(np.concatenate([np.zeros(n), capture.torque[keep]]).astype(np.float32), "N m",
                                     "magnitude of the torque at the docking interface")


def contact_table(result):
    rows = []
    if result.contact is not None:
        for name, value in result.contact.values.items():
            bound = result.contact.limits[name]
            rows.append({
                "name": name, "value": float(value),
                "limit": list(bound) if isinstance(bound, tuple) else float(bound),
                "ok": bool(result.contact.passed[name]),
            })
    return rows


def run_summary(result):
    """
    The numbers that characterize a run: what a reproduction must find
    again, within REPRODUCTION_TOLERANCES.

    Author: Giovanni Facchinetti, 2026
    """

    estimate_error = result.relative_state[-1, :3] - result.relative_estimate[-1, :3]
    return {
        "outcome": result.outcome,
        "abort_reason": result.abort_reason,
        "duration": float(result.duration),
        "steps": int(len(result.t)),
        "total_delta_v": float(result.total_delta_v),
        "propellant": float(result.propellant_used),
        "delta_v_by_phase": {k: float(v) for k, v in result.delta_v_by_phase().items()},
        "contact": contact_table(result),
        "final_navigation_error": float(np.linalg.norm(estimate_error)),
        "max_wheel_momentum": float(np.abs(result.wheel_momentum).max()),
        **_plume_summary(result),
        **({"capture": result.capture.summary()} if getattr(result, "capture", None) is not None else {}),
    }


def _plume_summary(result):
    if result.plume_force is None:
        return {}
    magnitude = np.linalg.norm(result.plume_force, axis=1)
    dt = np.diff(result.t, append=result.t[-1])
    return {"plume": {
        "max_force": float(magnitude.max()),
        "max_pressure": float(result.plume_pressure.max()),
        "impulse": float(np.sum(magnitude * dt)),
    }}


def _shape(shape):
    return {
        "body_size": np.asarray(shape.body_size, dtype=float).tolist(),
        "wing_axis": np.asarray(shape.wing_axis, dtype=float).tolist(),
        "wing_normal": np.asarray(shape.wing_normal, dtype=float).tolist(),
        "wing_length": float(shape.wing_length), "wing_width": float(shape.wing_width),
        "wing_gap": float(shape.wing_gap),
    }


def geometry(config):
    """Geometry of the two spacecraft that the viewer draws, in body axes [m]."""

    chief, deputy = config.chief, config.deputy
    sensors = deputy.sensors
    camera = PinholeCamera.from_sensor(sensors.relative_position_body, sensors.relative_boresight_body,
                                       deputy.roll_axis_body, np.deg2rad(sensors.relative_fov_half_angle_deg),
                                       sensors.pose_image_size)
    return {
        "tumbling": bool(np.any(np.asarray(chief.angular_velocity, dtype=float) != 0.0)),
        "pose_camera": {"focal": float(camera.focal), "width": int(camera.width), "height": int(camera.height),
                        "position_body": camera.position_body.tolist(),
                        "body_to_camera": camera.body_to_camera.tolist()},
        "keypoints": chief_keypoints(chief.shape, chief.port_position, chief.port_axis,
                                     chief.target_position).tolist(),
        "chief": {
            **_shape(chief.shape),
            "port_position": np.asarray(chief.port_position, dtype=float).tolist(),
            "port_axis": np.asarray(chief.port_axis, dtype=float).tolist(),
            "target_position": np.asarray(chief.target_position, dtype=float).tolist(),
            "mass": float(chief.mass),
        },
        "deputy": {
            **_shape(deputy.shape),
            "port_position": np.asarray(deputy.port_position_body, dtype=float).tolist(),
            "port_axis": np.asarray(deputy.port_axis_body, dtype=float).tolist(),
            "roll_axis": np.asarray(deputy.roll_axis_body, dtype=float).tolist(),
            "sensor_position": np.asarray(sensors.relative_position_body, dtype=float).tolist(),
            "sensor_boresight": np.asarray(sensors.relative_boresight_body, dtype=float).tolist(),
            "sensor_fov_deg": float(sensors.relative_fov_half_angle_deg),
            "sensor_max_range": float(sensors.relative_max_range),
            "max_thrust": float(deputy.thrusters.max_force),
            "mass": float(deputy.mass),
            "thrusters": pairs_layout(deputy.shape.body_size).as_dict(),
        },
    }


def frame_info(config):
    """What the viewer needs to place the Earth, the Sun and the orbit."""

    env, chief = config.environment, config.chief
    radius = env.r_eq + chief.altitude_km
    jd0 = julian_date_from_datetime(config.epoch)
    return {
        "epoch": config.epoch.isoformat(),
        "jd0": jd0,
        "gmst0": greenwich_mean_sidereal_time(jd0),
        "earth_rate": float(env.omega_body),
        "mu": float(env.mu),
        "earth_radius_km": float(env.r_eq),
        "altitude_km": float(chief.altitude_km),
        "inclination_deg": float(chief.inclination_deg),
        "raan_deg": float(chief.raan_deg),
        "mean_motion": float(np.sqrt(env.mu / radius**3)),
    }


def reproduction_command(kind="run"):
    return {
        "reproduce": "python -m ios_mission_planner.replay reproduce <this file>",
        "scenario": "python -m ios_mission_planner.replay scenario <this file> -o scenario.yaml",
        "run": "python -m ios_mission_planner.replay run scenario.yaml -o run.iosr",
    }


def replay_from_result(result, title=None, description=None, far_step=5, near_range=100.0,
                       series=None, events=None, channels=None):
    """
    Replay of one closed-loop simulation.

    Parameters
    ----------
    result : ios_mission_planner.sim.simulator.SimulationResult
    title, description : str, optional
    far_step : int
        Far from the chief, one step in far_step is kept.
    near_range : float
        Distance between the ports below which every step is kept [m].
    series : list of dict, optional
        Additional curves for the plots of the viewer, each
        {"channel": name, "label": text, "unit": text, "group": text}.
        A channel listed here must be given in channels.
    events : list of dict, optional
        Additional events for the timeline, each {"t": seconds,
        "label": text, "kind": text}.
    channels : dict of str to Channel, optional
        Additional channels, sampled at every step of the result; they
        are reduced to the samples of the replay.

    Returns
    -------
    ios_mission_planner.replay.container.Replay

    Author: Giovanni Facchinetti, 2026
    """

    config = result.config
    index = sample_indices(result, far_step, near_range)

    def take(values, dtype=np.float32):
        return np.asarray(values)[index].astype(dtype)

    lvlh = lvlh_matrices(result.chief_state[index]) if result.chief_state is not None else None
    data = {
        "t": Channel(take(result.t, np.float64), "s", "time since the start"),
        "phase": Channel(take(result.phase, np.uint8), "", "mission phase, see header phases"),
        "rel_pos": Channel(take(result.relative_state[:, :3]), "m", "true position of the deputy, LVLH"),
        "rel_vel": Channel(take(result.relative_state[:, 3:]), "m/s", "true velocity of the deputy, LVLH"),
        "est_pos": Channel(take(result.relative_estimate[:, :3]), "m", "navigation estimate of the position"),
        "est_vel": Channel(take(result.relative_estimate[:, 3:]), "m/s", "navigation estimate of the velocity"),
        "att": Channel(quaternions_from_matrices(result.body_to_lvlh[index]).astype(np.float32), "",
                       "true attitude of the deputy, body to LVLH, (x, y, z, w)"),
        "thrust": Channel(take(result.thrust), "N", "force of the thrusters, body frame"),
        "acc_cmd": Channel(take(result.acceleration_command), "m/s^2", "commanded acceleration, LVLH"),
        "dv": Channel(take(result.delta_v), "m/s", "velocity change delivered so far"),
        "mass": Channel(take(result.mass), "kg", "mass of the deputy"),
        "wheel_h": Channel(take(result.wheel_momentum), "N m s", "momentum of the reaction wheels"),
        "sun": Channel(take(result.sun_lvlh), "", "unit vector toward the Sun, LVLH"),
        "eclipse": Channel(take(result.eclipse, np.uint8), "", "chief in the cylindrical shadow"),
        "port_axial": Channel(take(result.port_axial), "m", "distance between the ports along the axis"),
        "port_lateral": Channel(take(result.port_lateral), "m", "lateral offset of the ports"),
        "port_closing": Channel(take(result.port_closing_speed), "m/s", "closing speed of the ports"),
        "port_lateral_speed": Channel(take(result.port_lateral_speed), "m/s", "lateral speed of the ports"),
        "port_axis_misalignment": Channel(take(result.port_axis_misalignment), "rad", "angle of the port axes"),
        "port_roll_misalignment": Channel(take(result.port_roll_misalignment), "rad", "roll about the port axis"),
        "port_rate": Channel(take(result.port_angular_rate), "rad/s", "relative angular rate"),
        "att_err": Channel(take(result.attitude_error), "rad", "true attitude minus command"),
        "att_knowledge_err": Channel(take(result.attitude_knowledge_error), "rad", "estimated minus true attitude"),
        "meas_valid": Channel(take(result.measurement_valid, np.uint8), "", "relative measurement accepted"),
        "est_std": Channel(take(result.relative_std), "m, m/s", "standard deviation of the navigation estimate"),
    }

    if result.relative_position_covariance is not None:
        covariance = result.relative_position_covariance[index]
        data["est_cov"] = Channel(
            np.stack([covariance[:, 0, 0], covariance[:, 0, 1], covariance[:, 0, 2],
                      covariance[:, 1, 1], covariance[:, 1, 2], covariance[:, 2, 2]], axis=1).astype(np.float32),
            "m^2", "covariance of the position estimate: xx, xy, xz, yy, yz, zz",
        )
    if result.illumination is not None:
        data["illum"] = Channel(take(result.illumination), "", "fraction of the solar disc visible")
    if getattr(result, "chief_attitude", None) is not None:
        data["chief_att"] = Channel(quaternions_from_matrices(result.chief_attitude[index]).astype(np.float32), "",
                                    "true attitude of the chief, body to LVLH, (x, y, z, w)")
        estimate = result.chief_attitude_estimate[index]
        known = ~np.isnan(estimate[:, 0, 0])
        quaternions = np.full((len(index), 4), np.nan)
        if known.any():
            quaternions[known] = quaternions_from_matrices(estimate[known])
        data["chief_att_est"] = Channel(quaternions.astype(np.float32), "",
                                        "estimated attitude of the chief (not-a-number before the first estimate)")
        data["pose_pixels"] = Channel(result.pose_pixels[index].astype(np.float32), "px",
                                      "keypoints of the chief detected by the camera, see header keypoints")
    if result.plume_force is not None:
        data["plume_force"] = Channel(take(result.plume_force), "N", "force of the plumes on the chief, LVLH")
        data["plume_pressure"] = Channel(take(result.plume_pressure), "Pa", "largest plume pressure on the chief")
    if lvlh is not None:
        data["chief_eci"] = Channel(take(result.chief_state, np.float64), "km, km/s", "inertial state of the chief")
        for name, quaternions, text in (
            ("att_cmd", result.quaternion_command, "commanded attitude"),
            ("att_est", result.quaternion_estimate, "estimated attitude"),
        ):
            body_to_lvlh = lvlh @ np.transpose(inertial_to_body_matrices(quaternions[index]), (0, 2, 1))
            data[name] = Channel(quaternions_from_matrices(body_to_lvlh).astype(np.float32), "",
                                 f"{text} of the deputy, body to LVLH, (x, y, z, w)")

    for name, channel in (channels or {}).items():
        if not isinstance(channel, Channel):
            channel = Channel(np.asarray(channel))
        data[name] = Channel(np.asarray(channel.data)[index], channel.unit, channel.description)

    if getattr(result, "capture", None) is not None:
        _append_capture(result, data)

    event_list = [
        {"t": float(t), "phase": label, "label": note or label, "kind": _event_kind(label, note)}
        for t, label, note in result.events
    ]
    event_list += list(events or [])
    event_list.sort(key=lambda event: event["t"])

    header = {
        "kind": "run",
        "title": title or "Closed-loop docking simulation",
        "description": description or "",
        "created": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "provenance": provenance(),
        "scenario": config_to_dict(config),
        "scenario_hash": config_hash(config),
        "reproduce": reproduction_command(),
        "summary": run_summary(result),
        "frame": frame_info(config),
        "geometry": geometry(config),
        "phases": phase_table(result, data["t"].data, data["phase"].data),
        "events": event_list,
        "hold_points": [np.asarray(p, dtype=float).tolist() for p in result.hold_positions],
        "contact_position": (None if result.contact_position is None
                             else np.asarray(result.contact_position, dtype=float).tolist()),
        "corridor": {
            "half_angle_deg": float(config.guidance.corridor_half_angle_deg),
            "radius": float(config.guidance.corridor_radius),
            "abort_half_angle_deg": float(config.guidance.abort_corridor_half_angle_deg),
            "abort_radius": float(config.guidance.abort_corridor_radius),
        },
        "closing_speed_limit": {
            "floor": float(config.guidance.closing_speed_floor),
            "slope": float(config.guidance.closing_speed_slope),
        },
        "docking_limits": config_to_dict(config.docking_limits),
        "series": list(series or []),
        "sampling": {"far_step": int(far_step), "near_range": float(near_range), "steps": int(len(result.t))},
    }

    return Replay(header=header, channels=data)


def compare_summaries(expected, actual, tolerances=None):
    """
    Differences between the summary of a run and of its reproduction.

    Returns
    -------
    list of str
        One line per quantity outside its tolerance; empty if the
        reproduction agrees.

    Author: Giovanni Facchinetti, 2026
    """

    tolerances = REPRODUCTION_TOLERANCES if tolerances is None else tolerances
    problems = []
    for key in ("outcome", "abort_reason"):
        if expected.get(key) != actual.get(key):
            problems.append(f"{key}: expected {expected.get(key)!r}, got {actual.get(key)!r}")

    def check(name, a, b):
        relative, absolute = tolerances.get(name, (1e-6, 1e-9))
        if a is None or b is None:
            if a != b:
                problems.append(f"{name}: expected {a}, got {b}")
            return
        if abs(a - b) > max(absolute, relative * abs(a)):
            problems.append(f"{name}: expected {a:.6g}, got {b:.6g}")

    for key in ("duration", "total_delta_v", "propellant"):
        if key in expected:
            check(key, expected[key], actual.get(key))

    expected_contact = {row["name"]: row["value"] for row in expected.get("contact", [])}
    actual_contact = {row["name"]: row["value"] for row in actual.get("contact", [])}
    if set(expected_contact) != set(actual_contact):
        problems.append("contact: one run reached contact and the other did not")
    else:
        for name, value in expected_contact.items():
            check(name, value, actual_contact[name])

    return problems
