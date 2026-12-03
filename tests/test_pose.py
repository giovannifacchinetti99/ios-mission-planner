import numpy as np
from conftest import make_near_hold_config

from ios_mission_planner.gnc.pose import (
    PinholeCamera,
    PoseCamera,
    _rotation_vector_to_matrix,
    chief_keypoints,
    solve_pnp,
    visible_points,
)
from ios_mission_planner.gnc.synchronized import SynchronizedReference
from ios_mission_planner.gnc.target_attitude import TargetAttitudeFilter, rotation_log
from ios_mission_planner.sim.config import SimulationConfig
from ios_mission_planner.sim.docking import port_state
from ios_mission_planner.sim.simulator import simulate

CONFIG = SimulationConfig()
SENSORS = CONFIG.deputy.sensors
CAMERA = PinholeCamera.from_sensor(SENSORS.relative_position_body, SENSORS.relative_boresight_body,
                                   CONFIG.deputy.roll_axis_body, np.deg2rad(20.0), 1024)
KEYPOINTS = chief_keypoints(CONFIG.chief.shape, CONFIG.chief.port_position, CONFIG.chief.port_axis,
                            CONFIG.chief.target_position)
HALF = 0.5 * np.asarray(CONFIG.chief.shape.body_size)


def _pose(rng):
    rotation = _rotation_vector_to_matrix(rng.normal(0.0, 0.4, 3))
    return rotation, np.array([rng.normal(0, 0.5), rng.normal(0, 0.5), rng.uniform(12.0, 30.0)])


def test_the_camera_frame_is_right_handed_and_looks_along_the_boresight():
    m = CAMERA.body_to_camera
    assert np.isclose(np.linalg.det(m), 1.0)
    assert np.allclose(m @ [1.0, 0.0, 0.0], [0.0, 0.0, 1.0])      # boresight is +z
    assert np.allclose(m @ [0.0, 0.0, 1.0], [0.0, -1.0, 0.0])     # body z is up in the image


def test_pnp_recovers_the_pose_exactly_without_noise():
    rng = np.random.default_rng(1)
    for _ in range(10):
        rotation, translation = _pose(rng)
        pixels = CAMERA.project(KEYPOINTS @ rotation.T + translation)
        solution = solve_pnp(CAMERA, KEYPOINTS, pixels, 1.0)
        assert np.linalg.norm(rotation_log(rotation.T @ solution.rotation)) < 1e-9
        assert np.allclose(solution.translation, translation, atol=1e-8)


def test_pnp_errors_match_their_covariance():
    rng = np.random.default_rng(2)
    rotation, translation = _pose(rng)
    clean = CAMERA.project(KEYPOINTS @ rotation.T + translation)
    nees = []
    for _ in range(300):
        solution = solve_pnp(CAMERA, KEYPOINTS, clean + rng.standard_normal(clean.shape), 1.0)
        # the rotation error as a small rotation in the camera frame, then the translation
        error = np.concatenate([rotation_log(solution.rotation @ rotation.T), solution.translation - translation])
        nees.append(error @ np.linalg.solve(solution.covariance, error))
    # normalized estimation error squared: a chi-square with six degrees of freedom
    assert 5.0 < np.mean(nees) < 7.2


def test_the_body_hides_the_points_behind_it():
    # from far along +x, the corners on the -x face are hidden, those on +x are not
    seen = visible_points(np.array([30.0, 0.1, 0.2]), KEYPOINTS[:8], HALF)
    front = KEYPOINTS[:8, 0] > 0
    assert seen[front].all() and not seen[~front].any()


def test_the_camera_chain_drops_unseen_points_and_rejects_far_targets():
    rng = np.random.default_rng(3)
    camera = PoseCamera(CAMERA, KEYPOINTS, HALF, pixel_std=1.0, dropout=0.0, max_range=40.0)
    rotation, translation = np.eye(3), np.array([0.0, 0.0, 20.0])
    solution, (indices, pixels) = camera.measure(rotation, translation, rng)
    assert solution is not None and 6 <= len(indices) < len(KEYPOINTS)
    assert camera.measure(rotation, np.array([0.0, 0.0, 80.0]), rng)[0] is None


def test_the_target_filter_estimates_a_constant_rotation():
    rng = np.random.default_rng(4)
    rate = np.deg2rad(np.array([0.1, -0.2, 0.5]))
    estimate = TargetAttitudeFilter()
    truth = np.eye(3)
    sigma = np.deg2rad(0.3)
    for _ in range(200):
        measured = truth @ _rotation_vector_to_matrix(sigma * rng.standard_normal(3))
        estimate.update(measured, sigma**2 * np.eye(3))
        estimate.predict(1.0)
        truth = truth @ _rotation_vector_to_matrix(rate * 1.0)
    assert np.allclose(estimate.rate, rate, atol=np.deg2rad(0.01))
    assert np.degrees(np.linalg.norm(rotation_log(truth.T @ estimate.rotation))) < 0.3
    # a wild measurement is rejected
    assert not estimate.update(truth @ _rotation_vector_to_matrix([0.0, 0.0, 1.0]), sigma**2 * np.eye(3))


def test_the_synchronized_reference_turns_with_the_chief():
    reference = SynchronizedReference([0.0, -1.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.6, 0.0], [0.0, 0.0, 1.0], 20.0)
    still = reference.state()
    assert np.allclose(still, [0.0, -21.6, 0.0, 0.0, 0.0, 0.0])
    rate = np.deg2rad(np.array([0.0, 0.0, 0.5]))
    reference.set_chief(np.eye(3), rate)
    state = reference.state()
    # a point fixed in the chief moves with w x r
    assert np.allclose(state[3:], np.cross(rate, state[:3]), atol=1e-9)
    points, feedforward = reference.horizon(4.0, 10, 0.0011)
    assert np.allclose(np.linalg.norm(points[:, :3], axis=1), 21.6)
    # centripetal: the feedforward points to the axis of rotation, apart from the orbital terms
    assert feedforward[0] @ points[0, :3] < 0.0


def test_ports_riding_together_have_no_relative_motion():
    rate = np.deg2rad(np.array([0.0, 0.0, 0.5]))
    chief_rotation = _rotation_vector_to_matrix([0.0, 0.0, 0.7])
    port = chief_rotation @ np.array([0.0, -1.0, 0.0])
    axis = chief_rotation @ np.array([0.0, -1.0, 0.0])
    # the deputy docked and turning with the chief
    body_to_lvlh = chief_rotation @ np.column_stack([[0, 1, 0], [-1, 0, 0], [0, 0, 1]]).astype(float)
    position = port - body_to_lvlh @ [0.6, 0.0, 0.0]
    w_lvlh = chief_rotation @ rate
    state = np.concatenate([position, np.cross(w_lvlh, position)])
    ports = port_state(state, body_to_lvlh, body_to_lvlh.T @ w_lvlh, port, axis, [0.6, 0, 0], [1.0, 0, 0],
                       [0.0, 0, 1.0], chief_port_velocity=np.cross(w_lvlh, port), chief_rate=w_lvlh)
    assert abs(ports.axial_distance) < 1e-12 and abs(ports.closing_speed) < 1e-12
    assert ports.angular_rate < 1e-12 and ports.lateral_speed < 1e-12


def test_docking_with_a_turning_chief():
    config = make_near_hold_config(seed=3)
    config.chief.angular_velocity = np.array([0.0, 0.0, np.deg2rad(0.4)])
    config.control.max_slew_rate_deg_s = 1.5
    config.guidance.hold_durations = (300.0, 300.0, 150.0)
    result = simulate(config)
    assert result.outcome == "docked", result.abort_reason
    assert result.contact.success
    known = ~np.isnan(result.chief_attitude_estimate[:, 0, 0])
    errors = [np.degrees(np.linalg.norm(rotation_log(t.T @ e)))
              for t, e in zip(result.chief_attitude[known], result.chief_attitude_estimate[known])]
    assert np.median(errors) < 0.3 and max(errors[30:]) < 1.0
    # the chief really turned during the approach
    turned = np.degrees(np.linalg.norm(rotation_log(result.chief_attitude[0].T @ result.chief_attitude[-1])))
    assert turned > 100.0
