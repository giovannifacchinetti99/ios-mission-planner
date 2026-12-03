import base64
import re

import numpy as np
from conftest import make_near_hold_config

from ios_mission_planner.replay import decode_replay, replay_from_result
from ios_mission_planner.sim.simulator import simulate
from ios_mission_planner.viz.viewer import (
    LVLH_TO_SCENE,
    TEXTURES,
    STATIC,
    export_html,
    export_viewer,
    rotation_to_scene_quaternion,
)


def _rotate(q, v):
    """Rotate a vector by a quaternion (x, y, z, w), as a 3D graphics library does."""

    axis, w = q[:3], q[3]
    return v + 2.0 * np.cross(axis, np.cross(axis, v) + w * v)


def test_scene_quaternion_rotates_like_the_matrix():
    rng = np.random.default_rng(0)
    vector = np.array([0.3, -1.2, 0.7])

    # rotations of 170 degrees about each axis and about a random one go
    # through all four branches of the conversion
    axes = [np.eye(3)[k] for k in range(3)] + [rng.standard_normal(3) for _ in range(20)]
    for axis in axes:
        axis = axis / np.linalg.norm(axis)
        for angle in (0.2, np.deg2rad(170.0)):
            k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
            rotation = np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k
            q = rotation_to_scene_quaternion(rotation)

            assert np.isclose(np.linalg.norm(q), 1.0)
            assert np.allclose(_rotate(q, vector), rotation @ vector, atol=1e-12)


def test_scene_axes_are_a_proper_rotation_with_flight_direction_to_the_right():
    assert np.isclose(np.linalg.det(LVLH_TO_SCENE), 1.0)
    assert np.allclose(LVLH_TO_SCENE @ LVLH_TO_SCENE.T, np.eye(3))
    assert np.allclose(LVLH_TO_SCENE @ [0.0, 1.0, 0.0], [1.0, 0.0, 0.0])   # along-track to the right
    assert np.allclose(LVLH_TO_SCENE @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])   # radial up


def test_replay_of_a_run_is_consistent():
    result = simulate(make_near_hold_config())
    replay = replay_from_result(result, title="test", far_step=5, near_range=10.0)

    t = replay["t"]
    count = len(t)
    for name in ("rel_pos", "est_pos", "thrust", "sun", "att", "att_cmd", "att_est", "chief_eci", "est_cov"):
        assert replay[name].shape[0] == count, name
    assert t[0] == 0.0 and t[-1] == result.duration
    assert count < len(result.t)

    # coarse far from the port, every step near it
    steps = np.diff(t)
    assert steps.max() == 5.0 and steps[-1] == 1.0

    # the docked deputy has its port axis, body x, along the direction of
    # flight, and its center of mass within the last step of travel of the
    # contact position
    q = replay["att"][-1].astype(float)
    assert np.allclose(_rotate(q / np.linalg.norm(q), np.array([1.0, 0.0, 0.0])), [0.0, 1.0, 0.0], atol=2e-3)
    assert abs(replay["rel_pos"][-1, 1] - (-1.6)) < 0.1

    # the covariance channel holds the upper triangle of the position block
    k = len(result.t) - 1
    covariance = result.relative_position_covariance[k]
    assert np.allclose(replay["est_cov"][-1], covariance[np.triu_indices(3)], rtol=1e-5)

    header = replay.header
    assert header["summary"]["outcome"] == "docked" and len(header["summary"]["contact"]) == 6
    assert [phase["label"] for phase in header["phases"]] == ["hold at S3", "final approach", "docked"]
    assert len(header["hold_points"]) == 3
    assert header["geometry"]["deputy"]["sensor_fov_deg"] == 20.0


def test_export_writes_a_single_self_contained_page(tmp_path):
    result = simulate(make_near_hold_config())
    path = export_viewer(result, tmp_path / "viewer.html", title="A docking")

    html = path.read_text(encoding="utf-8")
    assert "@@IOS_REPLAY" not in html
    assert "<title>A docking</title>" in html
    # the textures travel inside the page
    for name in TEXTURES:
        assert f'"{name}":"data:image/jpeg;base64,' in html

    payload = re.search(r'<script id="ios-replay-data" type="application/octet-stream">(.*?)</script>', html, re.S).group(1)
    replay = decode_replay(base64.b64decode(payload))
    assert replay.header["title"] == "A docking"
    assert replay.summary["outcome"] == result.outcome
    assert len(replay["t"]) > 100


def test_export_can_link_textures_instead_of_embedding_them(tmp_path):
    result = simulate(make_near_hold_config())
    page = export_html(replay_from_result(result), tmp_path / "linked.html", textures="https://example.org/tex")
    html = page.read_text(encoding="utf-8")
    assert '"earth_day":"https://example.org/tex/earth_day_2048.jpg"' in html
    assert "data:image/jpeg" not in html
    assert (STATIC / "viewer.html").exists()
