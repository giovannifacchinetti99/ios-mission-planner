import json
from datetime import datetime

import numpy as np
import pytest
import yaml
from conftest import make_near_hold_config

from ios_mission_planner.dynamics.orbital.frames import greenwich_mean_sidereal_time, inertial_to_earth_fixed
from ios_mission_planner.illumination.sun import julian_date
from ios_mission_planner.replay import Channel, Replay, decode_replay, read_replay, replay_from_result, reproduce
from ios_mission_planner.replay.build import compare_summaries, quaternions_from_matrices, run_summary
from ios_mission_planner.replay.campaign import replay_from_campaign
from ios_mission_planner.replay.cli import main
from ios_mission_planner.replay.document import document_from_dict
from ios_mission_planner.replay.gallery import build_gallery
from ios_mission_planner.sim.config import SimulationConfig
from ios_mission_planner.sim.monte_carlo import Dispersions, run_monte_carlo
from ios_mission_planner.sim.serialization import config_from_dict, config_hash, config_to_dict
from ios_mission_planner.sim.simulator import simulate


def test_sidereal_time_matches_the_worked_example():
    # Vallado, example 3-5: 1992 August 20, 12:14 UT1
    assert np.isclose(np.degrees(greenwich_mean_sidereal_time(julian_date(1992, 8, 20, 12, 14, 0.0))),
                      152.578787810, atol=1e-6)
    # the Earth-fixed frame turns at the sidereal rate
    jd = julian_date(2026, 3, 20, 12)
    r = inertial_to_earth_fixed(jd, elapsed=3600.0) @ inertial_to_earth_fixed(jd).T
    assert np.isclose(np.arctan2(r[0, 1], r[0, 0]), 7.2921159e-5 * 3600.0)


def test_scenario_round_trip_and_partial_documents():
    config = make_near_hold_config(seed=4)
    data = config_to_dict(config)
    json.dumps(data)
    back = config_from_dict(json.loads(json.dumps(data)))
    assert config_hash(back) == config_hash(config)
    assert isinstance(back.epoch, datetime) and back.guidance.hold_durations == config.guidance.hold_durations
    assert isinstance(back.deputy.thrusters.scale_error, np.ndarray)

    # a document only lists the changes; the rest is the reference mission
    partial = config_from_dict({"seed": 7, "chief": {"altitude_km": 450}, "initial": {"start_hold": 2}})
    reference = SimulationConfig()
    assert partial.seed == 7 and partial.chief.altitude_km == 450.0 and isinstance(partial.chief.altitude_km, float)
    assert partial.initial.start_hold == 2 and isinstance(partial.initial.start_hold, int)
    assert partial.chief.inclination_deg == reference.chief.inclination_deg
    assert config_hash(partial) != config_hash(reference)

    with pytest.raises(ValueError, match="altitud"):
        config_from_dict({"chief": {"altitud_km": 450}})
    with pytest.raises(ValueError, match="shape"):
        config_from_dict({"initial": {"position_offset": [1.0, 2.0]}})
    with pytest.raises(ValueError):
        config_from_dict({"guidance": {"lighting_gate": "yes"}})


def test_container_round_trip_keeps_every_type(tmp_path):
    channels = {
        "a": Channel(np.arange(12, dtype=np.float32).reshape(4, 3), "m", "three columns"),
        "b": np.array([1.5, -2.0], dtype=np.float64),
        "c": np.array([True, False, True]),
        "d": np.array([1, 2, 3], dtype=np.int64),
        "e": np.array([7], dtype=np.uint16),
    }
    replay = Replay({"kind": "run", "title": "t", "nested": {"x": [1, 2]}}, channels)
    path = replay.save(tmp_path / "x.iosr")
    back = read_replay(path)
    assert back.header["format"] == "ios-replay" and back.header["version"] == 1
    assert back.header["nested"] == {"x": [1, 2]}
    assert np.array_equal(back["a"], channels["a"].data) and back.channels["a"].unit == "m"
    assert np.array_equal(back["b"], channels["b"]) and back["b"].dtype == np.float64
    assert back["c"].dtype == np.uint8 and list(back["c"]) == [1, 0, 1]
    assert back["d"].dtype == np.int32 and list(back["d"]) == [1, 2, 3]
    assert back["e"].dtype == np.uint16
    # identical content gives identical bytes
    assert replay.to_bytes() == Replay(replay.header, channels).to_bytes()
    with pytest.raises(ValueError):
        decode_replay(b"not a replay")


def test_quaternions_from_matrices_are_continuous_and_correct():
    rng = np.random.default_rng(3)
    matrices = []
    axis = rng.standard_normal(3)
    axis /= np.linalg.norm(axis)
    for angle in np.linspace(0.0, 2.0 * np.pi, 50):
        k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        matrices.append(np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k)
    q = quaternions_from_matrices(np.array(matrices))
    assert np.all(np.sum(q[1:] * q[:-1], axis=1) > 0.9)
    v = np.array([0.2, 0.5, -0.8])
    for matrix, quaternion in zip(matrices, q):
        a, w = quaternion[:3], quaternion[3]
        assert np.allclose(v + 2.0 * np.cross(a, np.cross(a, v) + w * v), matrix @ v, atol=1e-12)


def test_a_replay_reproduces_and_detects_a_different_result(tmp_path):
    result = simulate(make_near_hold_config())
    replay = replay_from_result(result, "near hold")
    path = replay.save(tmp_path / "run.iosr")

    report = reproduce(path)
    assert report.reproduced, report.problems
    assert report.actual["outcome"] == "docked"

    # a tampered record is caught
    changed = dict(replay.summary)
    changed["total_delta_v"] = replay.summary["total_delta_v"] * 1.5
    assert any("total_delta_v" in line for line in compare_summaries(changed, run_summary(result)))
    changed = dict(replay.summary, outcome="aborted")
    assert compare_summaries(changed, run_summary(result))


def test_campaign_replay_and_rebuilding_one_run(tmp_path):
    base = make_near_hold_config()
    campaign = run_monte_carlo(base, Dispersions(position_offset=0.05, velocity_offset=0.001,
                                                  navigation_position_error=0.02), n_runs=3, trajectory_step=5)
    replay = replay_from_campaign(campaign, base, title="three runs")
    path = replay.save(tmp_path / "campaign.iosr")
    back = read_replay(path)

    offsets = back["run_offsets"]
    assert len(offsets) == 4 and offsets[-1] == len(back["traj_t"]) == len(back["traj_pos"]) == len(back["traj_att"])
    assert [run["seed"] for run in back.header["runs"]] == [1, 2, 3]
    assert back.summary["runs"] == 3

    report = reproduce(path, seed=2)
    assert report.reproduced, report.problems

    output = tmp_path / "seed2.iosr"
    assert main(["campaign-run", str(path), "--seed", "2", "-o", str(output)]) == 0
    assert read_replay(output).summary["outcome"] == back.header["runs"][1]["outcome"]


def test_command_line_runs_a_document_and_extracts_its_scenario(tmp_path, capsys):
    document = {"title": "Short", "kind": "run",
                "config": json.loads(json.dumps(config_to_dict(make_near_hold_config())))}
    scenario = tmp_path / "short.yaml"
    scenario.write_text(yaml.safe_dump(document), encoding="utf-8")

    assert main(["run", str(scenario), "-o", str(tmp_path / "short.iosr"), "--html", str(tmp_path / "short.html")]) == 0
    assert (tmp_path / "short.html").stat().st_size > 500_000
    assert main(["info", str(tmp_path / "short.iosr")]) == 0
    assert main(["scenario", str(tmp_path / "short.iosr"), "-o", str(tmp_path / "back.yaml")]) == 0
    extracted = yaml.safe_load((tmp_path / "back.yaml").read_text(encoding="utf-8"))
    assert config_hash(config_from_dict(extracted["config"])) == config_hash(make_near_hold_config())
    assert main(["reproduce", str(tmp_path / "short.iosr")]) == 0
    assert "reproduced" in capsys.readouterr().out


def test_documents_reject_unknown_entries():
    with pytest.raises(ValueError, match="unknown"):
        document_from_dict({"titel": "x"})
    with pytest.raises(ValueError, match="kind"):
        document_from_dict({"kind": "movie"})
    with pytest.raises(ValueError, match="n_runs"):
        document_from_dict({"kind": "campaign"})


def test_gallery_builds_an_index_and_checks_expected_results(tmp_path):
    scenarios = tmp_path / "scenarios"
    scenarios.mkdir()
    config = json.loads(json.dumps(config_to_dict(make_near_hold_config())))
    (scenarios / "near.yaml").write_text(yaml.safe_dump({"title": "Near", "config": config}), encoding="utf-8")
    site = tmp_path / "site"

    assert build_gallery(scenarios, site, write_expected=tmp_path / "expected.json") == []
    manifest = json.loads((site / "gallery.json").read_text(encoding="utf-8"))
    assert manifest["entries"][0]["file"] == "runs/near.iosr" and (site / "runs" / "near.iosr").exists()
    assert (site / "scenarios" / "near.yaml").exists() and (site / "defaults.json").exists()

    # the same build reproduces its expected results; a wrong record is reported
    assert build_gallery(scenarios, site, expected=tmp_path / "expected.json") == []
    expected = json.loads((tmp_path / "expected.json").read_text(encoding="utf-8"))
    expected["near"]["outcome"] = "aborted"
    (tmp_path / "wrong.json").write_text(json.dumps(expected), encoding="utf-8")
    problems = build_gallery(scenarios, site, expected=tmp_path / "wrong.json")
    assert problems and "outcome" in problems[0]
