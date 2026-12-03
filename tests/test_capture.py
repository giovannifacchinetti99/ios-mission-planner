import numpy as np
from conftest import make_near_hold_config

from ios_mission_planner.gnc.mission_manager import Phase
from ios_mission_planner.replay import replay_from_result
from ios_mission_planner.sim.capture import ATTENUATION, HARD_DOCKED, RETRACTION, CaptureBody, simulate_capture
from ios_mission_planner.sim.config import CaptureConfig
from ios_mission_planner.sim.simulator import simulate

DEPUTY = CaptureBody(160.0, np.array([22.0, 25.0, 28.0]), np.array([0.6, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]))
CHIEF = CaptureBody(400.0, np.array([110.0, 95.0, 120.0]), np.array([0.0, -1.0, 0.0]), np.array([0.0, -1.0, 0.0]))
# the deputy with its port axis, body x, along +y of the LVLH frame: facing the port of the chief
ALIGNED = np.column_stack([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def _capture(velocity, position=(0.003, -1.6, -0.002), rate=(0.0, 0.0, 0.0005)):
    return simulate_capture(CaptureConfig(enabled=True), DEPUTY, CHIEF, np.array(position), np.array(velocity),
                            ALIGNED, np.array(rate), np.eye(3))


def test_a_nominal_contact_is_captured_attenuated_and_retracted():
    result = _capture([0.0005, 0.075, -0.0004])
    assert result.outcome == "hard docked" and result.captured
    assert 0.0 < result.latch_time < result.settle_time < result.hard_dock_time
    assert set(result.phase) >= {ATTENUATION, RETRACTION, HARD_DOCKED}
    # the platform retracted all the way, and the loads stayed small
    assert np.isclose(result.max_stroke, CaptureConfig().max_stroke, atol=0.005)
    assert result.peak_force < 50.0


def test_momentum_is_conserved_and_energy_dissipated():
    result = _capture([0.0005, 0.075, -0.0004])
    # an exchange of equal and opposite loads at one point
    assert result.momentum_error < 1e-9 * 160.0 * 0.075
    assert result.angular_momentum_error < 1e-8
    # the dampers take energy out until the retraction starts to do work
    before = result.t <= result.settle_time
    energy = result.energy[before]
    assert np.all(np.diff(energy) <= 1e-9 * energy[0])
    # nine tenths of the energy of the contact gone when the motion has settled
    assert energy[-1] < 0.1 * energy[0]


def test_too_slow_a_contact_does_not_latch_and_rebounds():
    result = _capture([0.0, 0.02, 0.0])
    assert result.outcome == "rebound" and not result.captured
    assert result.latch_time is None
    assert result.max_stroke < CaptureConfig().latch_stroke
    # the deputy leaves, slower than it came: the dampers took the difference
    assert -0.02 < result.deputy_velocity[-1, 1] < 0.0


def test_capture_continues_the_simulation_and_its_replay():
    config = make_near_hold_config()
    config.capture.enabled = True
    result = simulate(config)
    assert result.outcome == "docked" and result.capture.outcome == "hard docked"
    assert result.contact_time is not None and result.contact_time <= result.t[-1]
    notes = [note for _, _, note in result.events if note.startswith("capture")]
    assert notes == ["capture: latches engaged", "capture: motion attenuated, retraction", "capture: hard docked"]

    replay = replay_from_result(result)
    labels = [phase["label"] for phase in replay.header["phases"]]
    assert labels[-3:] == ["capture and attenuation", "retraction", "docked"]
    assert replay["t"][-1] > result.t[-1] + 15.0
    assert np.isclose(replay["capture_stroke"].max(), result.capture.max_stroke, atol=1e-6)
    assert replay.summary["capture"]["outcome"] == "hard docked"
    assert all(replay[name].shape[0] == len(replay["t"]) for name in replay.channels)
    assert int(replay["phase"][-1]) == int(Phase.DOCKED)


def test_without_capture_the_run_ends_at_contact():
    result = simulate(make_near_hold_config())
    assert result.capture is None and result.contact_time is not None
