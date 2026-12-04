import numpy as np

from ios_mission_planner.constants import MU_EARTH
from ios_mission_planner.dynamics.orbital.lambert import kepler_propagate, lambert
from ios_mission_planner.gnc.far_range import inertial_to_relative, relative_to_inertial
from ios_mission_planner.gnc.mission_manager import Phase
from ios_mission_planner.sim.config import SimulationConfig
from ios_mission_planner.sim.simulator import simulate


def test_lambert_and_kepler_match_the_worked_examples():
    # Vallado, example 7-5
    v1, v2 = lambert([15945.34, 0.0, 0.0], [12214.83899, 10249.46731, 0.0], 76.0 * 60.0, MU_EARTH)
    assert np.allclose(v1, [2.058913, 2.915965, 0.0], atol=2e-6)
    assert np.allclose(v2, [-3.451565, 0.910315, 0.0], atol=2e-6)
    # Vallado, example 2-4
    r, v = kepler_propagate([1131.340, -2282.343, 6672.423], [-5.64305, 4.30333, 2.42879], 40.0 * 60.0, MU_EARTH)
    assert np.allclose(r, [-4219.7527, 4363.0292, -3958.7666], atol=1e-3)
    assert np.allclose(v, [3.689866, -1.916735, -6.112511], atol=1e-6)


def test_a_lambert_transfer_flown_with_kepler_reaches_its_target():
    rng = np.random.default_rng(5)
    for _ in range(20):
        r1 = rng.normal(size=3)
        r1 *= rng.uniform(6800.0, 9000.0) / np.linalg.norm(r1)
        r2 = rng.normal(size=3)
        r2 *= rng.uniform(6800.0, 9000.0) / np.linalg.norm(r2)
        angle = np.degrees(np.arccos(r1 @ r2 / np.linalg.norm(r1) / np.linalg.norm(r2)))
        if not 10.0 < angle < 170.0:
            continue
        time_of_flight = rng.uniform(1500.0, 4000.0)
        v1, v2 = lambert(r1, r2, time_of_flight, MU_EARTH, normal=np.cross(r1, r2))
        r, v = kepler_propagate(r1, v1, time_of_flight, MU_EARTH)
        assert np.allclose(r, r2, atol=1e-5)
        assert np.allclose(v, v2, atol=1e-8)
        # and back
        r, v = kepler_propagate(r2, v2, -time_of_flight, MU_EARTH)
        assert np.allclose(r, r1, atol=1e-5)


def test_relative_states_convert_both_ways():
    chief = np.array([6878.0, 0.0, 0.0, 0.0, 4.7, 5.9])
    relative = np.array([-6000.0, -70000.0, 120.0, 0.4, 9.5, -0.02])
    assert np.allclose(inertial_to_relative(chief, relative_to_inertial(chief, relative)), relative, atol=1e-6)


def test_the_far_range_brings_the_deputy_from_its_parking_orbit_to_docking():
    config = SimulationConfig(seed=2)
    config.far_range.enabled = True
    config.max_duration = 30000.0
    result = simulate(config)

    assert result.outcome == "docked"
    flown = [int(p) for p in dict.fromkeys(result.phase)]
    assert flown[:3] == [int(Phase.PHASING), int(Phase.HOMING), int(Phase.HOLD_FAR)]
    # it started tens of kilometres behind and below the chief
    assert result.relative_state[0, 1] < -60000.0 and result.relative_state[0, 0] < -5000.0
    arrival = [note for _, _, note in result.events if note.startswith("arrival at S1")]
    assert len(arrival) == 1
    distance = float(arrival[0].split(",")[1].split()[0])
    assert distance < 60.0
    # GNSS navigation keeps the far-range estimate within tens of metres
    far = np.isin(result.phase, [int(Phase.PHASING), int(Phase.HOMING)])
    error = np.linalg.norm(result.relative_state[far, :3] - result.relative_estimate[far, :3], axis=1)
    assert np.percentile(error, 95) < 30.0
    # and the covariance is honest: the error of the receiver is correlated over
    # minutes, and a filter that took each measurement as independent would
    # shrink its bound far below the error it cannot see
    axes_error = result.relative_state[far, :3] - result.relative_estimate[far, :3]
    assert np.mean(np.all(np.abs(axes_error) <= 3.0 * result.relative_std[far, :3], axis=1)) > 0.99
    # the velocity change of the far range is a few metres per second
    assert 2.0 < result.delta_v_by_phase()["homing to S1"] < 10.0
