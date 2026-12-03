import heyoka as hy
import numpy as np
from conftest import make_near_hold_config

from ios_mission_planner.constants import MU_EARTH, R_EARTH
from ios_mission_planner.dynamics.attitude.determination import quaternion_to_rotation_matrix
from ios_mission_planner.dynamics.orbital.third_body import (
    MU_MOON,
    julian_centuries,
    moon_position,
    moon_position_series,
    shadow_function,
    solar_radiation_acceleration,
    sun_position_series,
    sun_position_series_numpy,
    third_body_acceleration,
)
from ios_mission_planner.illumination.eclipse import illumination_fraction
from ios_mission_planner.illumination.sun import julian_date, sun_position
from ios_mission_planner.sim.simulator import simulate
from ios_mission_planner.sim.truth import TruthModel

RADIUS = R_EARTH + 500.0


def test_moon_position_matches_the_worked_example():
    # Vallado, example 5-3: 1994 April 28, 0:00 UT1
    moon = moon_position(julian_date(1994, 4, 28))
    reference = np.array([-134240.626, -311571.590, -126693.785])
    angle = np.degrees(np.arccos(moon @ reference / np.linalg.norm(moon) / np.linalg.norm(reference)))
    assert angle < 0.01
    assert abs(np.linalg.norm(moon) - np.linalg.norm(reference)) < 5.0


def test_symbolic_series_equal_the_numeric_ones():
    jd = julian_date(2026, 3, 20, 12)
    t0 = float(julian_centuries(jd))
    t = hy.par[0] + hy.time / (86400.0 * 36525.0)
    function = hy.cfunc(list(sun_position_series(t, hy.sin, hy.cos)) + list(moon_position_series(t, hy.sin, hy.cos)),
                        [hy.make_vars("dummy")])
    for elapsed in (0.0, 3600.0, 5.0 * 86400.0):
        values = function(np.array([0.0]), pars=np.array([t0]), time=elapsed)
        expected = np.concatenate([sun_position_series_numpy(jd + elapsed / 86400.0), moon_position(jd + elapsed / 86400.0)])
        # the same series; the time is rounded differently from a Julian date
        assert np.allclose(values, expected, rtol=1e-10, atol=1e-3)
    # the series of the Sun is the one of the illumination module
    assert np.allclose(sun_position_series_numpy(jd), sun_position(jd), rtol=1e-12)


def test_tidal_accelerations_have_their_expected_size():
    jd = julian_date(2026, 3, 20, 12)
    moon = moon_position(jd)
    r = RADIUS * moon / np.linalg.norm(moon)
    a = third_body_acceleration(r, moon, MU_MOON)
    # aligned with the Moon the tidal pull is about 2 mu r / d^3
    d = np.linalg.norm(moon)
    assert np.isclose(np.linalg.norm(a), 2.0 * MU_MOON * RADIUS / d**3, rtol=0.05)
    # and about a millionth of the Earth's gravity
    assert 1e-7 < np.linalg.norm(a) / (MU_EARTH / RADIUS**2) < 1e-6

    sun = sun_position(jd)
    srp = solar_radiation_acceleration(r, sun, 0.02)
    assert np.isclose(np.linalg.norm(srp) * 1e3, 4.56e-6 * 0.02, rtol=0.05)
    assert srp @ sun < 0.0   # away from the Sun


def test_smooth_shadow_follows_the_penumbra():
    sun = sun_position(julian_date(2026, 3, 20, 12))
    s_hat = sun / np.linalg.norm(sun)
    side = np.cross(s_hat, [0.0, 0.0, 1.0])
    side /= np.linalg.norm(side)
    angles = np.deg2rad(np.linspace(95.0, 135.0, 8001))
    positions = RADIUS * (np.cos(angles)[:, None] * s_hat + np.sin(angles)[:, None] * side)
    conical = illumination_fraction(positions, sun, R_EARTH)
    smooth = shadow_function(positions, sun, R_EARTH, 20.0)
    assert smooth[0] > 0.999 and smooth[-1] < 1e-3
    half_conical = angles[np.argmin(np.abs(conical - 0.5))]
    half_smooth = angles[np.argmin(np.abs(smooth - 0.5))]
    # a few kilometres along the orbit
    assert abs(half_conical - half_smooth) * RADIUS < 10.0


def _truth(extended):
    return TruthModel(MU_EARTH, 1.08262668e-3, R_EARTH, 7.2921159e-5, 1e-12, R_EARTH + 450.0, 60.0,
                      0.01, 0.02, np.array([22.0, 25.0, 28.0]), extended=extended)


def _initial_states():
    rng = np.random.default_rng(1)
    chief = np.array([RADIUS, 0.0, 0.0, 0.0, np.sqrt(MU_EARTH / RADIUS) * 0.62, np.sqrt(MU_EARTH / RADIUS) * 0.78])
    deputy = chief + np.concatenate([rng.normal(0, 0.5, 3), rng.normal(0, 1e-4, 3)])
    return chief, deputy


def test_extended_model_reduces_to_the_base_model_with_everything_off():
    chief, deputy = _initial_states()
    base, extended = _truth(None), _truth({"epoch_centuries": 0.26, "chief_mass": 400.0, "chief_inertia": (110, 95, 120)})
    for truth in (base, extended):
        truth.reset(chief, deputy, 160.0, [1, 0, 0, 0], [0.001, 0.0, 0.0])
        for _ in range(60):
            truth.step(60.0)
    assert np.allclose(base.chief_state, extended.chief_state, atol=1e-9, rtol=0.0)
    assert np.allclose(base.deputy_state, extended.deputy_state, atol=1e-9, rtol=0.0)
    assert np.allclose(base.quaternion, extended.quaternion, atol=1e-12)


def test_perturbations_move_the_orbit_by_metres_in_one_orbit():
    chief, deputy = _initial_states()
    parameters = {"epoch_centuries": float(julian_centuries(julian_date(2026, 3, 20, 12))), "chief_mass": 400.0,
                  "chief_inertia": (110, 95, 120), "srp_chief": 0.02, "srp_deputy": 0.025}
    off, on = _truth(dict(parameters)), _truth(dict(parameters, third_body=True, solar_radiation_pressure=True))
    for truth in (off, on):
        truth.reset(chief, deputy, 160.0, [1, 0, 0, 0], [0.0, 0.0, 0.0])
        for _ in range(95):
            truth.step(60.0)
    shift = np.linalg.norm(on.chief_state[:3] - off.chief_state[:3]) * 1e3
    assert 1.0 < shift < 500.0


def test_a_tumbling_chief_keeps_its_momentum_and_energy():
    chief, deputy = _initial_states()
    inertia = np.array([110.0, 95.0, 120.0])
    truth = _truth({"chief_mass": 400.0, "chief_inertia": inertia})
    rate = np.array([0.02, -0.01, 0.015])
    truth.reset(chief, deputy, 160.0, [1, 0, 0, 0], [0, 0, 0], chief_quaternion=[0.9, 0.1, -0.3, 0.2],
                chief_body_rate=rate)

    def momentum_and_energy():
        q, w = truth.chief_quaternion, truth.chief_body_rate
        return quaternion_to_rotation_matrix(q).T @ (inertia * w), 0.5 * w @ (inertia * w)

    h0, e0 = momentum_and_energy()
    for _ in range(120):
        truth.step(5.0)
    h1, e1 = momentum_and_energy()
    assert np.allclose(h0, h1, rtol=1e-9, atol=1e-12)
    assert np.isclose(e0, e1, rtol=1e-9)
    # it really turned
    assert not np.allclose(truth.chief_body_rate, rate, atol=1e-4)


def test_docking_with_the_extended_perturbations():
    config = make_near_hold_config()
    config.environment.solar_radiation_pressure = True
    config.environment.third_body = True
    result = simulate(config)
    reference = simulate(make_near_hold_config())
    assert result.outcome == "docked"
    # the same mission, a slightly different flight
    assert abs(result.total_delta_v - reference.total_delta_v) < 0.05
