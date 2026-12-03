import numpy as np
from conftest import make_near_hold_config

from ios_mission_planner.sim.config import SpacecraftShape
from ios_mission_planner.sim.plume import SurfacePatches, pairs_layout, plume_load, surface_patches
from ios_mission_planner.sim.simulator import simulate


def _plane(distance, half, divisions):
    """A square plate facing a nozzle at the origin that fires along +z."""

    s = (np.arange(divisions) + 0.5) / divisions * 2.0 * half - half
    x, y = np.meshgrid(s, s, indexing="ij")
    centers = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, distance)])
    normals = np.tile([0.0, 0.0, -1.0], (x.size, 1))
    return SurfacePatches(centers, normals, np.full(x.size, (2.0 * half / divisions) ** 2))


def test_a_large_plate_catches_the_whole_thrust():
    for exponent in (2.0, 4.0, 8.0):
        load = plume_load([[0.0, 0.0, 0.0]], [[0.0, 0.0, 1.0]], [1.5], _plane(1.0, 20.0, 400), exponent=exponent)
        assert np.isclose(load.force[2], 1.5, rtol=0.01)
        assert np.allclose(load.force[:2], 0.0, atol=1e-9)
        # the peak pressure is on the axis, F (n + 2) / (2 pi r^2); the
        # patches nearest to it are 7 cm off the axis
        assert np.isclose(load.max_pressure, 1.5 * (exponent + 2.0) / (2.0 * np.pi), rtol=0.04)


def test_pressure_falls_with_the_square_of_the_distance_and_needs_a_facing_surface():
    patch = lambda z, normal: SurfacePatches(np.array([[0.0, 0.0, z]]), np.array([normal]), np.array([1e-4]))
    near = plume_load([[0, 0, 0]], [[0, 0, 1]], [1.0], patch(2.0, [0, 0, -1.0]))
    far = plume_load([[0, 0, 0]], [[0, 0, 1]], [1.0], patch(4.0, [0, 0, -1.0]))
    assert np.isclose(near.force[2] / far.force[2], 4.0)
    # behind the nozzle, or seen from the back: nothing
    assert np.allclose(plume_load([[0, 0, 0]], [[0, 0, 1]], [1.0], patch(-2.0, [0, 0, 1.0])).force, 0.0)
    assert np.allclose(plume_load([[0, 0, 0]], [[0, 0, 1]], [1.0], patch(2.0, [0, 0, 1.0])).force, 0.0)
    # no thrust, no load
    assert np.allclose(plume_load([[0, 0, 0]], [[0, 0, 1]], [0.0], patch(2.0, [0, 0, -1.0])).force, 0.0)


def test_pairs_deliver_the_force_without_torque():
    layout = pairs_layout([0.96, 0.8, 0.8])
    assert len(layout.positions) == 12
    command = np.array([0.7, -1.2, 0.3])
    forces = layout.thruster_forces(command)
    total = (forces[:, None] * layout.directions).sum(axis=0)
    torque = np.cross(layout.positions, forces[:, None] * layout.directions).sum(axis=0)
    assert np.allclose(total, command)
    assert np.allclose(torque, 0.0, atol=1e-12)
    # each thruster is on the face its exhaust leaves from
    for position, direction in zip(layout.positions, layout.directions):
        axis = int(np.argmax(np.abs(direction)))
        assert np.isclose(position[axis], -direction[axis] * [0.48, 0.4, 0.4][axis])


def test_the_surface_of_a_shape_has_the_right_area():
    shape = SpacecraftShape()
    patches = surface_patches(shape, divisions=3)
    box = 2.0 * (1.7 * 1.8 + 1.8 * 1.7 + 1.7 * 1.7)
    wings = 2.0 * 2.0 * 3.4 * 1.3
    assert np.isclose(patches.areas.sum(), box + wings)
    assert np.allclose(np.linalg.norm(patches.normals, axis=1), 1.0)


def test_plumes_load_the_chief_only_when_the_deputy_brakes_toward_it():
    config = make_near_hold_config()
    config.deputy.thrusters.plume_impingement = True
    result = simulate(config)
    assert result.outcome == "docked"
    loaded = np.linalg.norm(result.plume_force, axis=1) > 0.0
    assert loaded.any()
    # the deputy closes along its +x axis: firing +x alone sends the
    # exhaust away from the chief and loads nothing; braking (-x) sends it
    # at the chief, and so can lateral firings, at the wings, from close by
    only_forward = (result.thrust[:, 0] > 0.0) & np.all(result.thrust[:, 1:] == 0.0, axis=1)
    assert only_forward.any() and not loaded[only_forward].any()
    braking = (result.thrust[:, 0] < 0.0) & np.all(result.thrust[:, 1:] == 0.0, axis=1) & (result.port_axial < 5.0)
    assert loaded[braking].all()
    # a braking plume pushes the chief away from the deputy, along +y in LVLH
    assert np.all(result.plume_force[braking, 1] > 0.0)
    assert result.plume_pressure.max() < 1.0
