"""
Thruster layout and plume impingement.

The thrusters of the deputy fire in pairs: for each direction of each body
axis, two thrusters on the opposite face, placed diagonally so that their
torques about the geometric center cancel. The force and torque they give
the deputy are those of the ideal thruster set of gnc.actuators (a center
of mass offset still turns the force into a torque); what the layout adds
is where the exhaust goes.

When the deputy brakes toward the chief, its exhaust flows toward the
chief. The plume of a small thruster, far from its exit, is a radial flow
from a point source whose momentum flux falls as the square of the
distance and with the angle from the axis as a power of its cosine:

    p(r, theta) = F (n + 2) / (2 pi r^2) cos^n theta,   theta < 90 deg,

normalized so that the flux through a hemisphere carries the thrust F.
A surface element facing the flow, of area dA and outward normal N,
absorbs the momentum that crosses it and is pushed along the flow with

    dF = p (-u . N) dA u,

u the unit vector from the nozzle. Summed over the faces of the chief and
of its wings, this gives the force and the torque of the plumes on the
chief. The model is the free-molecular limit with full accommodation and
no shadowing of one part of the chief by another; it sizes the effect, as
the drag model sizes drag.

Author: Giovanni Facchinetti, 2026
Reference: Boynton, "Highly Underexpanded Jet Structure," AIAA Journal,
5(9), 1967; Fehse, Automated Rendezvous and Docking of Spacecraft, 7.3
"""

from dataclasses import dataclass

import numpy as np

# the two thrusters of a pair sit at these fractions of the half-sizes of
# the face, on opposite corners
PAIR_OFFSET = 0.72


@dataclass
class ThrusterLayout:
    """
    Positions and force directions of the thrusters, in body axes.

    Attributes
    ----------
    positions : numpy.ndarray, shape (n, 3)
        Exit of each nozzle [m].
    directions : numpy.ndarray, shape (n, 3)
        Unit vector of the force each thruster produces; the exhaust
        leaves the opposite way.
    axis, sign : numpy.ndarray, shape (n,)
        Body axis and sign of the force of each thruster: the thrusters
        with (axis, sign) together deliver the positive or negative force
        commanded on that axis.

    Author: Giovanni Facchinetti, 2026
    """

    positions: np.ndarray
    directions: np.ndarray
    axis: np.ndarray
    sign: np.ndarray

    def thruster_forces(self, force_body):
        """
        Force of each thruster [N] for a force on the body axes: the pair
        of the right sign on each axis shares the force of that axis.
        """

        force_body = np.asarray(force_body, dtype=float)
        component = force_body[self.axis] * self.sign
        count = np.array([np.sum((self.axis == a) & (self.sign == s)) for a, s in zip(self.axis, self.sign)])
        return np.where(component > 0.0, component / count, 0.0)

    def as_dict(self):
        return [{"position": p.tolist(), "direction": d.tolist()} for p, d in zip(self.positions, self.directions)]


def pairs_layout(body_size):
    """
    Twelve thrusters, two per direction of each body axis, on diagonally
    opposite corners of the face from which their exhaust leaves.

    Parameters
    ----------
    body_size : array_like, shape (3,)
        Edges of the body box [m].

    Returns
    -------
    ThrusterLayout

    Author: Giovanni Facchinetti, 2026
    """

    half = 0.5 * np.asarray(body_size, dtype=float)
    positions, directions, axes, signs = [], [], [], []
    for axis in range(3):
        b, c = (axis + 1) % 3, (axis + 2) % 3
        for sign in (1.0, -1.0):
            direction = np.zeros(3)
            direction[axis] = sign
            for corner in (1.0, -1.0):
                position = np.zeros(3)
                position[axis] = -sign * half[axis]
                position[b] = corner * PAIR_OFFSET * half[b]
                position[c] = corner * PAIR_OFFSET * half[c]
                positions.append(position)
                directions.append(direction)
                axes.append(axis)
                signs.append(sign)
    return ThrusterLayout(np.array(positions), np.array(directions), np.array(axes), np.array(signs))


@dataclass
class SurfacePatches:
    """Small flat pieces of the outer surface of a body: centers, outward normals, areas, body axes."""

    centers: np.ndarray
    normals: np.ndarray
    areas: np.ndarray

    def transformed(self, rotation, origin=(0.0, 0.0, 0.0)):
        """The same patches in another frame: x' = R x + origin."""

        rotation = np.asarray(rotation, dtype=float)
        return SurfacePatches(self.centers @ rotation.T + np.asarray(origin, dtype=float),
                              self.normals @ rotation.T, self.areas)


def _rectangle(center, u, v, normal, length_u, length_v, divisions):
    s = (np.arange(divisions) + 0.5) / divisions - 0.5
    a, b = np.meshgrid(s * length_u, s * length_v, indexing="ij")
    centers = center + a.reshape(-1, 1) * u + b.reshape(-1, 1) * v
    count = divisions * divisions
    return centers, np.tile(normal, (count, 1)), np.full(count, length_u * length_v / count)


def surface_patches(shape, divisions=4):
    """
    The outer surface of a spacecraft shape (box and two wings) as
    patches, in body axes: the six faces of the box, and both sides of
    each wing.

    Parameters
    ----------
    shape : ios_mission_planner.sim.config.SpacecraftShape
    divisions : int
        Each face is cut into divisions x divisions patches.

    Returns
    -------
    SurfacePatches

    Author: Giovanni Facchinetti, 2026
    """

    size = np.asarray(shape.body_size, dtype=float)
    centers, normals, areas = [], [], []
    for axis in range(3):
        b, c = (axis + 1) % 3, (axis + 2) % 3
        for sign in (1.0, -1.0):
            normal = np.zeros(3)
            normal[axis] = sign
            u, v = np.eye(3)[b], np.eye(3)[c]
            parts = _rectangle(normal * size[axis] / 2.0, u, v, normal, size[b], size[c], divisions)
            for target, part in zip((centers, normals, areas), parts):
                target.append(part)

    axis = np.asarray(shape.wing_axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    normal = np.asarray(shape.wing_normal, dtype=float)
    normal = normal / np.linalg.norm(normal)
    across = np.cross(normal, axis)
    root = 0.5 * np.abs(axis) @ size + shape.wing_gap
    for side in (1.0, -1.0):
        center = side * axis * (root + shape.wing_length / 2.0)
        for face in (normal, -normal):
            parts = _rectangle(center, axis, across, face, shape.wing_length, shape.wing_width, divisions)
            for target, part in zip((centers, normals, areas), parts):
                target.append(part)

    return SurfacePatches(np.concatenate(centers), np.concatenate(normals), np.concatenate(areas))


@dataclass
class PlumeLoad:
    """Force [N] and torque [N m] of the plumes on a body, and the largest pressure on it [Pa]."""

    force: np.ndarray
    torque: np.ndarray
    max_pressure: float


def plume_load(nozzles, exhausts, thrusts, patches, center=(0.0, 0.0, 0.0), exponent=4.0):
    """
    Force and torque of thruster plumes on the patches of a body.

    Parameters
    ----------
    nozzles : array_like, shape (k, 3)
        Exit of each firing thruster [m].
    exhausts : array_like, shape (k, 3)
        Unit vector along which its exhaust leaves.
    thrusts : array_like, shape (k,)
        Its thrust [N].
    patches : SurfacePatches
        Surface of the body, in the same frame.
    center : array_like, shape (3,)
        Point about which the torque is taken (the center of mass).
    exponent : float
        Exponent n of the cosine law.

    Returns
    -------
    PlumeLoad

    Author: Giovanni Facchinetti, 2026
    """

    nozzles = np.atleast_2d(np.asarray(nozzles, dtype=float))
    exhausts = np.atleast_2d(np.asarray(exhausts, dtype=float))
    thrusts = np.atleast_1d(np.asarray(thrusts, dtype=float))
    active = thrusts > 0.0
    force = np.zeros(3)
    torque = np.zeros(3)
    max_pressure = 0.0
    if not active.any():
        return PlumeLoad(force, torque, 0.0)

    lever = patches.centers - np.asarray(center, dtype=float)
    for nozzle, exhaust, thrust in zip(nozzles[active], exhausts[active], thrusts[active]):
        d = patches.centers - nozzle
        r = np.linalg.norm(d, axis=1)
        u = d / r[:, None]
        cosine = u @ exhaust
        incidence = -np.sum(u * patches.normals, axis=1)
        hit = (cosine > 0.0) & (incidence > 0.0)
        if not hit.any():
            continue
        pressure = thrust * (exponent + 2.0) / (2.0 * np.pi * r[hit] ** 2) * cosine[hit] ** exponent
        element = (pressure * incidence[hit] * patches.areas[hit])[:, None] * u[hit]
        force += element.sum(axis=0)
        torque += np.cross(lever[hit], element).sum(axis=0)
        max_pressure = max(max_pressure, float(np.max(pressure * incidence[hit])))

    return PlumeLoad(force, torque, max_pressure)
