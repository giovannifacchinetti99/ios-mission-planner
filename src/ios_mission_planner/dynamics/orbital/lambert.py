"""
Two-body propagation and Lambert's problem in universal variables.

Far from the chief the linear relative models of the rendezvous chapters
lose their accuracy: at tens of kilometres the curvature of the orbit
alone makes the Clohessy-Wiltshire targeting miss by hundreds of metres.
The far-range guidance therefore works in the inertial frame with the
exact two-body solutions: Kepler's problem, to predict where the chief
will be, and Lambert's problem, to find the transfer that gets the deputy
there in a given time.
"""

import numpy as np


def stumpff(psi):
    """Stumpff functions c2 and c3 of the universal variable psi."""

    if psi > 1e-6:
        s = np.sqrt(psi)
        return (1.0 - np.cos(s)) / psi, (s - np.sin(s)) / s**3
    if psi < -1e-6:
        s = np.sqrt(-psi)
        return (np.cosh(s) - 1.0) / (-psi), (np.sinh(s) - s) / s**3
    return 0.5 - psi / 24.0, 1.0 / 6.0 - psi / 120.0


def kepler_propagate(position, velocity, dt, mu, tol=1e-12, max_iter=60):
    """
    State of a two-body orbit after dt seconds, by Newton's method on the
    universal variable chi and the Lagrange coefficients f and g.

    Parameters
    ----------
    position, velocity : array_like, shape (3,)
        [km, km/s]
    dt : float
        [s], positive or negative.
    mu : float
        [km^3/s^2]

    Returns
    -------
    position, velocity : numpy.ndarray, shape (3,)

    Author: Giovanni Facchinetti, 2026
    Reference: Vallado, Fundamentals of Astrodynamics and Applications,
    algorithm 8
    """

    r0 = np.asarray(position, dtype=float)
    v0 = np.asarray(velocity, dtype=float)
    r0n = np.linalg.norm(r0)
    sqrt_mu = np.sqrt(mu)
    alpha = 2.0 / r0n - (v0 @ v0) / mu
    rv = (r0 @ v0) / sqrt_mu

    if alpha > 1e-9:
        chi = sqrt_mu * dt * alpha
    elif alpha < -1e-9:
        a = 1.0 / alpha
        chi = np.sign(dt) * np.sqrt(-a) * np.log(
            (-2.0 * mu * alpha * dt) / ((r0 @ v0) + np.sign(dt) * np.sqrt(-mu * a) * (1.0 - r0n * alpha)))
    else:
        chi = sqrt_mu * dt / r0n

    for _ in range(max_iter):
        psi = chi * chi * alpha
        c2, c3 = stumpff(psi)
        r = chi * chi * c2 + rv * chi * (1.0 - psi * c3) + r0n * (1.0 - psi * c2)
        step = (sqrt_mu * dt - chi**3 * c3 - rv * chi * chi * c2 - r0n * chi * (1.0 - psi * c3)) / r
        chi += step
        if abs(step) < tol:
            break

    psi = chi * chi * alpha
    c2, c3 = stumpff(psi)
    r = chi * chi * c2 + rv * chi * (1.0 - psi * c3) + r0n * (1.0 - psi * c2)
    f = 1.0 - chi * chi * c2 / r0n
    g = dt - chi**3 * c3 / sqrt_mu
    g_dot = 1.0 - chi * chi * c2 / r
    f_dot = sqrt_mu / (r * r0n) * chi * (psi * c3 - 1.0)
    return f * r0 + g * v0, f_dot * r0 + g_dot * v0


def lambert(position_1, position_2, time_of_flight, mu, normal=(0.0, 0.0, 1.0), tol=1e-8, max_iter=200):
    """
    Lambert's problem: the two-body transfer from one position to another
    in a given time, of less than one revolution, solved with universal
    variables and bisection on psi, which converges for every geometry of
    a single revolution.

    The direction of motion is the one whose angular momentum points to
    the same side as normal (the orbit normal of the chief, for a
    rendezvous), which picks between the short and the long way. The
    transfer angle must not be close to 180 degrees, where the plane of
    the transfer is undetermined.

    Parameters
    ----------
    position_1, position_2 : array_like, shape (3,)
        [km]
    time_of_flight : float
        [s]
    mu : float
        [km^3/s^2]
    normal : array_like, shape (3,)
        Side of the angular momentum of the transfer.

    Returns
    -------
    velocity_1, velocity_2 : numpy.ndarray, shape (3,)
        Velocity at departure and at arrival [km/s].

    Raises
    ------
    ValueError
        If the transfer angle is too close to 0 or 180 degrees, or no
        solution is found.

    Author: Giovanni Facchinetti, 2026
    Reference: Vallado, Fundamentals of Astrodynamics and Applications,
    algorithm 58
    """

    r1 = np.asarray(position_1, dtype=float)
    r2 = np.asarray(position_2, dtype=float)
    r1n, r2n = np.linalg.norm(r1), np.linalg.norm(r2)
    cos_angle = np.clip((r1 @ r2) / (r1n * r2n), -1.0, 1.0)
    angle = np.arccos(cos_angle)
    if np.cross(r1, r2) @ np.asarray(normal, dtype=float) < 0.0:
        angle = 2.0 * np.pi - angle
    if abs(np.sin(angle)) < 1e-6:
        raise ValueError("transfer angle too close to 0 or 180 degrees: the plane of the transfer is undetermined")

    a = np.sin(angle) * np.sqrt(r1n * r2n / (1.0 - cos_angle))
    sqrt_mu = np.sqrt(mu)

    def y_of(psi):
        c2, c3 = stumpff(psi)
        return r1n + r2n + a * (psi * c3 - 1.0) / np.sqrt(c2), c2, c3

    psi_low, psi_high = -4.0 * np.pi, 4.0 * np.pi**2
    psi = 0.0
    for _ in range(max_iter):
        y, c2, c3 = y_of(psi)
        if a > 0.0 and y < 0.0:
            # outside the region where the universal variable is real: move up
            psi_low = psi
            psi = 0.5 * (psi_low + psi_high)
            continue
        chi = np.sqrt(y / c2)
        dt = (chi**3 * c3 + a * np.sqrt(y)) / sqrt_mu
        if abs(dt - time_of_flight) < tol * max(1.0, time_of_flight):
            break
        if dt <= time_of_flight:
            psi_low = psi
        else:
            psi_high = psi
        psi = 0.5 * (psi_low + psi_high)
    else:
        raise ValueError("Lambert's problem did not converge")

    y, _, _ = y_of(psi)
    f = 1.0 - y / r1n
    g = a * np.sqrt(y / mu)
    g_dot = 1.0 - y / r2n
    return (r2 - f * r1) / g, (g_dot * r2 - r1) / g
