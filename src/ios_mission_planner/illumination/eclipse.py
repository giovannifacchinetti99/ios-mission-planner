import numpy as np


def in_eclipse(position, sun_unit, body_radius):
    """
    Whether a spacecraft is in the shadow of the central body, with the
    cylindrical shadow model: the Sun is taken infinitely far, so the
    shadow is a cylinder of the radius of the body, on the side opposite
    to the Sun. The penumbra, a transition of a few seconds in low Earth
    orbit, is neglected.

    Parameters
    ----------
    position : array_like, shape (3,) or (n, 3)
        Position of the spacecraft with respect to the center of the
        body [km].
    sun_unit : array_like, shape (3,) or (n, 3)
        Unit vector toward the Sun.
    body_radius : float
        Radius of the body [km].

    Returns
    -------
    bool or numpy.ndarray of bool

    Author: Giovanni Facchinetti, 2026
    Reference: Vallado, Fundamentals of Astrodynamics and Applications
    """

    position = np.asarray(position, dtype=float)
    sun_unit = np.asarray(sun_unit, dtype=float)

    along = np.sum(position * sun_unit, axis=-1)
    across_sq = np.sum(position * position, axis=-1) - along**2

    return (along < 0.0) & (across_sq < body_radius**2)


def critical_beta(radius, body_radius):
    """
    Beta angle above which a circular orbit of the given radius has no
    eclipse [rad].
    """

    return np.arcsin(body_radius / radius)


def eclipse_fraction_circular(radius, beta, body_radius):
    """
    Fraction of a circular orbit spent in the cylindrical shadow of the
    central body, for a given beta angle.

    Measuring the position along the orbit by the angle u from the point
    opposite to the projection of the Sun on the orbit plane, the
    spacecraft is in shadow while cos(u) > sqrt(1 - (R/a)^2) / cos(beta),
    which is an arc of half-width arccos of that ratio.

    Parameters
    ----------
    radius : float
        Radius of the orbit [km].
    beta : float or numpy.ndarray
        Beta angle [rad].
    body_radius : float
        Radius of the body [km].

    Returns
    -------
    float or numpy.ndarray
        Between 0 and 0.5.

    Author: Giovanni Facchinetti, 2026
    """

    beta = np.asarray(beta, dtype=float)
    ratio = np.sqrt(1.0 - (body_radius / radius) ** 2) / np.maximum(np.cos(beta), 1e-12)

    return np.where(ratio < 1.0, np.arccos(np.clip(ratio, -1.0, 1.0)) / np.pi, 0.0)


SUN_RADIUS_KM = 696000.0


def illumination_fraction(position, sun_position, body_radius, sun_radius=SUN_RADIUS_KM):
    """
    Fraction of the solar disc visible from a spacecraft, with the
    conical shadow model: 1 in full sunlight, 0 in the umbra, and in
    between in the penumbra, where the disc of the central body covers
    part of the disc of the Sun.

    Seen from the spacecraft, the Sun and the body are two discs of
    apparent radii a = asin(R_sun / |r_sun - r|) and b = asin(R / |r|),
    whose centers are an angle c apart. The covered part of the solar
    disc is the area of the intersection of two circles of radii a and b
    at a distance c, taken in the plane, which for discs a fraction of a
    degree across is exact to far better than the brightness of the
    solar limb is uniform. In low Earth orbit the penumbra lasts some ten
    seconds at each crossing of the terminator; the cylindrical model of
    in_eclipse replaces it with a step.

    Parameters
    ----------
    position : array_like, shape (3,) or (n, 3)
        Position of the spacecraft with respect to the center of the
        body [km].
    sun_position : array_like, shape (3,) or (n, 3)
        Position of the Sun with respect to the center of the body [km].
    body_radius : float
        Radius of the body [km].
    sun_radius : float
        Radius of the Sun [km].

    Returns
    -------
    float or numpy.ndarray
        Between 0 and 1.

    Author: Giovanni Facchinetti, 2026
    Reference: Montenbruck, Gill, Satellite Orbits, section 3.4.2
    """

    r = np.asarray(position, dtype=float)
    s = np.asarray(sun_position, dtype=float) - r
    r_norm = np.linalg.norm(r, axis=-1)
    s_norm = np.linalg.norm(s, axis=-1)

    a = np.arcsin(np.clip(sun_radius / s_norm, -1.0, 1.0))
    b = np.arcsin(np.clip(body_radius / r_norm, -1.0, 1.0))
    c = np.arccos(np.clip(np.sum(-r * s, axis=-1) / (r_norm * s_norm), -1.0, 1.0))

    with np.errstate(invalid="ignore", divide="ignore"):
        x = (c**2 + a**2 - b**2) / (2.0 * c)
        y = np.sqrt(np.maximum(a**2 - x**2, 0.0))
        overlap = (a**2 * np.arccos(np.clip(x / a, -1.0, 1.0))
                   + b**2 * np.arccos(np.clip((c - x) / b, -1.0, 1.0)) - c * y)
        partial = 1.0 - overlap / (np.pi * a**2)

    fraction = np.where(
        c >= a + b, 1.0,
        np.where(c <= b - a, 0.0, np.where(c <= a - b, 1.0 - (b / a) ** 2, partial)),
    )
    fraction = np.clip(fraction, 0.0, 1.0)

    return float(fraction) if fraction.ndim == 0 else fraction
