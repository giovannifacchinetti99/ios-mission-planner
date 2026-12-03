"""
Perturbations from the Sun and the Moon: their gravity on a spacecraft in
Earth orbit, and the pressure of sunlight.

The positions of the Sun and the Moon come from the low-precision series of
the Astronomical Almanac, as functions of time with nothing to look up:
written once, they are evaluated with NumPy to check them and turned into
heyoka expressions of the time to be integrated with the truth model. Their
accuracy (0.01 degrees for the Sun, some 0.3 degrees and 1300 km for the
Moon) is far beyond what these accelerations need: an error of 0.3 degrees in
the direction of the Moon changes its pull on a spacecraft in low orbit by a
fraction of a percent of a quantity that is itself a millionth of gravity.

Time enters as T, Julian centuries of 36525 days from J2000.0. The series
are written for terrestrial time; using UTC instead shifts them by about a
minute, which moves the Moon by 0.01 degrees.
"""

import math

import numpy as np

AU_KM = 149597870.7
MU_SUN = 1.32712440018e11      # [km^3/s^2]
MU_MOON = 4902.800066           # [km^3/s^2]
SOLAR_PRESSURE_1AU = 4.56e-6    # radiation pressure on an absorbing surface at 1 AU [N/m^2]
R_EARTH_KM = 6378.137

_DEG = math.pi / 180.0


def sun_position_series(t, sin, cos):
    """
    Position of the Sun from the center of the Earth [km], equatorial
    axes, from the mean longitude and anomaly with two terms of the
    equation of the center. sin and cos are the functions to use: those
    of NumPy, or of heyoka for an expression.

    Author: Giovanni Facchinetti, 2026
    Reference: Vallado, Fundamentals of Astrodynamics and Applications,
    algorithm 29; The Astronomical Almanac
    """

    mean_anomaly = (357.5291092 + 35999.05034 * t) * _DEG
    mean_longitude = (280.460 + 36000.771 * t) * _DEG
    longitude = mean_longitude + (1.914666471 * sin(mean_anomaly) + 0.019994643 * sin(2.0 * mean_anomaly)) * _DEG
    distance = AU_KM * (1.000140612 - 0.016708617 * cos(mean_anomaly) - 0.000139589 * cos(2.0 * mean_anomaly))
    obliquity = (23.439291 - 0.0130042 * t) * _DEG
    return (distance * cos(longitude),
            distance * cos(obliquity) * sin(longitude),
            distance * sin(obliquity) * sin(longitude))


def moon_position_series(t, sin, cos):
    """
    Position of the Moon from the center of the Earth [km], equatorial
    axes: ecliptic longitude and latitude to six and four terms, and the
    distance from the horizontal parallax.

    Author: Giovanni Facchinetti, 2026
    Reference: Vallado, Fundamentals of Astrodynamics and Applications,
    algorithm 31
    """

    def s(a, b):
        return sin((a + b * t) * _DEG)

    def c(a, b):
        return cos((a + b * t) * _DEG)

    longitude = (218.32 + 481267.8813 * t + 6.29 * s(134.9, 477198.85) - 1.27 * s(259.2, -413335.38)
                 + 0.66 * s(235.7, 890534.23) + 0.21 * s(269.9, 954397.70) - 0.19 * s(357.5, 35999.05)
                 - 0.11 * s(186.6, 966404.05)) * _DEG
    latitude = (5.13 * s(93.3, 483202.03) + 0.28 * s(228.2, 960400.87) - 0.28 * s(318.3, 6003.18)
                - 0.17 * s(217.6, -407332.20)) * _DEG
    parallax = (0.9508 + 0.0518 * c(134.9, 477198.85) + 0.0095 * c(259.2, -413335.38)
                + 0.0078 * c(235.7, 890534.23) + 0.0028 * c(269.9, 954397.70)) * _DEG
    obliquity = (23.439291 - 0.0130042 * t) * _DEG
    distance = R_EARTH_KM / sin(parallax)
    cl, sl = cos(latitude), sin(latitude)
    return (distance * cl * cos(longitude),
            distance * (cos(obliquity) * cl * sin(longitude) - sin(obliquity) * sl),
            distance * (sin(obliquity) * cl * sin(longitude) + cos(obliquity) * sl))


def julian_centuries(jd):
    return (np.asarray(jd, dtype=float) - 2451545.0) / 36525.0


def moon_position(jd):
    """Position of the Moon [km] at a Julian date (NumPy). See moon_position_series."""

    return np.stack(moon_position_series(julian_centuries(jd), np.sin, np.cos), axis=-1)


def sun_position_series_numpy(jd):
    """Position of the Sun [km] at a Julian date (NumPy). See sun_position_series."""

    return np.stack(sun_position_series(julian_centuries(jd), np.sin, np.cos), axis=-1)


def third_body_acceleration(position, body, mu):
    """
    Perturbing acceleration of a third body on a spacecraft in orbit about
    the Earth: the difference between its pull on the spacecraft and on
    the Earth,

        a = mu [ (s - r) / |s - r|^3 - s / |s|^3 ],

    with r the position of the spacecraft and s that of the body, both
    from the center of the Earth.

    Parameters
    ----------
    position, body : array_like, shape (3,) or (n, 3)
        [km]
    mu : float
        Gravitational parameter of the body [km^3/s^2].

    Returns
    -------
    numpy.ndarray
        [km/s^2]

    Author: Giovanni Facchinetti, 2026
    Reference: Montenbruck, Gill, Satellite Orbits, section 3.3
    """

    r = np.asarray(position, dtype=float)
    s = np.asarray(body, dtype=float)
    d = s - r
    return mu * (d / np.linalg.norm(d, axis=-1, keepdims=True) ** 3 - s / np.linalg.norm(s, axis=-1, keepdims=True) ** 3)


def shadow_function(position, sun, body_radius, width):
    """
    Smooth version of the cylindrical shadow: 1 in sunlight, 0 in the
    shadow, with a transition of about width kilometres across the edge
    of the cylinder, where the penumbra is. A step would stop an adaptive
    integrator at every crossing; this function is smooth everywhere, so
    the Taylor integrator of the truth model steps over the penumbra like
    over any other part of the orbit.

        nu = 1 - b (1 - e),  b = (1 - tanh(p / 50 km)) / 2,
                             e = (1 + tanh((d - R) / width)) / 2,

    with p the component of the position along the direction of the Sun
    and d its distance from the axis of the shadow. b is one behind the
    Earth and zero in front of it, e is one outside the cylinder.

    Author: Giovanni Facchinetti, 2026
    """

    r = np.asarray(position, dtype=float)
    u = np.asarray(sun, dtype=float)
    u = u / np.linalg.norm(u, axis=-1, keepdims=True)
    p = np.sum(r * u, axis=-1)
    d = np.sqrt(np.maximum(np.sum(r * r, axis=-1) - p * p, 0.0))
    behind = 0.5 * (1.0 - np.tanh(p / 50.0))
    outside = 0.5 * (1.0 + np.tanh((d - body_radius) / width))
    return 1.0 - behind * (1.0 - outside)


def solar_radiation_acceleration(position, sun, area_to_mass, shadow=1.0, pressure=SOLAR_PRESSURE_1AU):
    """
    Acceleration of the pressure of sunlight on a spacecraft modelled as a
    sphere (the cannonball model): along the line from the Sun, inversely
    proportional to the square of the distance from it,

        a = - nu P (AU / |s - r|)^2 (Cr A / m) (s - r) / |s - r|.

    Parameters
    ----------
    position, sun : array_like, shape (3,)
        Positions of the spacecraft and of the Sun from the Earth [km].
    area_to_mass : float
        Reflectivity coefficient times area over mass, Cr A / m [m^2/kg].
    shadow : float
        Fraction of the sunlight that reaches the spacecraft.
    pressure : float
        Radiation pressure at 1 AU on an absorbing surface [N/m^2].

    Returns
    -------
    numpy.ndarray, shape (3,)
        [km/s^2]

    Author: Giovanni Facchinetti, 2026
    Reference: Montenbruck, Gill, Satellite Orbits, section 3.4
    """

    d = np.asarray(sun, dtype=float) - np.asarray(position, dtype=float)
    distance = np.linalg.norm(d)
    return -1e-3 * shadow * pressure * (AU_KM / distance) ** 2 * area_to_mass * d / distance
