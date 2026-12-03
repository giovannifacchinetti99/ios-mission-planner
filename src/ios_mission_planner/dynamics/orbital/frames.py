import numpy as np

from ios_mission_planner.constants import OMEGA_EARTH


def greenwich_mean_sidereal_time(jd):
    """
    Greenwich mean sidereal time: the angle between the vernal equinox and
    the Greenwich meridian, measured eastward in the equatorial plane, with
    the IAU 1982 expression in the Julian centuries of UT1 from J2000.0.

    UTC is used in place of UT1. The two differ by less than 0.9 s, which
    turns the Earth by less than 4 arcseconds, some 100 m at the equator:
    invisible in a picture of the Earth, and irrelevant to a relative
    mission, whose dynamics do not depend on where the ground is.

    Parameters
    ----------
    jd : float or numpy.ndarray
        Julian date.

    Returns
    -------
    float or numpy.ndarray
        Angle in [0, 2 pi) [rad].

    Author: Giovanni Facchinetti, 2026
    Reference: Vallado, Fundamentals of Astrodynamics and Applications,
    equation 3-47 and example 3-5
    """

    t = (np.asarray(jd, dtype=float) - 2451545.0) / 36525.0
    seconds = (67310.54841 + (876600.0 * 3600.0 + 8640184.812866) * t
               + 0.093104 * t**2 - 6.2e-6 * t**3)
    angle = np.mod(seconds, 86400.0) / 240.0          # 240 s of time per degree
    angle = np.mod(np.deg2rad(angle), 2.0 * np.pi)
    return float(angle) if np.ndim(angle) == 0 else angle


def inertial_to_earth_fixed(jd, gmst0=None, elapsed=0.0, rate=OMEGA_EARTH):
    """
    Rotation matrix from the Earth-centered inertial frame to the
    Earth-fixed frame, about the polar axis by the sidereal angle; polar
    motion, precession and nutation are neglected.

    Parameters
    ----------
    jd : float
        Julian date of the epoch.
    gmst0 : float, optional
        Sidereal angle at the epoch, if already known [rad].
    elapsed : float
        Time since the epoch [s]; the angle grows at the rotation rate.
    rate : float
        Rotation rate of the Earth [rad/s].

    Returns
    -------
    numpy.ndarray, shape (3, 3)

    Author: Giovanni Facchinetti, 2026
    """

    theta = (greenwich_mean_sidereal_time(jd) if gmst0 is None else gmst0) + rate * elapsed
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])


def geodetic_subpoint(position_eci, jd, elapsed=0.0):
    """
    Spherical latitude and longitude of the point under a spacecraft
    [rad], from its inertial position.

    Author: Giovanni Facchinetti, 2026
    """

    r = inertial_to_earth_fixed(jd, elapsed=elapsed) @ np.asarray(position_eci, dtype=float)
    return np.arctan2(r[2], np.hypot(r[0], r[1])), np.arctan2(r[1], r[0])
