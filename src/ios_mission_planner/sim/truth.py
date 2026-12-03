import copy

import heyoka as hy
import numpy as np

from ios_mission_planner.dynamics.attitude.rigid_body import quaternion_kinematics_symbolic
from ios_mission_planner.dynamics.orbital.drag import drag_acceleration_symbolic
from ios_mission_planner.dynamics.orbital.perturbations import j2_acceleration_symbolic
from ios_mission_planner.dynamics.orbital.third_body import (
    AU_KM,
    MU_MOON,
    MU_SUN,
    moon_position_series,
    sun_position_series,
)
from ios_mission_planner.dynamics.orbital.two_body import two_body_acceleration_symbolic

N_STATES = 23
N_PARS = 23

# slices of the state vector
CHIEF_R = slice(0, 3)
CHIEF_V = slice(3, 6)
DEPUTY_R = slice(6, 9)
DEPUTY_V = slice(9, 12)
DEPUTY_MASS = 12
DEPUTY_Q = slice(13, 17)
DEPUTY_W = slice(17, 20)
WHEEL_H = slice(20, 23)

# slices of the runtime parameter vector
PAR_MU, PAR_J2, PAR_R_EQ = 0, 1, 2
PAR_BC_CHIEF, PAR_BC_DEPUTY = 3, 4
PAR_RHO0, PAR_R0, PAR_SCALE_HEIGHT, PAR_OMEGA_BODY = 5, 6, 7, 8
PAR_THRUST = slice(9, 12)
PAR_MDOT = 12
PAR_INERTIA = slice(13, 16)
PAR_WHEEL_TORQUE = slice(16, 19)
PAR_EXTERNAL_TORQUE = slice(19, 22)
PAR_GRAVITY_GRADIENT = 22

# extended model: the base state plus the attitude and body rate of the chief
N_STATES_EXTENDED = 30
CHIEF_Q = slice(23, 27)
CHIEF_W = slice(27, 30)

# parameters of the extended model, after those of the base model
PAR_SRP = 23                     # switch of the solar radiation pressure (0 or 1)
PAR_SRP_PRESSURE = 24            # radiation pressure at 1 AU [N/m^2]
PAR_SRP_CHIEF = 25               # Cr A / m of the chief [m^2/kg]
PAR_SRP_DEPUTY = 26              # Cr A / m of the deputy [m^2/kg]
PAR_THIRD_BODY = 27              # switch of the gravity of the Sun and the Moon (0 or 1)
PAR_EPOCH = 28                   # Julian centuries from J2000.0 at time zero
PAR_CHIEF_FORCE = slice(29, 32)  # external force on the chief, inertial axes [N]
PAR_CHIEF_MASS = 32              # [kg]
PAR_CHIEF_INERTIA = slice(33, 36)
PAR_CHIEF_TORQUE = slice(36, 39)  # external torque on the chief, body axes [N m]
PAR_SHADOW_WIDTH = 39            # width of the edge of the shadow [km]
N_PARS_EXTENDED = 40


def docking_truth_dynamics_symbolic():
    """
    Six-degree-of-freedom truth model of a docking mission, as a symbolic
    heyoka ODE system: the absolute orbits of the chief and of the deputy,
    and the mass, attitude, body rate and reaction-wheel momentum of the
    deputy, all integrated together.

    Both spacecraft feel two-body gravity, J2 and atmospheric drag, each
    with its own ballistic coefficient, so the relative motion contains
    the nonlinearity, the eccentricity induced by J2 and the differential
    drag that the linear model used on board ignores. The deputy also
    feels its thrust, commanded in the body frame and rotated to the
    inertial frame by its actual attitude, so that a pointing error
    becomes a thrust direction error. Its attitude obeys Euler's equations
    with reaction wheels,

        I w_dot = tau_w + tau_ext + tau_gg - w x (I w + h_w),
        h_w_dot = -tau_w,

    where tau_w is the torque the wheels apply to the body, h_w the
    angular momentum stored in the wheels (body frame, wheels along the
    principal axes), tau_ext an external disturbance torque and tau_gg the
    gravity-gradient torque 3 mu / r^5 (r_b x I r_b), switched by a
    parameter.

    State vector (23): chief position and velocity [km, km/s] (0:6),
    deputy position and velocity [km, km/s] (6:12), deputy mass [kg]
    (12), deputy quaternion from inertial to body, scalar first (13:17),
    deputy body rate [rad/s] (17:20), wheel momentum [N m s] (20:23).

    Runtime parameters (23): par[0] = mu, par[1] = j2, par[2] = r_eq,
    par[3] = ballistic coefficient of the chief, par[4] = of the deputy
    [m^2/kg], par[5:8] = rho0, r0, scale_height of the exponential
    atmosphere, par[8] = rotation rate of the central body, par[9:12] =
    thrust in the body frame [N], par[12] = propellant mass flow [kg/s],
    par[13:16] = principal moments of inertia [kg m^2], par[16:19] =
    wheel torque on the body [N m], par[19:22] = external torque on the
    body [N m], par[22] = gravity-gradient switch (0 or 1). Setting j2 or
    rho0 to zero removes the corresponding perturbation.

    Thrust, mass flow and torques are meant to be held constant over one
    control step and changed between steps.

    Returns
    -------
    list[tuple[heyoka.expression, heyoka.expression]]

    Author: Giovanni Facchinetti, 2026
    Reference: Markley, Crassidis, Fundamentals of Spacecraft Attitude
    Determination and Control; Vallado, Fundamentals of Astrodynamics and
    Applications
    """

    xc, yc, zc, vxc, vyc, vzc = hy.make_vars("xc", "yc", "zc", "vxc", "vyc", "vzc")
    xd, yd, zd, vxd, vyd, vzd = hy.make_vars("xd", "yd", "zd", "vxd", "vyd", "vzd")
    m = hy.make_vars("m")
    q0, q1, q2, q3 = hy.make_vars("q0", "q1", "q2", "q3")
    wx, wy, wz = hy.make_vars("wx", "wy", "wz")
    hx, hy_, hz = hy.make_vars("hx", "hy", "hz")

    mu, j2, r_eq = hy.par[PAR_MU], hy.par[PAR_J2], hy.par[PAR_R_EQ]
    bc_c, bc_d = hy.par[PAR_BC_CHIEF], hy.par[PAR_BC_DEPUTY]
    rho0, r0, scale_height = hy.par[PAR_RHO0], hy.par[PAR_R0], hy.par[PAR_SCALE_HEIGHT]
    omega_body = hy.par[PAR_OMEGA_BODY]
    fx, fy, fz = hy.par[9], hy.par[10], hy.par[11]
    mdot = hy.par[PAR_MDOT]
    ix, iy, iz = hy.par[13], hy.par[14], hy.par[15]
    twx, twy, twz = hy.par[16], hy.par[17], hy.par[18]
    tex, tey, tez = hy.par[19], hy.par[20], hy.par[21]
    gg = hy.par[PAR_GRAVITY_GRADIENT]

    def natural_acceleration(x, y, z, vx, vy, vz, bc):
        a2b = two_body_acceleration_symbolic(x, y, z, mu)
        aj2 = j2_acceleration_symbolic(x, y, z, mu, j2, r_eq)
        adr = drag_acceleration_symbolic(x, y, z, vx, vy, vz, bc, rho0, r0, scale_height, omega_body)
        return tuple(a + b + c for a, b, c in zip(a2b, aj2, adr))

    axc, ayc, azc = natural_acceleration(xc, yc, zc, vxc, vyc, vzc, bc_c)
    axd, ayd, azd = natural_acceleration(xd, yd, zd, vxd, vyd, vzd, bc_d)

    # inertial-to-body rotation matrix of the deputy, same convention as
    # dynamics.attitude.determination.quaternion_to_rotation_matrix
    r11 = 1.0 - 2.0 * (q2 * q2 + q3 * q3)
    r12 = 2.0 * (q1 * q2 + q0 * q3)
    r13 = 2.0 * (q1 * q3 - q0 * q2)
    r21 = 2.0 * (q1 * q2 - q0 * q3)
    r22 = 1.0 - 2.0 * (q1 * q1 + q3 * q3)
    r23 = 2.0 * (q2 * q3 + q0 * q1)
    r31 = 2.0 * (q1 * q3 + q0 * q2)
    r32 = 2.0 * (q2 * q3 - q0 * q1)
    r33 = 1.0 - 2.0 * (q1 * q1 + q2 * q2)

    # thrust: body to inertial is the transpose; N / kg = m/s^2, 1e-3 to km/s^2
    atx = 1e-3 * (r11 * fx + r21 * fy + r31 * fz) / m
    aty = 1e-3 * (r12 * fx + r22 * fy + r32 * fz) / m
    atz = 1e-3 * (r13 * fx + r23 * fy + r33 * fz) / m

    # gravity-gradient torque, from the deputy position in body axes
    rbx = r11 * xd + r12 * yd + r13 * zd
    rby = r21 * xd + r22 * yd + r23 * zd
    rbz = r31 * xd + r32 * yd + r33 * zd
    rd5 = (xd * xd + yd * yd + zd * zd) ** 2.5
    gg_factor = gg * 3.0 * mu / rd5
    tggx = gg_factor * (iz - iy) * rby * rbz
    tggy = gg_factor * (ix - iz) * rbz * rbx
    tggz = gg_factor * (iy - ix) * rbx * rby

    # total angular momentum in the body frame
    lx = ix * wx + hx
    ly = iy * wy + hy_
    lz = iz * wz + hz

    wx_dot = (twx + tex + tggx - (wy * lz - wz * ly)) / ix
    wy_dot = (twy + tey + tggy - (wz * lx - wx * lz)) / iy
    wz_dot = (twz + tez + tggz - (wx * ly - wy * lx)) / iz

    q0_dot, q1_dot, q2_dot, q3_dot = quaternion_kinematics_symbolic(q0, q1, q2, q3, wx, wy, wz)

    return [
        (xc, vxc), (yc, vyc), (zc, vzc),
        (vxc, axc), (vyc, ayc), (vzc, azc),
        (xd, vxd), (yd, vyd), (zd, vzd),
        (vxd, axd + atx), (vyd, ayd + aty), (vzd, azd + atz),
        (m, -mdot),
        (q0, q0_dot), (q1, q1_dot), (q2, q2_dot), (q3, q3_dot),
        (wx, wx_dot), (wy, wy_dot), (wz, wz_dot),
        (hx, -twx), (hy_, -twy), (hz, -twz),
    ]


def extended_truth_dynamics_symbolic():
    """
    The truth model of docking_truth_dynamics_symbolic with the
    perturbations that matter for long arcs and for absolute orbits, and
    with the attitude of the chief, each switched by a parameter:

    - the gravity of the Sun and the Moon, as third-body accelerations on
      both spacecraft, with their positions given by the low-precision
      series of dynamics.orbital.third_body written as functions of the
      time of the integrator;
    - the pressure of sunlight on both spacecraft, in the cannonball
      model, switched off in the shadow of the Earth by the smooth shadow
      function of the same module;
    - an external force on the chief, such as the plumes of the deputy;
    - the attitude of the chief, a free rigid body under an external
      torque: a cooperative chief ignores it (its attitude is held by its
      own control), a tumbling chief is defined by it.

    State vector (30): the 23 of the base model, then the quaternion of
    the chief from inertial to body, scalar first (23:27), and its body
    rate [rad/s] (27:30).

    Runtime parameters (40): the 23 of the base model, then
    par[23] = switch of the radiation pressure, par[24] = radiation
    pressure at 1 AU [N/m^2], par[25:27] = Cr A / m of the chief and of
    the deputy [m^2/kg], par[27] = switch of the third bodies, par[28] =
    Julian centuries from J2000.0 at time zero, par[29:32] = external
    force on the chief in inertial axes [N], par[32] = mass of the chief
    [kg], par[33:36] = its principal moments of inertia [kg m^2],
    par[36:39] = external torque on it in body axes [N m], par[39] =
    width of the edge of the shadow [km].

    Returns
    -------
    list[tuple[heyoka.expression, heyoka.expression]]

    Author: Giovanni Facchinetti, 2026
    Reference: Montenbruck, Gill, Satellite Orbits, chapter 3
    """

    base = docking_truth_dynamics_symbolic()
    xc, yc, zc = (base[k][0] for k in range(3))
    xd, yd, zd = (base[k][0] for k in range(6, 9))

    t = hy.par[PAR_EPOCH] + hy.time / (86400.0 * 36525.0)
    sun = sun_position_series(t, hy.sin, hy.cos)
    moon = moon_position_series(t, hy.sin, hy.cos)
    sun_norm2 = sun[0] * sun[0] + sun[1] * sun[1] + sun[2] * sun[2]
    moon_norm2 = moon[0] * moon[0] + moon[1] * moon[1] + moon[2] * moon[2]
    sun_norm = hy.sqrt(sun_norm2)

    def perturbation(x, y, z, area_to_mass):
        r = (x, y, z)
        accelerations = [0.0, 0.0, 0.0]
        for body, norm2, mu in ((sun, sun_norm2, MU_SUN), (moon, moon_norm2, MU_MOON)):
            d = [b - c for b, c in zip(body, r)]
            d3 = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) ** 1.5
            b3 = norm2 ** 1.5
            for k in range(3):
                accelerations[k] = accelerations[k] + hy.par[PAR_THIRD_BODY] * mu * (d[k] / d3 - body[k] / b3)

        # smooth cylindrical shadow, see third_body.shadow_function
        along = (x * sun[0] + y * sun[1] + z * sun[2]) / sun_norm
        across = hy.sqrt(x * x + y * y + z * z - along * along)
        behind = 0.5 * (1.0 - hy.tanh(along / 50.0))
        outside = 0.5 * (1.0 + hy.tanh((across - hy.par[PAR_R_EQ]) / hy.par[PAR_SHADOW_WIDTH]))
        light = 1.0 - behind * (1.0 - outside)
        d = [b - c for b, c in zip(sun, r)]
        distance2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2]
        distance = hy.sqrt(distance2)
        factor = (-1e-3 * hy.par[PAR_SRP] * hy.par[PAR_SRP_PRESSURE] * area_to_mass * light
                  * (AU_KM * AU_KM) / distance2 / distance)
        return [accelerations[k] + factor * d[k] for k in range(3)]

    chief_extra = perturbation(xc, yc, zc, hy.par[PAR_SRP_CHIEF])
    deputy_extra = perturbation(xd, yd, zd, hy.par[PAR_SRP_DEPUTY])
    force = [hy.par[29], hy.par[30], hy.par[31]]
    for k in range(3):
        chief_extra[k] = chief_extra[k] + 1e-3 * force[k] / hy.par[PAR_CHIEF_MASS]

    equations = list(base)
    for k, extra in zip((3, 4, 5), chief_extra):
        equations[k] = (equations[k][0], equations[k][1] + extra)
    for k, extra in zip((9, 10, 11), deputy_extra):
        equations[k] = (equations[k][0], equations[k][1] + extra)

    q0, q1, q2, q3 = hy.make_vars("cq0", "cq1", "cq2", "cq3")
    wx, wy, wz = hy.make_vars("cwx", "cwy", "cwz")
    ix, iy, iz = hy.par[33], hy.par[34], hy.par[35]
    tx, ty, tz = hy.par[36], hy.par[37], hy.par[38]
    q_dot = quaternion_kinematics_symbolic(q0, q1, q2, q3, wx, wy, wz)
    equations += [
        (q0, q_dot[0]), (q1, q_dot[1]), (q2, q_dot[2]), (q3, q_dot[3]),
        (wx, (tx - (iz - iy) * wy * wz) / ix),
        (wy, (ty - (ix - iz) * wz * wx) / iy),
        (wz, (tz - (iy - ix) * wx * wy) / iz),
    ]
    return equations


_INTEGRATOR_TEMPLATES = {}


def _integrator_template(extended=False):
    """Compile a truth integrator once per process and hand out copies."""

    if extended not in _INTEGRATOR_TEMPLATES:
        state = np.zeros(N_STATES_EXTENDED if extended else N_STATES)
        state[0] = state[6] = 7000.0
        state[4] = state[10] = 7.5
        state[DEPUTY_MASS] = 1.0
        state[13] = 1.0
        pars = np.zeros(N_PARS_EXTENDED if extended else N_PARS)
        pars[PAR_MU] = 398600.4418
        pars[PAR_R_EQ] = 6378.137
        pars[PAR_R0] = 7000.0
        pars[PAR_SCALE_HEIGHT] = 60.0
        pars[PAR_INERTIA] = 1.0
        if extended:
            state[23] = 1.0
            pars[PAR_CHIEF_MASS] = 1.0
            pars[PAR_CHIEF_INERTIA] = 1.0
            pars[PAR_SHADOW_WIDTH] = 20.0
        system = extended_truth_dynamics_symbolic() if extended else docking_truth_dynamics_symbolic()
        _INTEGRATOR_TEMPLATES[extended] = hy.taylor_adaptive(
            system, state=state.tolist(), pars=pars.tolist(), compact_mode=True,
        )

    return _INTEGRATOR_TEMPLATES[extended]


class TruthModel:
    """
    The truth model of the simulator: a persistent heyoka integrator of
    docking_truth_dynamics_symbolic, advanced one control step at a time
    with the actuator outputs held constant over the step.

    The integrator is compiled once per process; every TruthModel works
    on its own copy, so that many simulations (a Monte Carlo campaign)
    pay the compilation once.

    Parameters
    ----------
    mu, j2, r_eq, omega_body : float
        Gravitational parameter [km^3/s^2], J2 coefficient, equatorial
        radius [km] and rotation rate [rad/s] of the central body.
    rho0, r0, scale_height : float
        Exponential atmosphere: reference density [kg/m^3] at the radius
        r0 [km], and scale height [km].
    bc_chief, bc_deputy : float
        Ballistic coefficients Cd*A/m [m^2/kg].
    inertia : array_like, shape (3,)
        Principal moments of inertia of the deputy [kg m^2].
    gravity_gradient : bool
        Whether the gravity-gradient torque acts on the deputy.
    extended : dict, optional
        Parameters of the extended model (see
        extended_truth_dynamics_symbolic), which is used when given:
        solar_radiation_pressure and third_body (bool), pressure [N/m^2],
        srp_chief and srp_deputy (Cr A / m) [m^2/kg], epoch_centuries,
        chief_mass [kg], chief_inertia [kg m^2] and shadow_width [km].
        Without it the base model is used, as before the extended model
        existed, to the last bit.

    Author: Giovanni Facchinetti, 2026
    """

    def __init__(self, mu, j2, r_eq, omega_body, rho0, r0, scale_height,
                 bc_chief, bc_deputy, inertia, gravity_gradient=True, extended=None):
        self.extended = extended is not None
        self._ta = copy.deepcopy(_integrator_template(self.extended))

        pars = np.zeros(N_PARS_EXTENDED if self.extended else N_PARS)
        pars[PAR_MU], pars[PAR_J2], pars[PAR_R_EQ] = mu, j2, r_eq
        pars[PAR_BC_CHIEF], pars[PAR_BC_DEPUTY] = bc_chief, bc_deputy
        pars[PAR_RHO0], pars[PAR_R0], pars[PAR_SCALE_HEIGHT] = rho0, r0, scale_height
        pars[PAR_OMEGA_BODY] = omega_body
        pars[PAR_INERTIA] = inertia
        pars[PAR_GRAVITY_GRADIENT] = 1.0 if gravity_gradient else 0.0
        if self.extended:
            pars[PAR_SRP] = 1.0 if extended.get("solar_radiation_pressure") else 0.0
            pars[PAR_SRP_PRESSURE] = extended.get("pressure", 4.56e-6)
            pars[PAR_SRP_CHIEF] = extended.get("srp_chief", 0.0)
            pars[PAR_SRP_DEPUTY] = extended.get("srp_deputy", 0.0)
            pars[PAR_THIRD_BODY] = 1.0 if extended.get("third_body") else 0.0
            pars[PAR_EPOCH] = extended.get("epoch_centuries", 0.0)
            pars[PAR_CHIEF_MASS] = extended.get("chief_mass", 1.0)
            pars[PAR_CHIEF_INERTIA] = extended.get("chief_inertia", (1.0, 1.0, 1.0))
            pars[PAR_SHADOW_WIDTH] = extended.get("shadow_width", 20.0)
        self._ta.pars[:] = pars

        self.inertia = np.asarray(inertia, dtype=float)

    def reset(self, chief_state, deputy_state, mass, quaternion, body_rate, wheel_momentum=(0.0, 0.0, 0.0),
              time=0.0, chief_quaternion=(1.0, 0.0, 0.0, 0.0), chief_body_rate=(0.0, 0.0, 0.0)):
        """
        Set the full state and the epoch.

        Parameters
        ----------
        chief_state, deputy_state : array_like, shape (6,)
            Inertial position [km] and velocity [km/s].
        mass : float
            Deputy mass [kg].
        quaternion : array_like, shape (4,)
            Deputy attitude, inertial to body, scalar first.
        body_rate : array_like, shape (3,)
            Deputy angular velocity in the body frame [rad/s].
        wheel_momentum : array_like, shape (3,)
            Angular momentum stored in the wheels [N m s].
        time : float
            Epoch [s].
        chief_quaternion, chief_body_rate : array_like
            Attitude (inertial to body, scalar first) and body rate
            [rad/s] of the chief; used by the extended model only.
        """

        state = self._ta.state
        state[0:6] = chief_state
        state[6:12] = deputy_state
        state[DEPUTY_MASS] = mass
        q = np.asarray(quaternion, dtype=float)
        state[DEPUTY_Q] = q / np.linalg.norm(q)
        state[DEPUTY_W] = body_rate
        state[WHEEL_H] = wheel_momentum
        if self.extended:
            q = np.asarray(chief_quaternion, dtype=float)
            state[CHIEF_Q] = q / np.linalg.norm(q)
            state[CHIEF_W] = chief_body_rate
            self.set_chief_loads()
        self._ta.time = float(time)
        self.set_controls()

    def set_controls(self, thrust_body=(0.0, 0.0, 0.0), mass_flow=0.0,
                     wheel_torque=(0.0, 0.0, 0.0), external_torque=(0.0, 0.0, 0.0)):
        """
        Set the actuator outputs held over the next step: thrust in the
        body frame [N], propellant mass flow [kg/s], torque applied by
        the wheels to the body [N m], external disturbance torque on the
        body [N m].
        """

        pars = self._ta.pars
        pars[PAR_THRUST] = thrust_body
        pars[PAR_MDOT] = mass_flow
        pars[PAR_WHEEL_TORQUE] = wheel_torque
        pars[PAR_EXTERNAL_TORQUE] = external_torque

    def set_chief_loads(self, force_inertial=(0.0, 0.0, 0.0), torque_body=(0.0, 0.0, 0.0)):
        """
        External force on the chief in inertial axes [N] and torque on it
        in its body axes [N m], held over the next step; extended model
        only.
        """

        if not self.extended:
            raise RuntimeError("loads on the chief need the extended truth model")
        pars = self._ta.pars
        pars[PAR_CHIEF_FORCE] = force_inertial
        pars[PAR_CHIEF_TORQUE] = torque_body

    def step(self, dt):
        """Advance the truth by dt seconds with the current controls."""

        self._ta.propagate_for(float(dt))

        # the quaternion norm is an invariant of the equations; removing
        # the integration error on it keeps the rotation matrices exact
        q = self._ta.state[DEPUTY_Q]
        q /= np.sqrt(q @ q)
        if self.extended:
            q = self._ta.state[CHIEF_Q]
            q /= np.sqrt(q @ q)

    @property
    def time(self):
        return self._ta.time

    @property
    def state(self):
        """A copy of the full state vector: 23 elements, 30 in the extended model."""
        return self._ta.state.copy()

    @property
    def chief_quaternion(self):
        """Attitude of the chief, inertial to body; None in the base model."""
        return self._ta.state[CHIEF_Q].copy() if self.extended else None

    @property
    def chief_body_rate(self):
        """Body rate of the chief [rad/s]; None in the base model."""
        return self._ta.state[CHIEF_W].copy() if self.extended else None

    @property
    def chief_state(self):
        return self._ta.state[0:6].copy()

    @property
    def deputy_state(self):
        return self._ta.state[6:12].copy()

    @property
    def mass(self):
        return float(self._ta.state[DEPUTY_MASS])

    @property
    def quaternion(self):
        return self._ta.state[DEPUTY_Q].copy()

    @property
    def body_rate(self):
        return self._ta.state[DEPUTY_W].copy()

    @property
    def wheel_momentum(self):
        return self._ta.state[WHEEL_H].copy()
