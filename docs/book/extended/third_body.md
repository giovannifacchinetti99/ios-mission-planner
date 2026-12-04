# The Sun, the Moon and the pressure of sunlight

The closed loop of Part VI was built with deliberate simplifications. Its
truth model, {doc}`../gnc/simulator`, integrates the orbits of both
spacecraft under the gravity of an oblate Earth and drag, and the attitude
of the deputy; the chief is a point whose port is fixed in the LVLH frame.
The loop starts at the first hold point and ends at first contact, and the
chief cooperates. This part removes those simplifications one at a time.
This chapter extends the truth model itself: three more forces act on every
spacecraft in Earth orbit, the gravity of the Sun, the gravity of the Moon
and the pressure of sunlight, and the chief gets an attitude of its own,
which the plumes of {doc}`contact` and the tumbling target of
{doc}`tumbling` need.

The three forces are a millionth of the attraction of the Earth or less. For
an absolute orbit they matter: they move a spacecraft by tens of metres in a
day. For a docking they nearly cancel, because both spacecraft feel almost
the same force. The chapter shows why, and the notebook measures both
claims.

## Third bodies

A third body of gravitational parameter $\mu_b$, at $\vect s$ from the
center of the Earth, pulls on a spacecraft at $\vect r$ and on the Earth
itself. What changes the orbit about the Earth is the difference, the tide:

$$
\vect a = \mu_b \left( \frac{\vect s - \vect r}{\lVert \vect s - \vect r
\rVert^3} - \frac{\vect s}{\lVert \vect s \rVert^3} \right).
$$

Expanding it for $r \ll s$ gives its size: along the line to the body it is
about $2 \mu_b r / s^3$, some $1.4\times10^{-6}$ m/s² for the Moon and
$5.5\times10^{-7}$ m/s² for the Sun at 500 km of altitude, less than a
millionth of the gravity of the Earth and a ten-thousandth of its $J_2$
term. The Moon wins
despite its mass because the tide falls with the cube of the distance.

For the relative motion what matters is how much the tide differs between
the two spacecraft. Differentiating once more, the difference is the
gradient of the tide times their separation $\rho$, of the order of $2\mu_b
\rho/s^3$: $10^{-9}$ m/s² for the Moon at 5 km, ten million times less than
the gravity-gradient terms $n^2\rho$ of the equations of
{doc}`../relative/hcw`. Third bodies cannot matter to a docking.

The positions of the Sun and the Moon come from the low-precision series of
the Astronomical Almanac: for the Sun its mean longitude and anomaly with two
terms of the equation of the center, as in {doc}`../mission/illumination`;
for the Moon its ecliptic longitude and latitude to six and four terms and
its distance from the horizontal parallax. They are accurate to 0.01 degrees
for the Sun and to some 0.3 degrees for the Moon, more than an acceleration
of this size needs. The same expressions are written once, with the
trigonometric functions as arguments: evaluated with NumPy they are checked
against the worked examples, and given heyoka's functions they become
expressions of the time of the integrator, so that the Taylor integrator of
the truth model integrates the ephemerides together with the orbits instead
of interpolating tables.

## The pressure of sunlight

Sunlight carries momentum. On a spacecraft modelled as a sphere, the
cannonball model, the acceleration points away from the Sun,

$$
\vect a = -\nu \, P \left( \frac{\text{AU}}{\lVert \vect s - \vect r
\rVert} \right)^2 \frac{C_r A}{m} \, \frac{\vect s - \vect r}{\lVert \vect
s - \vect r \rVert},
$$

with $P = 4.56\,\mu$Pa the pressure at 1 AU on an absorbing surface, $C_r$ a
coefficient between 1 for an absorbing and 2 for a mirror-like surface,
$A/m$ the area-to-mass ratio, and $\nu$ the fraction of sunlight that
reaches the spacecraft. For $C_r A/m = 0.02$ m²/kg it is $9\times10^{-8}$
m/s².

Unlike the tide, this acceleration does not cancel between the two
spacecraft: it depends on their area-to-mass ratios, which differ. With
0.020 m²/kg for the chief and 0.025 m²/kg for the deputy the difference is
$2\times10^{-8}$ m/s², a differential perturbation like the differential
drag of {doc}`../relative/perturbed`. In the linear model a
constant acceleration $a$ displaces the deputy by about $a/n^2$, here two
centimetres; the direction of the Sun turns once per orbit in the LVLH
frame and the eclipse interrupts the push, so what is left is a drift of
decimetres per orbit, which the control of the hold points removes without
noticing.

The shadow factor $\nu$ needs care. A step at the edge of the shadow would
make an adaptive integrator shorten its steps to nothing at every crossing.
The extended model uses a smooth version of the cylindrical shadow of
{doc}`../mission/illumination`,

$$
\nu = 1 - b\,(1 - e), \qquad b = \tfrac12\left(1 -
\tanh\frac{p}{50\ \text{km}}\right), \qquad e = \tfrac12\left(1 +
\tanh\frac{d - R}{w}\right),
$$

with $p$ the component of the position along the direction of the Sun, $d$
its distance from the axis of the shadow, $b$ one behind the Earth and zero
in front of it, $e$ one outside the cylinder and zero inside, and $w$ a
width of the order of the penumbra, 20 km in low orbit. It is not the
conical model of {doc}`../mission/illumination`, but it crosses one half at
the same instant and over about the same seconds, and what the orbit
integrates is the push over the whole crossing.

## The extended truth model

The truth model of {doc}`../gnc/simulator` has 23 states: the inertial
positions and velocities of both spacecraft, and the quaternion, the body
rate and the wheel momentum of the deputy. Its extended version adds the
accelerations above to the equations of both orbits, each switched by a
parameter, so that a scenario turns them on without rebuilding the
integrator. It adds an external force on the chief, given by the simulation
at each step, through which the plumes of {doc}`contact` push it. And it
adds seven states, the quaternion of the chief and its body rate, which
follow Euler's equations of {doc}`../attitude/dynamics` for a free rigid
body under an external torque,

$$
I_c\,\dot{\vect\omega}_c + \vect\omega_c \times I_c\,\vect\omega_c =
\vect\tau_c ,
$$

with $I_c$ the inertia of the chief and $\vect\tau_c$ the torque of the
plumes. A cooperative chief ignores this attitude: its own control holds it
fixed in the LVLH frame, as the base model assumes. A tumbling chief is
defined by it: it starts turning with the LVLH frame plus its own angular
velocity, and it is never controlled.

The extended model is used only when a scenario asks for one of these
features. The reference mission runs on the base model, bit for bit as
before; with every switch off the extended model integrates the same orbits
to a micrometre; and with no torque the chief conserves its angular momentum
and its rotational energy to the precision of the integrator. These are the
checks that the extension did not break what it extends.

## In the code

`dynamics/orbital/third_body.py` holds the series of the Sun and the Moon,
`sun_position_series` and `moon_position_series`, and `moon_position`,
`third_body_acceleration`, `solar_radiation_acceleration` and
`shadow_function`. `sim/truth.py` builds the extended model with
`extended_truth_dynamics_symbolic`; `TruthModel` takes it when given its
`extended` parameters, which `build_truth` sets from the scenario:
`environment.solar_radiation_pressure`, `environment.third_body`,
`environment.solar_pressure`, `environment.shadow_width_km`,
`chief.reflectivity_area_to_mass` and `deputy.reflectivity_area_to_mass`,
and the mass and inertia of the chief. `TruthModel.set_chief_loads` applies
a force and a torque to the chief for the next step, and
`TruthModel.chief_quaternion` and `chief_body_rate` read its attitude.

## In the notebook

{doc}`../examples/23_sun_moon_radiation/sun_moon_radiation` checks the Moon
against Vallado's example 5-3 and the symbolic ephemerides against the
numeric ones, compares the size of each acceleration with its approximation,
compares the smooth shadow with the conical model, measures what each
perturbation does to an orbit over a day, and flies the reference mission
with every perturbation on.

## References

1. D. A. Vallado, *Fundamentals of Astrodynamics and Applications*, 4th ed.,
   Microcosm Press, 2013, algorithms 29 and 31.
2. O. Montenbruck, E. Gill, *Satellite Orbits*, Springer, 2000, sections
   3.3 and 3.4.
3. The Astronomical Almanac, U.S. Naval Observatory and HM Nautical Almanac
   Office, section C.
