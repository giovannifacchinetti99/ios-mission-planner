# The Sun, the Moon and the pressure of sunlight

The perturbations of {doc}`perturbations`, $J_2$ and drag, dominate the
relative motion of two spacecraft a few kilometres apart in low orbit, and
they are what the truth model of the closed loop integrates by default. Three
more act on every spacecraft in Earth orbit: the gravity of the Sun, the
gravity of the Moon, and the pressure of sunlight. They are a millionth of
the attraction of the Earth or less, and for a docking they nearly cancel,
because both spacecraft feel almost the same; for an absolute orbit they move
a spacecraft by tens of metres a day. This chapter describes them as the
extended truth model integrates them, and the notebook measures both claims.

## Third bodies

A third body of gravitational parameter $\mu_b$, at $\vect s$ from the center
of the Earth, pulls on a spacecraft at $\vect r$ and on the Earth itself. What
changes the orbit about the Earth is the difference, the tide:

$$
\vect a = \mu_b \left( \frac{\vect s - \vect r}{\lVert \vect s - \vect r \rVert^3}
- \frac{\vect s}{\lVert \vect s \rVert^3} \right).
$$

Along the line to the body it is about $2 \mu_b r / s^3$, some
$1.4\times10^{-6}$ m/s² for the Moon and $5.5\times10^{-7}$ m/s² for the Sun
at 500 km of altitude.

The positions of the Sun and the Moon come from the low-precision series of
the Astronomical Almanac: for the Sun its mean longitude and anomaly with two
terms of the equation of the center, for the Moon its ecliptic longitude and
latitude to six and four terms and its distance from the horizontal parallax.
They are accurate to 0.01 degrees for the Sun and to some 0.3 degrees for the
Moon, far more than an acceleration of this size needs. The same expressions
are written once, with the trigonometric functions as arguments: evaluated
with NumPy they are checked against the worked examples, given heyoka's
functions they become expressions of the time of the integrator, so that the
Taylor integrator of the truth model integrates the ephemerides together with
the orbits.

## The pressure of sunlight

Sunlight carries momentum. On a spacecraft modelled as a sphere (the
cannonball model) the acceleration points away from the Sun,

$$
\vect a = -\nu \, P \left( \frac{\text{AU}}{\lVert \vect s - \vect r \rVert} \right)^2
\frac{C_r A}{m} \, \frac{\vect s - \vect r}{\lVert \vect s - \vect r \rVert},
$$

with $P = 4.56\,\mu$Pa the pressure at 1 AU on an absorbing surface, $C_r$ a
coefficient between 1 for an absorbing and 2 for a mirror-like surface, $A/m$
the area-to-mass ratio, and $\nu$ the fraction of sunlight that reaches the
spacecraft. For $C_r A/m = 0.02$ m²/kg it is $9\times10^{-8}$ m/s².

The shadow factor $\nu$ needs care. A step at the edge of the shadow would
make an adaptive integrator shorten its steps to nothing at every crossing.
The extended model uses a smooth version of the cylindrical shadow,

$$
\nu = 1 - b\,(1 - e), \qquad
b = \tfrac12\left(1 - \tanh\frac{p}{50\ \text{km}}\right), \qquad
e = \tfrac12\left(1 + \tanh\frac{d - R}{w}\right),
$$

with $p$ the component of the position along the direction of the Sun, $d$
its distance from the axis of the shadow and $w$ a width of the order of the
penumbra, 20 km in low orbit. The notebook compares it with the conical model
of {doc}`../mission/illumination`, which computes the visible fraction of the
solar disc exactly.

## The extended truth model

The truth model of {doc}`../gnc/simulator` integrates the orbits of both
spacecraft and the attitude of the deputy. Its extended version adds to the
equations of both orbits the accelerations above, each switched by a
parameter, an external force on the chief (the plumes of
{doc}`../gnc/contact`), and the attitude of the chief as a free rigid body
(the tumbling target of {doc}`../gnc/tumbling`). It is used only when a
scenario asks for one of these features: the reference mission runs on the
base model, bit for bit as before, and with every switch off the extended
model integrates the same orbits to a micrometre.

## In the code

`dynamics/orbital/third_body.py` holds the series of the Sun and the Moon,
`third_body_acceleration`, `solar_radiation_acceleration` and
`shadow_function`. `sim/truth.py` builds the extended model with
`extended_truth_dynamics_symbolic`; `TruthModel` takes it when given its
`extended` parameters, which `build_truth` sets from the scenario:
`environment.solar_radiation_pressure`, `environment.third_body`,
`chief.reflectivity_area_to_mass` and `deputy.reflectivity_area_to_mass`.

## In the notebook

{doc}`../examples/23_sun_moon_radiation/sun_moon_radiation` checks the Moon
against Vallado's example 5-3 and the symbolic ephemerides against the
numeric ones, compares the smooth shadow with the conical model, measures
what each perturbation does to an orbit over a day, and flies the reference
mission with every perturbation on.

## References

1. D. A. Vallado, *Fundamentals of Astrodynamics and Applications*, 4th ed.,
   Microcosm Press, 2013, algorithms 29 and 31.
2. O. Montenbruck, E. Gill, *Satellite Orbits*, Springer, 2000, chapter 3.
3. The Astronomical Almanac, U.S. Naval Observatory and HM Nautical Almanac
   Office, section C.
