# The far range

The closed loop of {doc}`../gnc/simulator` starts at S1, 5 km behind the
chief, where the relative sensor of {doc}`../gnc/navigation` already sees the
chief and the linear model of {doc}`../relative/hcw` is accurate. A servicer
does not start there. After launch, or after the phasing of
{doc}`../maneuvers/impulsive` that brings it from thousands of kilometres, it
is on an orbit of its own, tens of kilometres from the chief, and it has to
bring itself within reach of its sensor. There the linear models fail and
there is no relative measurement. This chapter closes that part of the loop,
from a parking orbit to S1, with the two-body solutions of
{doc}`../foundations/two_body`, the targeting of {doc}`../maneuvers/impulsive`
done exactly, and navigation from GNSS.

## The geometry

The deputy starts on a circular orbit a few kilometres below the chief and
tens of kilometres behind it. A lower orbit is faster: as
{doc}`../maneuvers/impulsive` showed, an altitude difference $\Delta h$ is a
radial offset in the frame of the chief, which drifts along the orbit at

$$
\dot y = \frac{3}{2}\, n\, \Delta h ,
$$

10 m/s for the 6 km of the reference scenario, so that the deputy closes 70
km in about two hours without spending propellant. At the right phase a
transfer of a fraction of an orbit raises it to the altitude of the chief
and brings it to S1, where a braking burn stops it.

## Why the linear model is not enough

The linear model of {doc}`../relative/hcw` neglects terms of the order of
the square of the distance divided by the radius of the orbit. At 5 km the
curvature of the orbit is the largest of them, and
{doc}`../maneuvers/impulsive` removed it by straightening the coordinates,
$x \to x + y^2/(2a)$, before targeting. At tens of kilometres that is no
longer enough: the other second-order terms of the gravity field, which
straightening does not remove, displace a transfer designed with the linear
model by an amount that grows with the square of the distance. Propagated
with the exact two-body motion, a transfer to S1 of four tenths of an orbit
designed with the linear model misses by tens of metres from 10 km, and by
more than a kilometre from 70 km even with the coordinates straightened; the
notebook measures it. A miss of a kilometre is not a problem of accuracy but
of safety, since the relative sensor and the corridors of
{doc}`../safety/safety` assume the deputy arrives where it was sent. The
far-range guidance therefore works in the inertial frame, with the exact
solutions of the two-body problem.

## Kepler and Lambert

Kepler's problem gives the state of a two-body orbit after a given time. In
universal variables a single equation covers ellipses, parabolas and
hyperbolas: with $\chi$ the universal anomaly, $\alpha = 1/a$ and $c_2$,
$c_3$ the Stumpff functions of $\psi = \alpha\chi^2$,

$$
\sqrt{\mu}\,\Delta t = \chi^3 c_3 + \frac{\vect r_0\cdot\vect
v_0}{\sqrt\mu}\chi^2 c_2 + r_0\,\chi\,(1 - \psi c_3),
$$

solved for $\chi$ by Newton's method, as Kepler's equation of
{doc}`../foundations/two_body`. The Lagrange coefficients then give the new
state as a combination of the old one,

$$
\vect r = f\,\vect r_0 + g\,\vect v_0, \qquad \vect v = \dot f\,\vect r_0 +
\dot g\,\vect v_0, \qquad f = 1 - \frac{\chi^2}{r_0}c_2, \quad g = \Delta t
- \frac{\chi^3}{\sqrt\mu}c_3 .
$$

It predicts where the chief, and therefore S1, will be at the end of a
transfer.

Lambert's problem gives the orbit that connects two positions in a given
time. In the same variables the transfer angle $\Delta\nu$ between $\vect
r_1$ and $\vect r_2$ fixes the constant

$$
A = \sin\Delta\nu\,\sqrt{\frac{r_1 r_2}{1 - \cos\Delta\nu}},
$$

and every $\psi$ defines a conic through the two points, whose time of
flight follows from $y(\psi) = r_1 + r_2 + A\,(\psi c_3 - 1)/\sqrt{c_2}$ and
$\chi = \sqrt{y/c_2}$ as

$$
\sqrt\mu\,\Delta t = \chi^3 c_3 + A\sqrt{y}.
$$

For a single revolution the time of flight grows monotonically with $\psi$,
so a bisection finds the conic of the required duration for any geometry,
without a starting guess. The velocities at both ends follow from $f = 1 -
y/r_1$, $g = A\sqrt{y/\mu}$ and $\dot g = 1 - y/r_2$. The only singularity
is a transfer angle of 180 degrees, where the two positions and the center
of the Earth are aligned and the plane of the transfer is undetermined:
this is why the homing transfer lasts 0.42 of an orbit rather than the half
orbit of a Hohmann transfer, at a cost a little above the Hohmann
transfer between the two orbits.

## Guidance

The guidance does not compute the departure once: it recomputes it as the
deputy drifts. Every minute it solves Lambert's problem from the estimated
state of the deputy to S1, for a transfer of fixed duration, and evaluates
the cost, the sum of the departure and the arrival velocity changes. As the
drift brings the deputy toward the phase of the Hohmann departure the cost
falls, and past it the cost rises again: the transfer starts at the
minimum, a discrete version of the departure angle of
{doc}`../maneuvers/impulsive` that needs no assumption on the orbits.

The transfer is then flown with three things that Lambert's problem
ignores. The burns are finite, about eighty seconds per metre per second
with the thrusters of the reference deputy, so the velocity change is spread
over minutes around the planned instant. The truth model adds $J_2$ and
drag. And the departure is computed from an estimate. Two corrections, at
35 and 70 percent of the transfer, solve Lambert's problem again from the
latest estimate to the same arrival, as {doc}`../maneuvers/impulsive`
recommended for any burn flown in the real world, and they are skipped when
they would be smaller than a centimetre per second. A braking burn at
arrival stops the deputy in the frame of the chief, and the hold at S1 of
the reference approach begins.

## Navigation

Beyond the reach of the relative sensor the relative state comes from GNSS.
The receiver gives the position of the deputy with an error that is not
white: the error of a navigation solution follows the slow changes of the
geometry of the satellites and of the ionosphere, and is correlated over
minutes. The simulator models it as a first-order Gauss-Markov process of
standard deviation $\sigma$ and correlation time $\tau$, whose samples a
period $\Delta t$ apart obey

$$
\vect b_{k+1} = e^{-\Delta t/\tau}\,\vect b_k + \sigma\sqrt{1 -
e^{-2\Delta t/\tau}}\;\vect w_k ,
$$

with $\vect w_k$ independent unit Gaussian vectors. Its autocorrelation is
$\sigma^2 e^{-|t|/\tau}$, and its power spectral density at low frequency
is $2\sigma^2\tau$. The orbit of the chief is known on board, as in the rest
of the simulator, so the difference between the measured position of the
deputy and the orbit of the chief, rotated to the LVLH frame, is a
measurement of the relative position for the filter of
{doc}`../gnc/navigation`.

That filter assumes independent measurements, and the receiver delivers one
per second with an error that stays the same for minutes. Given the
variance $\sigma^2$, the filter would treat three hundred measurements of
the same error as three hundred independent ones and divide its variance
accordingly: its covariance would shrink to a fraction of the error that it
cannot see, the overconfidence that {doc}`../gnc/navigation` warned against.
The filter is instead given the variance of the white noise that has the
same power at low frequency,

$$
R = \sigma^2\,\frac{2\tau}{\Delta t},
$$

the same treatment that {doc}`../gnc/navigation` gave to the error of its
own model. The covariance is then honest, and somewhat pessimistic: the
equivalence is exact for a filter whose memory is much longer than $\tau$,
and at tens of kilometres the process noise of the model keeps the memory
of the filter shorter than that. Estimating the error of the receiver as a
state of the filter would remove the pessimism. Within the handover range,
8 km, the relative sensor takes over and the GNSS updates stop.

## Two stated simplifications

The orbit of the chief is known exactly on board. For a cooperative chief
that broadcasts its own navigation solution this is an error of metres; for
a non-cooperative chief known only from ground tracking it is hundreds of
metres or more, and a real far range would then rely on bearing angles from
a camera, which this simulator does not model. And only the error of the
deputy's receiver enters the relative measurement: two receivers tracking
the same satellites would share most of their errors, and a differential
solution would be far more accurate than the absolute one modelled here.

## In the code

`dynamics/orbital/lambert.py` holds `stumpff`, `kepler_propagate` and
`lambert`. `gnc/far_range.py` holds `FarRangeGuidance`, whose `plan` solves
the transfer from an estimate and whose `update` decides the departure, the
corrections and the arrival, and the conversions between inertial and
relative states, `relative_to_inertial` and `inertial_to_relative`.
`gnc/sensors.py` holds the `GnssReceiver`.

The mission manager starts in the phases `PHASING` and `HOMING` when
`far_range.enabled` is set in the scenario, with the initial orbit of the
deputy given by `far_range.altitude_offset_km` and
`far_range.along_track_km`, the duration of the transfer by
`transfer_orbit_fraction`, the receiver by `gnss_position_std`,
`gnss_correlation_time` and `gnss_period`, and the handover by
`handover_range`.

## In the notebook

{doc}`../examples/24_far_range/far_range` checks Kepler's and Lambert's
problems against Vallado's examples 2-4 and 7-5, measures how far a transfer
designed with the linear model misses when it is flown on the exact orbit,
flies the far range from 70 km behind the chief to docking, shows the cost
of the transfer along the drift, checks the autocorrelation of the receiver
against the Gauss-Markov model and the error of the navigation against the
covariance of the filter.

## References

1. D. A. Vallado, *Fundamentals of Astrodynamics and Applications*, 4th ed.,
   Microcosm Press, 2013, algorithms 8 and 58.
2. R. H. Battin, *An Introduction to the Mathematics and Methods of
   Astrodynamics*, revised ed., AIAA, 1999, chapter 7.
3. W. Fehse, *Automated Rendezvous and Docking of Spacecraft*, Cambridge
   University Press, 2003, chapter 2.
4. O. Montenbruck, E. Gill, *Satellite Orbits*, Springer, 2000, chapter 6.
5. R. G. Brown, P. Y. C. Hwang, *Introduction to Random Signals and Applied
   Kalman Filtering*, 4th ed., Wiley, 2012, chapter 8.
