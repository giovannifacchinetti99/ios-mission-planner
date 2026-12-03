# The far range

The closed loop of the previous chapters starts at S1, 5 km behind the chief,
where the relative sensor already sees it. A servicer does not start there.
It is launched, or parked, on another orbit, and has to bring itself within
reach of its sensor first: tens of kilometres away, with no relative
measurement, the linear relative models no longer apply and the navigation
has to come from somewhere else. This chapter closes that part of the loop,
from a parking orbit to S1.

## The geometry

The deputy starts on a circular orbit a few kilometres below the chief and
tens of kilometres behind it. A lower orbit is faster: the deputy drifts
toward the chief by $\tfrac32 n \, \Delta h$ per unit time, some 10 m/s for
6 km of altitude difference, without spending propellant. At the right phase
a transfer of about half an orbit raises it to the altitude of the chief and
brings it to S1.

At these distances the Clohessy-Wiltshire model fails, even without
perturbations: its error grows with the square of the separation, and at 50
km the curvature of the orbit alone makes a transfer designed with it miss by
kilometres. The far-range guidance works instead in the inertial frame, with
the exact solutions of the two-body problem.

## Kepler and Lambert

Kepler's problem gives the state of a two-body orbit after a given time. In
universal variables a single equation covers ellipses, parabolas and
hyperbolas: with $\chi$ the universal anomaly and $c_2$, $c_3$ the Stumpff
functions of $\psi = \alpha\chi^2$,

$$
\sqrt{\mu}\,\Delta t = \chi^3 c_3 + \frac{\vect r_0\cdot\vect v_0}{\sqrt\mu}\chi^2 c_2
+ r_0\,\chi\,(1 - \psi c_3),
$$

solved by Newton's method, and the Lagrange coefficients $f$, $g$ give the
new state. It predicts where the chief, and therefore S1, will be at the end
of a transfer.

Lambert's problem gives the orbit that connects two positions in a given
time. With the same variables the time of flight is a monotonic function of
$\psi$ for a single revolution, which bisection solves for any geometry; the
velocities at both ends follow from $f$, $g$ and $\dot g$. Its only
singularity is a transfer angle of 180 degrees, where the plane of the
transfer is undetermined, which is why the transfer lasts 0.42 of an orbit
rather than half of one.

## Guidance

Every minute of the drift the guidance solves Lambert's problem from the
estimated state of the deputy to S1, for a transfer of fixed duration, and
computes the cost, the sum of the departure and the arrival velocity changes.
The cost falls as the drift brings the deputy toward the right phase and
rises past it: the transfer starts at its minimum. Corrections at a third and
two thirds of the transfer solve the problem again from the latest estimate,
and a braking burn at arrival stops the deputy in the frame of the chief.
The burns are finite, about a minute per metre per second with the thrusters
of the reference servicer, and the truth model adds $J_2$ and drag, which
Lambert's problem ignores: the corrections absorb both.

## Navigation

Beyond the reach of the relative sensor, the relative state comes from GNSS.
The receiver gives the position of the deputy with an error that is
correlated over minutes, a first-order Gauss-Markov process; the orbit of the
chief is known on board, as in the rest of the simulator, so their difference,
rotated to the LVLH frame, is a measurement of the relative position for the
filter of {doc}`navigation`. Within the handover range the relative sensor
takes over.

## In the code

`dynamics/orbital/lambert.py` holds `kepler_propagate` and `lambert`.
`gnc/far_range.py` holds `FarRangeGuidance` and the conversions between
inertial and relative states; `gnc/sensors.py` the `GnssReceiver`. The
mission manager starts in the phases `PHASING` and `HOMING` when
`far_range.enabled` is set in the scenario, with the initial orbit of the
deputy given by `far_range.altitude_offset_km` and
`far_range.along_track_km`.

## In the notebook

{doc}`../examples/24_far_range/far_range` checks Kepler's and Lambert's
problems against Vallado's examples 2-4 and 7-5, flies the far range from 70
km behind the chief to docking, shows the cost of the transfer along the
drift and the error of the GNSS navigation.

## References

1. D. A. Vallado, *Fundamentals of Astrodynamics and Applications*, 4th ed.,
   Microcosm Press, 2013, algorithms 8 and 58.
2. W. Fehse, *Automated Rendezvous and Docking of Spacecraft*, Cambridge
   University Press, 2003, chapter 2.
3. O. Montenbruck, E. Gill, *Satellite Orbits*, Springer, 2000, chapter 6.
