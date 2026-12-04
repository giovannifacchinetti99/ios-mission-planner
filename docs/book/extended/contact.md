# Plumes and capture

The closed loop of {doc}`../gnc/simulator` ends at first contact. Its
thrusters are a force along each body axis of the deputy, its docking ports
two points whose relative state at contact is compared with the limits of
the mechanism, and nothing that happens after that moment is simulated. Two
things happen at the end of a real approach that this description leaves
out. While the deputy brakes in the last metres, the exhaust of its
thrusters flows toward the chief and pushes on it. And at first contact the
mission is not over: the docking mechanism has to capture the chief, absorb
the relative motion and pull the two spacecraft together. This chapter
models both, with the rigid bodies of {doc}`../attitude/dynamics`, and finds
that the second puts on the first contact a condition that the limits of the
ports do not.

## The thruster layout

The thrusters of the reference deputy deliver a force along each body axis,
in pulses. To know where their exhaust goes they need positions. The
extended model gives the deputy twelve thrusters, two for each direction of
each axis, on diagonally opposite corners of the face their exhaust leaves
from, at 72 percent of the half-width of the face from its center. The two
thrusters of a pair fire together: their forces add, and their torques about
the geometric center cancel, so the layout delivers the forces of the ideal
set and the torques that the center-of-mass offset of {doc}`../gnc/simulator`
already accounts for.

The geometry of the final approach then decides where the exhaust goes. The
deputy translates along the axis of its port, which faces the chief. To
slow down it must push itself away from the chief, with thrusters whose
exhaust leaves from the face that carries the port: every braking pulse of
the final approach is fired at the chief. Real vehicles reduce this by
canting their braking thrusters away from the axis, at a cost in propellant,
or by braking early and closing the last metres at constant speed; the
reference approach brakes at every hold point and keeps its speed with
pulses all the way to contact.

## Plume impingement

Far from its exit, the plume of a small thruster is a radial flow from a
point source: the gas has expanded into vacuum and its molecules no longer
collide with each other, so each flies in a straight line from the nozzle.
The momentum it carries spreads over spheres of growing radius, and its
flux falls with the square of the distance. Across the plume the flux is
concentrated near the axis, and a power of the cosine of the angle $\theta$
from the axis describes it well beyond the core,

$$
p(r, \theta) = K\,\frac{\cos^n\theta}{r^2}, \qquad \theta < 90^\circ,
$$

with an exponent $n$ of a few units for small thrusters, larger for nozzles
of high expansion ratio. The constant $K$ follows from the momentum balance:
the component along the axis of the momentum that crosses a hemisphere per
unit time is the thrust,

$$
F = \int p \cos\theta \, r^2\, d\Omega
= 2\pi K \int_0^{\pi/2} \cos^{n+1}\theta \sin\theta\, d\theta
= \frac{2\pi K}{n + 2},
\qquad\text{so}\qquad
p(r, \theta) = \frac{F\,(n + 2)}{2\pi r^2}\cos^n\theta .
$$

A surface element of area $dA$ and outward normal $\vect N$, facing the flow,
receives the momentum that crosses its projection on the sphere. If it
absorbs that momentum, the limit of full accommodation, it is pushed along
the flow,

$$
d\vect F = p\,(-\vect u\cdot\vect N)\,dA\,\vect u,
$$

with $\vect u$ the unit vector from the nozzle. Cutting the faces of the
chief and of its wings into patches and summing over them and over the
thrusters that fire gives the force and the torque of the plumes on the
chief. The same integral, over a disc of radius $a$ facing the nozzle at the
distance $d$, has a closed form: the disc intercepts the momentum emitted
within $\theta_m = \arctan(a/d)$ of the axis,

$$
\frac{F_{disc}}{F} = (n + 2)\int_0^{\theta_m} \cos^{n+1}\theta\sin\theta\,
d\theta = 1 - \cos^{n+2}\theta_m ,
$$

which checks the normalization and the cutting of the surfaces together.

The model is the free-molecular far field with full accommodation, without
shadowing of one part of the chief by another and without the reflected
molecules that a specular surface would send back. It sizes the effect, as
the exponential atmosphere sizes drag. A real assessment adds the core of
the plume near the nozzle, the reflection coefficients of the surfaces, the
heat that the plume brings, and the contamination of optics and solar cells
by the products of combustion, which is often the binding constraint.

In the closed loop the force and the torque are applied to the chief through
the extended truth model of {doc}`third_body`, and recorded with the largest
pressure on its surface. During the final approach of the reference mission
the braking pulses push on the chief with up to some 30 millinewtons, with
pressures of millipascals on its port, and over the whole final approach
they change its velocity by about a millimetre and a half per second. For a
chief that controls its attitude this is nothing. For a light,
free-floating or tumbling target it is a push and a torque at every pulse,
applied by the very spacecraft that is trying to catch it.

## Capture

The mechanism of the deputy carries a capture ring on a compliant platform.
At first contact the ring meets the port of the chief and the motion of the
deputy compresses the platform; guide petals push the ring toward the axis
of the port and turn it into alignment. If the compression reaches the
stroke at which the latches engage, while the lateral offset and the angle
are within the capture envelope, the ring is latched to the chief: the two
spacecraft are joined through the platform, whose springs and dampers absorb
their relative motion. Once the motion has settled the platform retracts and
pulls the deputy in until the structural interfaces meet: the hard dock. If
the compression does not reach the latches, the platform pushes the deputy
back and it rebounds.

Both spacecraft are free rigid bodies, joined by the force and the torque of
the interface,

$$
\vect F = \left[k_a (s - s_0) + c_a \dot s\right]\vect a - k_l \vect e -
c_l \dot{\vect e}, \qquad \vect\tau = k_\theta \vect\theta - c_\theta
\vect\omega_r,
$$

with $s$ the compression along the axis $\vect a$ of the port of the chief,
$s_0$ the rest length of the platform (zero until the retraction), $\vect e$
the lateral offset of the ports, $\vect\theta$ the rotation that would align
them and $\vect\omega_r$ the relative angular velocity. Before latching the
interface only pushes; after, it pulls as well. The loads act on the two
bodies at the same point with opposite signs, so linear and angular momentum
are conserved exactly, and the mechanical energy decreases through the
dampers until the retraction does work on the deputy. The orbital motion is
neglected over the minute the capture takes: at a metre from the chief the
accelerations of {doc}`../relative/hcw` are of the order of $n^2$ times a
metre, a millionth of a metre per second squared, against the newtons of the
platform.

## The speed that latches

Along the axis, before latching, the capture is a mass, a spring and a
damper. The two spacecraft move with respect to their common center of mass
as a single body of the reduced mass

$$
m_r = \frac{m_c\, m_d}{m_c + m_d},
$$

114 kg for the chief of 400 kg and the deputy of 160 kg, and the compression
obeys $m_r\ddot s + c_a\dot s + k_a s = 0$, starting at $s = 0$ with the
closing speed $v_0$. With the natural frequency $\omega_n = \sqrt{k_a/m_r}$
and the damping ratio $\zeta = c_a/(2\sqrt{k_a m_r})$, its solution peaks at

$$
s_{max} = \frac{v_0}{\omega_n}\exp\left(-\frac{\zeta}{\sqrt{1 - \zeta^2}}
\arctan\frac{\sqrt{1 - \zeta^2}}{\zeta}\right),
$$

proportional to the speed. The latches engage if $s_{max}$ reaches their
stroke, so there is a smallest closing speed that latches,

$$
v_{latch} = s_{latch}\,\omega_n\exp\left(\frac{\zeta}{\sqrt{1 - \zeta^2}}
\arctan\frac{\sqrt{1 - \zeta^2}}{\zeta}\right).
$$

For the platform of the reference deputy, 600 N/m and 160 N s/m with a
stroke of 2 cm, $\omega_n$ = 2.3 rad/s, $\zeta$ = 0.31, the compression
peaks at 0.29 s times the closing speed and the latches need 6.9 cm/s.
Below that speed the platform pushes the deputy back. The contact ends when
the force of the spring and the damper, which can only push, falls to zero,
and the deputy leaves with a fraction of its closing speed, the coefficient
of restitution of a linear spring and damper,

$$
e = \exp\left[-\frac{\zeta}{\sqrt{1 - \zeta^2}}\left(\pi -
\arctan\frac{2\zeta\sqrt{1 - \zeta^2}}{1 - 2\zeta^2}\right)\right],
$$

0.45 here, the same at every speed.

This is a condition on the approach that the limits at contact do not
contain. Those limits accept closing speeds from 5 to 10 cm/s, the box of
the International Docking System Standard, which describes what a
mechanism must tolerate, not what a given mechanism latches. A contact at
6 cm/s is within the limits and rebounds. The final approach of the
reference mission arrives at 7.5 cm/s, above the threshold by less than a
centimetre per second; its dispersion, which the Monte Carlo campaigns of
{doc}`../mission/monte_carlo` measure, decides how often a contact within the
limits would fail to latch. The design can move the threshold or the
approach: latches that engage after a shorter stroke and a softer platform
capture slower contacts, as do the active platforms of modern mechanisms,
which measure the contact loads and drive their actuators to follow the
motion; or the final approach takes a lower bound of 7 cm/s. Either way the
capture model is what reveals the condition: without it, every contact
within the limits counts as a success.

## In the code

`sim/plume.py` holds `pairs_layout`, the twelve thrusters,
`surface_patches`, the cut of the faces of a spacecraft into patches, and
`plume_load`, the force, the torque and the largest pressure of a set of
firing thrusters on a set of patches. `sim/capture.py` holds
`simulate_capture`, which integrates the two rigid bodies from first contact
with a fixed-step Runge-Kutta method and returns a `CaptureResult`.

In a scenario, `deputy.thrusters.plume_impingement` switches on the plumes,
with the exponent `plume_cosine_exponent`, and `capture.enabled` the
capture, whose stiffnesses, dampers, envelope and strokes are the fields of
`CaptureConfig`. The result of a simulation then carries `plume_force`,
`plume_torque` and `plume_pressure`, and `capture`, the `CaptureResult` with
its time histories, its outcome (hard docked or rebound), the times of
latching, settling and hard dock, and its peak loads.

## In the notebook

{doc}`../examples/25_plumes_and_capture/plumes_and_capture` checks the plume
law against the exact interception by a disc, shows the plumes on the chief
during the final approach, follows a capture from contact to hard dock with
its momentum and energy, and sweeps the closing speed from 2 to 10 cm/s to
compare the compression, the latching speed and the coefficient of
restitution of the six-degree-of-freedom capture with the closed forms of
the mass, spring and damper.

## References

1. W. Fehse, *Automated Rendezvous and Docking of Spacecraft*, Cambridge
   University Press, 2003, section 7.3 and chapter 8.
2. M. Boynton, "Highly Underexpanded Jet Structure: Exhaust Plume
   Impingement," *AIAA Journal*, 5(9), 1967.
3. K. H. Hunt, F. R. E. Crossley, "Coefficient of Restitution Interpreted
   as Damping in Vibroimpact," *Journal of Applied Mechanics*, 42(2), 1975.
4. International Docking System Standard, Interface Definition Document,
   revision E, 2016.
