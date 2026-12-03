# Plumes and capture

Two things happen at the end of an approach that the previous chapters left
out. While the deputy brakes in the last metres, the exhaust of its thrusters
flows toward the chief and pushes on it. And at first contact the mission is
not over: the docking mechanism has to capture the chief, absorb the relative
motion and pull the two spacecraft together. This chapter models both.

## The thruster layout

The thrusters of the reference deputy are modelled in {doc}`simulator` as a
force along each body axis. In the extended model they have positions: two
thrusters for each direction of each axis, on diagonally opposite corners of
the face their exhaust leaves from, so that the torques of a pair cancel about
the geometric center. The force and torque they give the deputy are those of
the ideal set; what the layout adds is where the exhaust goes.

## Plume impingement

Far from its exit, the plume of a small thruster is a radial flow from a
point source. Its momentum flux falls with the square of the distance and,
across the plume, as a power of the cosine of the angle from its axis:

$$
p(r, \theta) = \frac{F\,(n + 2)}{2\pi r^2}\cos^n\theta, \qquad \theta < 90^\circ,
$$

normalized so that the flux through a hemisphere carries the thrust $F$. A
surface element of area $dA$ and outward normal $\vect N$, facing the flow,
absorbs the momentum that crosses it and is pushed along the flow,

$$
d\vect F = p\,(-\vect u\cdot\vect N)\,dA\,\vect u,
$$

with $\vect u$ the unit vector from the nozzle. Cutting the faces of the chief
and of its wings into patches and summing gives the force and the torque of
the plumes on it. The model is the free-molecular limit with full
accommodation, without shadowing of one part of the chief by another; it sizes
the effect, as the exponential atmosphere sizes drag. It has an exact check: a
disc of radius $a$ at distance $d$ intercepts a fraction
$1 - \cos^{n+2}(\arctan a/d)$ of the thrust.

In the closed loop the force is applied to the chief through the extended
truth model, and recorded with the largest pressure on its surface. A braking
pulse a metre from the port pushes on the chief with tens of millinewtons:
nothing for a cooperative target that holds its attitude, enough to matter
for a light or free-floating one, and for the contamination of its optics.

## Capture

The mechanism of the deputy carries a capture ring on a compliant platform.
At first contact the ring meets the port of the chief and the motion of the
deputy compresses the platform; guide petals push the ring toward the axis of
the port and turn it into alignment. If the compression reaches the stroke at
which the latches engage, while the lateral offset and the angle are within
the capture envelope, the ring is latched to the chief: the two spacecraft
are joined through the platform, whose springs and dampers absorb their
relative motion. Once the motion has settled the platform retracts and pulls
the deputy in until the structural interfaces meet: the hard dock. If the
compression does not reach the latches, the platform pushes the deputy back
and it rebounds.

Both spacecraft are free rigid bodies, joined by the force and the torque of
the interface,

$$
\vect F = \left[k_a (s - s_0) + c_a \dot s\right]\vect a - k_l \vect e - c_l \dot{\vect e}, \qquad
\vect\tau = k_\theta \vect\theta - c_\theta \vect\omega_r,
$$

with $s$ the compression along the axis $\vect a$ of the port of the chief,
$s_0$ the rest length of the platform (zero until the retraction), $\vect e$
the lateral offset of the ports, $\vect\theta$ the rotation that would align
them and $\vect\omega_r$ the relative angular velocity. Before latching the
interface only pushes; after, it pulls as well. The loads act on the two
bodies at the same point with opposite signs, so linear and angular momentum
are conserved exactly, and the mechanical energy decreases through the
dampers until the retraction does work on the deputy. The orbital motion is
neglected over the minute the capture takes.

## In the code

`sim/plume.py` holds `pairs_layout`, `surface_patches` and `plume_load`;
`sim/capture.py` holds `simulate_capture`. In a scenario,
`deputy.thrusters.plume_impingement` switches on the plumes and
`capture.enabled` the capture, whose stiffnesses, envelope and strokes are
the fields of `CaptureConfig`. The result of a simulation then carries
`plume_force`, `plume_torque` and `plume_pressure`, and `capture`, the
`CaptureResult` with its time histories, its outcome and its peak loads.

## In the notebook

{doc}`../examples/25_plumes_and_capture/plumes_and_capture` checks the plume
law against the exact interception by a disc, shows the plumes on the chief
during the final approach, and follows a capture from contact to hard dock
with its momentum and energy, and a contact too gentle to latch.

## References

1. W. Fehse, *Automated Rendezvous and Docking of Spacecraft*, Cambridge
   University Press, 2003, sections 7.3 and chapter 8.
2. M. Boynton, "Highly Underexpanded Jet Structure: Exhaust Plume
   Impingement," *AIAA Journal*, 5(9), 1967.
3. International Docking System Standard, Interface Definition Document,
   revision E, 2016.
