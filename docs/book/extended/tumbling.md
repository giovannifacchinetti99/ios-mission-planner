# A tumbling target

The chief of the previous parts cooperates: it holds its attitude and
carries a visual target next to its port for the sensor of the deputy. A
failed satellite or a piece of debris does neither. It turns, and its port
moves on a circle while its axis sweeps around; what the deputy sees is the
target itself. Docking with it needs three things the cooperative case did
not: a measurement of the attitude of the target, an estimate of its
rotation, and guidance that rides on its port. This chapter builds them from
the pieces of the earlier parts: the rotations and the multiplicative filter
of {doc}`../attitude/estimation`, the relative navigation of
{doc}`../gnc/navigation`, the predictive controller of
{doc}`../gnc/guidance_control`, and the attitude of the chief that
{doc}`third_body` added to the truth model.

## The pose from a camera

The camera of the deputy observes recognizable points of the chief: the
eight corners of its body, the outer corners of its wings, four points on the
rim of its port and its docking target, seventeen points whose positions on
the chief are known from its design. A pinhole camera projects a point at
$\vect p_c$ in the camera frame to the pixel

$$
u = f\,\frac{x_c}{z_c} + c_u, \qquad v = f\,\frac{y_c}{z_c} + c_v,
\qquad \vect p_c = M\,\vect p + \vect t,
$$

with $f$ the focal length in pixels, $(c_u, c_v)$ the center of the image,
and $M$ and $\vect t$ the pose of the chief in the camera frame. A point is
detected when it is in front of the camera, inside the image and not hidden
by the body of the chief, with a pixel error and some probability of being
lost, as a keypoint detector delivers them (see the companion project
ios-pose-estimation, where a network finds them in real images).

From six or more detected points, the perspective-n-point problem gives the
pose. In normalized coordinates, $\tilde u = (u - c_u)/f$ and $\tilde v = (v
- c_v)/f$, each point gives two equations that are linear in the twelve
entries of $[M\;\vect t]$,

$$
\tilde u\,(\vect m_3\cdot\vect p + t_3) = \vect m_1\cdot\vect p + t_1,
\qquad \tilde v\,(\vect m_3\cdot\vect p + t_3) = \vect m_2\cdot\vect p +
t_2,
$$

with $\vect m_i$ the rows of $M$. Stacked for all points they form a
homogeneous system whose solution, up to scale, is the right singular vector
of its smallest singular value: the direct linear transformation. The points
are first centered and scaled to a unit size, which keeps the system well
conditioned. The $M$ that comes out is divided by the cube root of its
determinant, which fixes its scale and puts the target in front of the
camera; it is still not exactly a rotation, because the noise has entered it
linearly, and it is projected onto the nearest one, $M = U\Sigma V^{\mathsf
T} \to UV^{\mathsf T}$, the same projection that solved Wahba's problem in
{doc}`../attitude/estimation`, after which the translation is solved again,
by linear least squares, with that rotation. This estimate then
starts a Gauss-Newton minimization, damped as in the method of Levenberg and
Marquardt, of the reprojection error, the sum of the squared distances
between the detected pixels and the projections of the points. For Gaussian
pixel errors of standard deviation $\sigma$ that minimum is the
maximum-likelihood pose, and its covariance is the pixel noise propagated
through the solution, $\sigma^2 (J^{\mathsf T} J)^{-1}$, with $J$ the
Jacobian of the pixels with respect to the six parameters of the pose.

The geometry of the camera tells how the accuracy falls with the distance.
An error of $\sigma$ pixels is an angle $\sigma/f$ seen from the camera, so
across the line of sight the target is displaced by $z\sigma/f$ at the
distance $z$. Along the line of sight the distance comes from the apparent
size $L/z$ of a target of size $L$, and its error is $z^2\sigma/(fL)$ once
the target is small in the image; closer, the perspective itself carries
information on the depth and the error falls faster. The attitude comes from
the positions of the points relative to each other, and its error is
$z\sigma/(fL)$. All of them shrink as the deputy closes in, the depth
fastest: the camera is a sensor for the last tens of metres. At 18 m,
with a pixel of noise and a focal length of 1400 pixels, the attitude of the
chief is known to about a fifth of a degree from a single image.

A solution that does not explain the pixels to within their noise is a wrong
one, a local minimum or a mirrored pose of an almost flat set of points, and
is dropped: when the root mean square of the residuals exceeds four times
the pixel noise, the image gives no measurement.

## The rotation of the target

The attitude measurements feed a multiplicative extended Kalman filter, as in
{doc}`../attitude/estimation`, whose state is the rotation $R$ from the body
of the chief to the LVLH frame and its angular velocity $\vect\omega$ with
respect to LVLH. The model is a rotation at constant rate, $R(t + \Delta t)
= R(t)\exp(\Delta t\,[\vect\omega\times])$, the angular velocity following a
random walk for what the model leaves out: the change of the rate of a free
body that does not turn about a principal axis, and the turning of the LVLH
frame itself. The error state is a small rotation of the body and the error
of the rate,

$$
\dot{\delta\vect\theta} = -\vect\omega\times\delta\vect\theta +
\delta\vect\omega, \qquad \dot{\delta\vect\omega} = \vect w.
$$

A measurement $\tilde R$ from the camera enters through the rotation that
takes the estimate to it, $\delta\vect\theta = \log(\hat R^{\mathsf
T}\tilde R)$, with the attitude block of the covariance of the pose as its
noise. A measurement whose normalized innovation is beyond the 99.9 percent
point of the chi-square distribution with three degrees of freedom, 16.3, is
rejected; five rejections in a row mean, as in {doc}`../gnc/navigation`, that
the estimate rather than the measurements is wrong, and the filter restarts
from the last measurement.

The rate is never measured. It is observed through the attitudes, as the
velocity is observed through the positions in the relative navigation: fitting
a rotation at constant rate to $N$ attitudes measured $\Delta t$ apart with
an error $\sigma_\theta$ gives the rate to about

$$
\sigma_\omega \simeq \frac{\sigma_\theta}{\Delta t}\sqrt{\frac{12}{N^3}},
$$

the error of the slope of a straight line. With a fifth of a degree per
image and one image per second, half a minute gives the rate to a few
thousandths of a degree per second, and that is what lets the guidance
predict where the port will be over the horizon of its controller and over
the minutes of the final approach.

The relative position from the same pose updates the translational
navigation too, together with the relative sensor, which for a target that
carries no marker tracks the center of the chief.

## Guidance that rides on the port

The deputy has to hold a point on the axis of the turning port, turning with
it, and then move along that axis while it turns. The reference is that
point: at a distance $d$ along the axis from where the center of mass of the
deputy is at contact,

$$
\vect r_{ref}(t) = R(t)\,\vect q(t), \qquad \vect q = \vect p - \vect b +
d(t)\,\vect a,
$$

with $\vect p$ and $\vect a$ the port and its axis in the body of the chief,
$\vect b$ the arm of the port of the deputy when aligned, $d$ constant during
the hold and decreasing at the docking speed during the final approach, and
$R(t)$ the estimated attitude propagated at the estimated rate. With
$\vect\Omega = R\,\vect\omega$ the angular velocity of the target in LVLH axes,
the reference moves with the velocity and the acceleration

$$
\dot{\vect r}_{ref} = \vect\Omega\times\vect r_{ref} + \dot d\,R\,\vect a,
\qquad \ddot{\vect r}_{ref} = \vect\Omega\times(\vect\Omega\times\vect
r_{ref}) + 2\,\dot d\,\vect\Omega\times R\,\vect a,
$$

a centripetal and a Coriolis term. Over the horizon of the predictive
controller of {doc}`../gnc/guidance_control` the feedforward is this
acceleration minus the natural acceleration of the Clohessy-Wiltshire model
at the reference, so that the controller only corrects the deviations from a
trajectory that the thrusters can follow. The attitude command aligns the
port of the deputy with the turning axis, the abort logic watches the
corridor in the turning frame of the port, and the conditions at contact
account for the motion of the port of the chief and for its angular
velocity.

The approach to the last hold point is the cooperative one: at hundreds of
metres the sensor tracks the center of the target, and the rotation does not
matter. Synchronization starts at the last hold point, 20 m from the port,
where the camera sees the keypoints well and the filter has the time of the
hold to converge.

## How fast a target can be followed

Riding on the port has a price in every actuator, and each gives a limit in
closed form. The thrusters must produce the centripetal acceleration
$\omega^2 r$ at the distance $r$ from the axis of rotation: with the 0.0125
m/s² of the reference deputy that allows 1.4 degrees per second at 20 m. The
wheels must hold the momentum of the deputy turning with the target,
$I(\omega + n)$, which reaches their capacity of 0.5 N m s at about one
degree per second, and the threshold at which the thrusters start unloading
them, 60 percent of it, at about half a degree per second: beyond that
threshold every couple that unloads them costs propellant. And at the last
hold point the deputy, until then fixed in the LVLH frame, has to spin up to
the rate of the target with the torque $\tau_{max}$ of its wheels while the
port runs away from it. Its pointing error grows to

$$
\theta = \frac{\omega^2 I}{2\,\tau_{max}},
$$

and the mission manager of {doc}`../gnc/guidance_control` aborts when that
exceeds its limit of 8 degrees: with 0.02 N m and 28 kg m² this happens above
0.8 degrees per second. The tightest limit is the spin-up: the reference
deputy, sized for a cooperative chief, can follow a target turning at up to
about 0.8 degrees per second, and the notebook confirms it. A faster target
needs stronger wheels, a looser pointing limit during the spin-up, or a
spin-up begun before the hold, with the camera already locked on.

## Two stated simplifications

The keypoints are projected from the geometry of the chief, with Gaussian
pixel errors and random losses, instead of being detected in images: the
outliers, the symmetric ambiguities and the effects of lighting that a real
detector has are absent, except for the mirrored solutions that the check
of the residuals removes. And the rate of the target is constant apart from
its random walk: a target turning about its axis of largest or smallest
inertia does that, one turning about an intermediate axis or nutating does
not, and the filter then follows it only as well as its random walk allows.

## In the code

`gnc/pose.py` holds the `PinholeCamera`, `chief_keypoints`, the occlusion
test `visible_points`, the direct linear transformation `dlt_pose`, the
refined solution `solve_pnp` with its `PoseSolution`, and the `PoseCamera`,
which observes the keypoints and returns the pose or nothing.
`gnc/target_attitude.py` holds the `TargetAttitudeFilter` and
`rotation_log`; `gnc/synchronized.py` the `SynchronizedReference`, which
gives the reference, its velocity and its feedforward over the horizon of
the controller.

A nonzero `chief.angular_velocity`, in body axes with respect to LVLH, makes
the chief tumble: the extended truth model integrates it, and the simulation
records its true and estimated attitudes and the detected keypoints. The
camera is set by the `pose_pixel_std`, `pose_dropout`, `pose_max_range`,
`pose_period` and `pose_image_size` fields of `SensorConfig`.

## In the notebook

{doc}`../examples/26_tumbling_target/tumbling_target` shows what the camera
sees, checks that the covariance of the pose is consistent with its errors
and that its accuracy falls with the distance as the geometry predicts,
estimates the rotation of a target from noisy measurements, docks with a
target turning at 0.4 degrees per second, and flies the same approach
against faster and faster targets to compare the momentum of the wheels and
the rate at which the deputy aborts with the closed forms.

## References

1. R. Hartley, A. Zisserman, *Multiple View Geometry in Computer Vision*, 2nd
   ed., Cambridge University Press, 2004, chapter 7 and appendix 6.
2. S. Sharma, S. D'Amico, "Pose Estimation for Non-Cooperative Rendezvous
   Using Neural Networks," AAS 19-350, 2019.
3. G. Boyarko, O. Yakimenko, M. Romano, "Optimal Rendezvous Trajectories of a
   Controlled Spacecraft and a Tumbling Object," *Journal of Guidance,
   Control, and Dynamics*, 34(4), 2011.
4. F. L. Markley, J. L. Crassidis, *Fundamentals of Spacecraft Attitude
   Determination and Control*, Springer, 2014, chapter 7.
