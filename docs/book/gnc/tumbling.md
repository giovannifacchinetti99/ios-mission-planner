# A tumbling target

The chief of the previous chapters cooperates: it holds its attitude and
carries a visual target next to its port for the sensor of the deputy. A
failed satellite or a piece of debris does neither. It turns, and its port
moves on a circle while its axis sweeps around; what the deputy sees is the
target itself. Docking with it needs three things the cooperative case did
not: a measurement of the attitude of the target, an estimate of its
rotation, and guidance that rides on its port.

## The pose from a camera

The camera of the deputy observes recognizable points of the chief: the
corners of its body, the outer corners of its wings, four points on the rim
of its port and its docking target, whose positions on the chief are known
from its design. A pinhole camera projects a point at $\vect p_c$ in the
camera frame to the pixel

$$
u = f\,\frac{x_c}{z_c} + c_u, \qquad v = f\,\frac{y_c}{z_c} + c_v,
\qquad \vect p_c = M\,\vect p + \vect t,
$$

with $M$ and $\vect t$ the pose of the chief in the camera frame. A point is
detected when it is in front of the camera, inside the image and not hidden by
the body of the chief, with a pixel error and some probability of being lost,
as a keypoint detector delivers them (see the companion project
ios-pose-estimation, where a network finds them in real images).

From six or more detected points, the perspective-n-point problem gives the
pose: a linear estimate by the direct linear transformation, refined by
minimizing the reprojection error, whose minimum is the maximum-likelihood
estimate for Gaussian pixel errors. Its covariance is the pixel noise
propagated through the solution, $\sigma_{px}^2 (J^T J)^{-1}$ with $J$ the
Jacobian of the pixels with respect to the pose. A solution that does not
explain the pixels to within their noise is a wrong one, a local minimum or a
mirrored pose, and is dropped.

## The rotation of the target

The attitude measurements feed a multiplicative extended Kalman filter, as in
{doc}`../attitude/estimation`, whose state is the rotation $R$ from the body
of the chief to the LVLH frame and its angular velocity $\vect\omega$ with
respect to LVLH. The model is a rotation at constant rate, the angular
velocity following a random walk for what the model leaves out; the error
state is a small rotation of the body and the error of the rate,

$$
\dot{\delta\vect\theta} = -\vect\omega\times\delta\vect\theta + \delta\vect\omega,
\qquad \dot{\delta\vect\omega} = \vect w.
$$

A measurement whose normalized innovation is beyond the 99.9 percent point of
the chi-square distribution is rejected. The relative position from the same
pose updates the translational navigation.

## Guidance that rides on the port

The deputy has to hold a point on the axis of the turning port, turning with
it, and then move along that axis while it turns. The reference is that
point: at a distance $d$ along the axis from where the center of mass of the
deputy is at contact,

$$
\vect r_{ref}(t) = R(t)\left(\vect p - \vect b + d(t)\,\vect a\right),
$$

with $\vect p$ and $\vect a$ the port and its axis in the body of the chief,
$\vect b$ the arm of the port of the deputy when aligned, $d$ constant during
the hold and decreasing at the docking speed during the final approach, and
$R(t)$ the estimated attitude propagated at the estimated rate. Over the
horizon of the predictive controller its feedforward is its acceleration
minus the natural acceleration of the Clohessy-Wiltshire model, mostly
centripetal. The attitude command aligns the port of the deputy with the
turning axis, and the abort logic watches the corridor in the turning frame
of the port. The conditions at contact account for the motion of the port of
the chief and for its angular velocity.

The approach to the last hold point is the cooperative one: at hundreds of
metres the sensor tracks the center of the target, and the rotation does not
matter. Synchronization starts at the last hold point.

## In the code

`gnc/pose.py` holds the camera, the keypoints, the occlusion and the
perspective-n-point solution; `gnc/target_attitude.py` the filter;
`gnc/synchronized.py` the reference. A nonzero `chief.angular_velocity` makes
the chief tumble: the extended truth model integrates it, and the simulation
records its true and estimated attitudes and the detected keypoints. The
camera is set by the `pose_*` fields of `SensorConfig`.

## In the notebook

{doc}`../examples/26_tumbling_target/tumbling_target` shows what the camera
sees, checks that the covariance of the pose is consistent with its errors,
estimates the rotation of a target from noisy measurements, and docks with a
target turning at 0.4 degrees per second.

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
