# The 3D viewer

The results of a simulation have so far been numbers and plots, each showing
one quantity. This chapter describes the viewer that replays a simulation in
three dimensions: the two spacecraft in the frame of the chief, the real
Earth below at the epoch of the run, the Sun where it was, the deputy
turning, firing and closing in as the simulation computed, with what the
guidance and the navigation knew drawn where it acted.

The viewer adds no result. It displays the replay of a run, the time
histories of a simulation written into a single file with its scenario (the
file and the platform around it are the subject of
{doc}`../reproduction/platform`), and computes nothing of its own, so what it
shows is exactly as right as the simulation behind it. Its purpose is to make the behaviour of
the whole system visible at once, which no single plot does, and to show a
mission to someone who will not read the plots.

The run below is the reference mission. It can be played, paused and dragged
along the timeline; the buttons change the camera, the *Layers* menu what is
drawn.

<iframe src="../examples/21_docking_3d_viewer/docking_viewer.html?t=5560&cam=overview"
        width="100%" height="640" style="border:1px solid #ccc; border-radius:6px;"
        title="3D viewer of the docking" loading="lazy"></iframe>

## A web application, and a page that carries its data

The viewer is a web application, written in TypeScript with the three.js
library, in the folder `web/` of the repository. It is built into a single
HTML file with everything inlined, which ships with the Python package.
Exporting a run inserts its replay into that file, encoded in base64, with or
without the Earth textures: the page then opens in any recent browser,
offline, with nothing to install. Served by the website, the same file lists
the gallery and loads replay files instead.

## The frames of the scene

The scene is drawn in the LVLH frame of the chief, the frame of every
relative-motion plot of this book, mapped to the axes of the graphics library
with the direction of flight to the right and the radial direction up,

$$
(X, Y, Z) = (y,\; x,\; -z),
$$

a rotation, with determinant $+1$, so that it preserves the handedness of
everything it transforms. An attitude is stored in the replay as the active
rotation from the body axes to LVLH, the transpose of the inertial-to-body
convention of the attitude chapters, and composed with this mapping in the
viewer.

Everything fixed in inertial space is placed with the rotation from the
inertial frame to LVLH, recomputed at each instant from the inertial state of
the chief that the replay carries; the center of the Earth is at $-\vect r$
of the chief. The Earth itself is then turned by the Greenwich mean sidereal
angle, $\theta(t) = \theta_0 + \omega_E t$, with $\theta_0$ from the epoch of
the run by the IAU 1982 expression (checked against Vallado's example 3-5).
The ground under the spacecraft is therefore the real ground at that time.

## What is drawn

**The Earth.** The surface is NASA's Blue Marble, the lights of the cities on
the night side its Black Marble, and the clouds are those of one real day:
the reference epoch, taken from the true-colour mosaics of VIIRS and MODIS
served by NASA GIBS, with the median of three instruments to remove the sun
glint that each sees in a different place. A mask of the water makes the
oceans reflect the Sun, and a shell of atmosphere scatters blue light on the
day side and red light along the terminator. `web/tools/make_textures.py`
rebuilds the textures, for another day if wanted.

**The light.** The Sun is in its direction of the simulated epoch, and its
light fades through the penumbra with the fraction of its disc in view, from
the conical shadow model of {doc}`../mission/illumination`. The spacecraft cast shadows on each other, the
Earth lights them from below in proportion to its lit fraction, and their
insulation and panels reflect it.

**The spacecraft.** Their boxes and wings have the dimensions of the
configured shapes; the details (insulation, radiators, docking mechanisms
with their petals and latches, the sensor head, the thruster nozzles) make
them read as spacecraft. When a replay carries the extensions of Part X, the
viewer draws them too: the nozzles where the thruster layout of
{doc}`../extended/contact` puts them, and, during a capture, the ring of the
deputy moving with the stroke of its platform.

**Guidance and navigation.** The trajectory is coloured by phase. The
approach corridor and the corridor of the abort logic are drawn at the port.
The green ellipsoid is the three-sigma uncertainty of the navigation
estimate, from the position covariance of the filter. The cyan outline is
the commanded attitude. The line of sight of the relative sensor is green
while it measures and red while it does not, and its field of view is drawn
from the sensor. For the tumbling target of {doc}`../extended/tumbling`, a
green outline shows its estimated attitude, and the sensor view marks the
keypoints that the camera detected.
In the sensor view, *Save frame and label* writes the image of the camera,
rendered at its own resolution and focal length, with a JSON label holding
the true pose of the target in the camera frame and the pixels of its
keypoints: a labelled synthetic image of the kind a keypoint detector is
trained on (see the companion project ios-pose-estimation), taken from the
same scene that the closed loop flew. A unit test of the viewer checks that
these labels put the keypoints where the simulated camera detected them.
The plumes come out of the nozzles that fire, and an arrow shows their
force on the chief when it is modelled ({doc}`../extended/contact`).

**The timeline and the plots.** The timeline shows the phases, the events
(burns, phase changes, aborts, supervisor actions, capture), the intervals
without relative measurements and the eclipses. The plots (distance between
the ports, closing speed against distance with the abort threshold and the
acceptance box at contact, navigation error against its bound, velocity
change, attitude errors, wheel momentum, plume force, capture loads and
stroke) follow the playback, and a click on them or on the timeline moves to
that moment.

**The cameras.** *Overview* frames both spacecraft and zooms continuously,
with the mouse wheel, from metres to the whole Earth, turning toward its
center as it goes. *Side* looks along the orbit normal, as the trajectory
plots. *Chase* follows the deputy. *Sensor* looks through its sensor.
*Approach* frames the whole approach, kilometres wide, with the axes of the
LVLH frame and their distances. *Orbit* shows the orbits of both spacecraft
around the Earth with the ground track.

**A campaign.** The replay of a Monte Carlo campaign draws every run, coloured
by its outcome, with the conditions at contact of all runs and the velocity
change of each; any run can be selected and played, and rebuilt at full
resolution from its seed (see {doc}`../reproduction/platform`).

## In the code

`viz/viewer.py` holds `export_viewer`, which writes the page of a
`SimulationResult`, and `export_html`, which writes the page of any replay.
The application is in `web/src`: `replay/format.ts` reads the replay files,
`scene/` builds the Earth, the spacecraft and the aids, `ui/` the timeline,
the plots and the pages, `app.ts` puts them together. `npm run build` in
`web/` rebuilds it and copies it into the package; the continuous integration
checks that the copy is the build of its source.

The state of the page can be set in its address, which makes it possible to
link to a moment of a run: `t` (seconds), `cam` (`overview`, `side`, `chase`,
`port`, `approach`, `orbit`), `play` (0 or 1), `speed`, `layers` (for example
`-corridor,-plots`), `run` (the address of a replay file) and `server` (the
address of a simulation server).

## In the notebook

{doc}`../examples/21_docking_3d_viewer/docking_3d_viewer` exports the viewer
of the reference mission, checks the attitude at contact and the position of
the Earth at the epoch, and exports a second viewer for a run in which the
relative sensor is lost and the deputy performs the collision avoidance
maneuver.

## References

1. three.js, a JavaScript library for 3D graphics, <https://threejs.org>.
2. NASA Earth Observatory, Blue Marble and Black Marble; NASA Global Imagery
   Browse Services (GIBS), <https://earthdata.nasa.gov/gibs>.
3. D. A. Vallado, *Fundamentals of Astrodynamics and Applications*, 4th ed.,
   Microcosm Press, 2013, section 3.5.
