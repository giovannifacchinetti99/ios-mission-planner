# The replay platform

A simulation that only its author can run is a claim. This chapter describes
how a run of this package becomes something anyone can open, check and run
again: a replay file that carries the run with its scenario and the version
of the code, a command line that reproduces it, a gallery on the website
whose results the continuous integration verifies, and a server that runs
new missions for people who have nothing installed.

<p><strong><a href="../replay/index.html">&gt;&gt; Open the gallery of the website</a></strong></p>

## The replay file

A replay (extension `.iosr`) is one run, or one Monte Carlo campaign, in a
single compressed file: a header in JSON, then binary channels.

The header holds the title and the description, the complete scenario as
plain data, its hash, the provenance (the package and its version, the commit
of the repository and whether it had uncommitted changes, the versions of
Python, NumPy, SciPy, heyoka.py and OSQP, the platform), the summary of the
run (outcome, reason of an abort, duration, velocity change, propellant,
conditions at contact against their limits, plume loads, capture), the frame
(epoch, sidereal angle, orbit), the geometry of the two spacecraft, the phases
and the events, the hold points and the corridor.

The channels are arrays with one row per sample: time, phase, true and
estimated relative states, the covariance of the estimate, the true,
commanded and estimated attitudes, the thrust, the state of the chief, the
direction of the Sun and the fraction of its disc in view, the conditions of
the ports, and whatever a feature adds (plume loads, capture stroke, attitude
of a tumbling target, detected keypoints). A reader ignores what it does not
know, which lets the format grow; a change that an older reader would
misread increments the version.

A campaign keeps every run at a coarse sampling, with its outcome and its
conditions at contact. It does not need more: a run is fixed by the base
scenario, the dispersions and its seed, so any of them can be rebuilt at full
resolution when asked for.

## Scenarios as data

A `SimulationConfig` is a tree of dataclasses. `sim/serialization.py` turns
it into plain data (dictionaries, lists, numbers, strings) and back, which
JSON and YAML represent exactly. A scenario written by hand lists only what
differs from the reference mission:

```yaml
title: Docking with a turning target
kind: run
config:
  seed: 3
  chief: {angular_velocity: [0.0, 0.0, 0.006981317]}
  initial: {start_hold: 2}
  capture: {enabled: true}
```

and a key that is not a parameter of the scenario is an error, not a silent
no-op: a misspelled parameter cannot stay at its default unnoticed.

## Reproducing a run

```bash
python -m ios_mission_planner.replay reproduce run.iosr
```

runs the scenario of the file again with the code installed and compares
the outcome, the reason of an abort, the duration, the velocity change, the
propellant and the conditions at contact with the ones recorded. On the
machine and the code that produced the replay the reproduction is exact. On
another machine the floating-point arithmetic of the libraries can differ in
the last digits, and a closed loop with thresholds and an optimizer can
amplify such differences a little; the tolerances admit that and nothing
more. The other commands run a scenario (`run`), a campaign (`campaign`),
rebuild one run of a campaign from its seed (`campaign-run`), describe a file
(`info`), extract its scenario (`scenario`), write a viewer page (`html`) and
build the gallery (`gallery`).

## The gallery and its check

The scenarios of the gallery are the documents of the folder `gallery/`: the
reference mission, the far range, a tumbling target, every perturbation on,
the loss of the relative sensor, a DART-like velocity bias, a contact too
gentle for the latches, and a Monte Carlo campaign. The website is built by
the continuous integration, which simulates them with the code being
published; `gallery/expected.json` records what each must produce, and the
build fails if a run no longer reproduces it. The same check runs on every
change, on Linux, against results recorded on Windows: the website never
shows a result that the code no longer computes, and a change of behaviour is
noticed when it is made, not when someone looks.

## Running new missions

The static website plays replays; running new missions needs a server.
`ios_mission_planner.server` is a small web service that runs scenario
documents, and single runs of a campaign from their seed, in a pool of worker
processes, and returns their replays. A run is cached under the hash of its
scenario, its kind and the commit of the code, so the same mission asked
twice is simulated once. Documents are parsed as plain data, unknown keys
refused, and the simulated duration, the size of a campaign and the rate of
submissions are limited, which keeps a public server usable. The Docker image
of `server/Dockerfile` serves the viewer and the server at the same address;
`server/README.md` explains how to deploy it. The *New mission* page of the
viewer edits a scenario and sends it to a server, or writes the document to
run on one's own machine.

## In the notebook

{doc}`../examples/27_replay_platform/replay_platform` writes a replay, reads
its header and channels, reproduces it, extracts its scenario, and rebuilds
one run of a campaign from its seed.
