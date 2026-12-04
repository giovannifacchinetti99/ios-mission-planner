# The replay platform

A simulation that only its author can run is a claim. Every chapter of this
book has checked its models against an independent reference, in a notebook
that anyone can run again; this last part does the same for the runs
themselves. It describes how a run of the closed loop of Parts VI to X
becomes something anyone can open, check and run again: a replay file that
carries the run with its scenario and the version of the code, a command
line that reproduces it, a gallery on the website whose results the
continuous integration verifies, and a server that runs new missions for
people who have nothing installed. The viewer of {doc}`../visualization/viewer`
is how a replay is looked at.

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

## Why a run can be reproduced

A run of the closed loop is a deterministic function of its scenario. Every
random draw, the noise of the sensors, the errors of the thrusters, the
dispersions of a campaign, comes from one generator seeded by the scenario;
the Taylor integrator of the truth model takes the same steps for the same
state and tolerance; the optimizer of the predictive controller returns the
same solution for the same problem. A campaign gives each run the seed of the
campaign plus its index, so the order in which parallel workers finish does
not matter. The same scenario, on the same machine and with the same code,
gives the same run to the last bit, which is what the hash of the scenario
and the commit in the provenance pin down.

Across machines the guarantee weakens in a precise way. The libraries
underneath, the linear algebra and the elementary functions, may round
differently, by a unit in the last place, depending on the processor and on
how they were built. In a smooth computation such differences stay at that
level. In a closed loop they can cross a threshold, a correction skipped
because it is just below its minimum or a phase that changes one step
later, and from there the two runs differ by more than rounding, though not
in their outcome. The tolerances of a reproduction are set for that: the
outcome and the reason of an abort must be the same, the duration, the
velocity change, the propellant and the conditions at contact must agree to
within what such a threshold can move. They are chosen, not derived, and the
check of the gallery is the evidence that they suffice: the continuous
integration reproduces on Linux the results recorded on Windows.

The website itself is reproducible in the same sense. The replay files are
compressed without a time stamp, so the same run gives the same bytes, and
the continuous integration rebuilds the viewer from its source and fails if
the copy shipped with the package differs from it by a byte.

## The gallery and its check

The scenarios of the gallery are the documents of the folder `gallery/`: the
reference mission, the far range, a tumbling target, every perturbation on,
the loss of the relative sensor, a DART-like velocity bias, a contact too
gentle for the latches, a Monte Carlo campaign, and the complete mission of
{doc}`../extended/complete_mission`. The website is built by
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

## In the code

`sim/serialization.py` turns a `SimulationConfig` into plain data and back,
`config_to_dict` and `config_from_dict`, with `config_hash`, `load_config` and
`save_config`. The package `replay` holds the rest: `container.py` the file
format, `encode_replay`, `decode_replay` and `read_replay`; `build.py`
`replay_from_result`, which writes the replay of a `SimulationResult`,
`run_summary` and `compare_summaries` with `REPRODUCTION_TOLERANCES`;
`campaign.py` `replay_from_campaign`; `reproduce.py` `reproduce`;
`provenance.py` the record of the code and the libraries; `gallery.py`
`build_gallery`; and `cli.py` the command line, also installed as
`ios-replay`. The server is `server/app.py`, whose `create_app` builds the
web service from its settings.

## In the notebook

{doc}`../examples/28_replay_platform/replay_platform` writes a replay, reads
its header and channels, reproduces it, extracts its scenario, and rebuilds
one run of a campaign from its seed.

## References

1. J. F. Claerbout, M. Karrenbach, "Electronic Documents Give Reproducible
   Research a New Meaning," *SEG Technical Program Expanded Abstracts*,
   1992.
2. R. D. Peng, "Reproducible Research in Computational Science," *Science*,
   334(6060), 2011.
3. G. K. Sandve, A. Nekrutenko, J. Taylor, E. Hovig, "Ten Simple Rules for
   Reproducible Computational Research," *PLoS Computational Biology*,
   9(10), 2013.
4. D. Goldberg, "What Every Computer Scientist Should Know About
   Floating-Point Arithmetic," *ACM Computing Surveys*, 23(1), 1991.
