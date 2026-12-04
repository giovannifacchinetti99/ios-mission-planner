# The complete mission

The introduction of this book described one mission: a servicer released on
a parking orbit behind the chief catches up with it, transfers to its orbit,
closes the distance through a sequence of hold points and translates along
a corridor until the ports touch. Every part since has built a piece of the
chain of models that flies it, and every chapter of this part has removed one
of the simplifications of the closed loop of Part VI, each on its own. This
chapter flies the mission whole, in one run, from the parking orbit 70 km
behind and 6 km below the chief to the hard dock, with every model of this
part on, and asks of the result the three questions of Part VII: does the
budget cover what the closed loop spends, is the port lit when the deputy
reaches it, and how often does the mission succeed.

## The scenario

The deputy starts on its parking orbit and drifts toward the chief,
navigating with GNSS, until the guidance of {doc}`far_range` finds the
cheapest moment to leave and flies the Lambert transfer to S1. From S1 the
approach of {doc}`../gnc/guidance_control` takes over: the two-impulse
transfer to S2, the forced approach along the V-bar to S3, and the final
approach to contact. At S3 the lighting gate of
{doc}`../mission/illumination` holds the deputy until the port of the chief
will be lit for the whole final approach. After contact the capture of
{doc}`contact` latches the two spacecraft and retracts the deputy to the hard
dock. Throughout, the truth model of {doc}`third_body` integrates the gravity
of the Sun and the Moon and the pressure of sunlight on both spacecraft,
together with $J_2$ and drag, and the plumes of the deputy push on the chief
whenever they reach it.

Two things are left as in the reference mission. The chief cooperates: it
holds its attitude and carries its marker, since {doc}`tumbling` showed that a
turning target is followed only from the last hold point and changes the
final approach, not the rest of the mission. And no failure is injected: the
failures of Part IX are studied on the final approach, where they act.

The scenario is a document of the gallery of the website,
`gallery/09_complete_mission.yaml`, of a few lines, because a scenario lists
only what differs from the reference. In the run of the notebook the deputy
drifts for an hour and a half, flies the transfer to S1, holds and transfers
to S2 and then to S3, waits there an hour for the light, and docks 4.8 hours
after the start, with a velocity change of 12.2 m/s. The capture latches 0.4
seconds after contact, and the deputy is hard docked 19 seconds after it.

## What the budget does not list

{doc}`../mission/budget` builds a budget line by line from the closed forms
of the earlier chapters, with a margin on each line for its maturity and a
system margin on the total. For the mission as flown the lines are four.
The homing from the parking orbit is budgeted as a Hohmann transfer between
the two circular orbits, 3.3 m/s for 6 km at 500 km of altitude
({doc}`../maneuvers/impulsive`). The transfer from S1 to S2 is the
two-impulse transfer of the linear model with the duration the guidance
uses. The forced approaches from S2 to S3 and from S3 to contact follow the
V-bar in a straight line: with $x = 0$ the radial equation of
{doc}`../relative/hcw` needs the acceleration $2n\dot y$ against the Coriolis
term, which over a distance $\Delta y$ costs

$$
\Delta v = 2n\,\Delta y ,
$$

whatever the speed profile, to which the changes of speed add: up to the
largest speed of the approach and back down to rest at S3, up to the docking
speed for the final approach. The holds are on the V-bar, where the linear
model is in equilibrium: they cost nothing. With 10 percent on the transfers,
which have been validated against the nonlinear motion, 20 percent on the
forced approaches, still preliminary, and a system margin of 10 percent,
the budget is about 10 m/s, of which 8.3 m/s are the nominal lines.

The closed loop spends more than that, and the notebook shows where. The
forced approach to S3 stays within its margin; the transfer from S1 to S2
and the final approach exceed theirs by a few tenths and a few hundredths of
a metre per second, the cost of their corrections. The large differences are
elsewhere. The homing costs more than half again its line, because the
maneuver flown is not the one budgeted: the transfer lasts 0.42 of an orbit
instead of a half, to keep away from the singularity of Lambert's problem,
it is corrected twice, and its burns are finite pulses with errors. And the
holds, which the budget left at zero, cost almost a metre per second, most
of it at S3, where the deputy waited an hour for the light while its
controller held it 20 m from the port against noise, perturbations and the
pulses of its thrusters.

The margins did not cover these differences, and they were not meant to. A
margin on a line covers the uncertainty of its number; it does not cover a
maneuver different from the one budgeted, nor a line that is not on the
list. Those are what the system margin is for, and here it was not enough.
This is the refinement that {doc}`../mission/budget` announced for the
closed-loop simulation: it does not correct the numbers of the budget, it
corrects the list.

## Waiting for the light

The longest phase of the approach is not a maneuver but a wait. The far
range brought the deputy to S3 at a time fixed by the cost of its transfer
alone; the lighting gate then held it there until the port would be lit for
the whole final approach, about an hour, and the hold cost three quarters of
a metre per second, more than four times the final approach. Holding a point is cheap
in the linear model and in a budget; in the closed loop it is a stream of
small corrections, each a pulse of the thrusters, and it is paid by the
hour.

Time spent on a natural orbit, on the other hand, is free: the hour and a
half of drift on the parking orbit cost nothing. The far range has free
parameters that the mission did not use, the moment of departure and the
duration of the transfer, chosen by the guidance for the cost of the transfer
alone. Choosing them also for the light, so that the deputy reaches S3 as a
window opens, would move the wait to where it costs nothing; what that costs
in the transfer is a trade that this chapter leaves open. The lighting
analysis of Part VII would then become an input of the far-range guidance
rather than a gate at the end of the approach.

## How often it succeeds

One run is one draw. A campaign flies the complete mission again with the
hardware and the initial conditions dispersed as in
{doc}`../mission/monte_carlo`, each run from its own seed, and counts the
hard docks: a contact within the limits that the capture then latches and
retracts.
In the 24 runs of the notebook
every contact is within the limits, and every capture latches and retracts
to a hard dock. With no failure in 24 runs the probability of a hard dock is
above 86 percent at 95 percent confidence, which is all a campaign of this
size can claim, as {doc}`../mission/monte_carlo` explained: a claim of 99
percent would need some three hundred runs without a failure.

The campaign answers two more questions. The closing speeds at contact lie
between 7.50 and 7.61 cm/s, all above the 6.9 cm/s at which the capture of
{doc}`contact` latches, by more than five times their whole spread: the
condition that the capture puts on the approach is met, by this guidance,
with a wide margin. And every run spends more than the budget with its
margins, from 12.4 to 13.7 m/s: the shortfall of the budget is a property of
the mission, not of one run.

Every run also ends at the same moment, 4.79 hours after the start. Whatever
happened before, the lighting gate makes the deputy wait at S3 for the same
window; the dispersions of the earlier phases change how long it waits, not
when it docks. The light, not the hardware, sets the timeline of the
mission.

## In the code

The scenario is `gallery/09_complete_mission.yaml`, read with `load_config`
of `sim/serialization.py`; it switches on `far_range.enabled`,
`environment.solar_radiation_pressure`, `environment.third_body`,
`deputy.thrusters.plume_impingement`, `guidance.lighting_gate` and
`capture.enabled`. The budget uses `BudgetLine` and `total_delta_v` of
`budget/margins.py`, `hohmann_transfer` of `dynamics/orbital/maneuvers.py`
and `cw_targeting` of `dynamics/relative/cw.py`. `run_monte_carlo` records
the outcome of the capture of each run in `capture_outcomes`, and
`wilson_interval` gives the interval of a probability.

## In the notebook

{doc}`../examples/27_complete_mission/complete_mission` flies the complete
mission and lists its phases with their durations and velocity changes,
builds the budget of the mission line by line with its margins and compares
it with what the closed loop spent, checks the light on the port during the
final approach, and runs a campaign of the complete mission to estimate the
probability of a hard dock and to compare the closing speeds at contact with
the speed at which the capture latches. The run can be replayed in three
dimensions in the gallery of the website.

## References

1. W. Fehse, *Automated Rendezvous and Docking of Spacecraft*, Cambridge
   University Press, 2003, chapters 2 and 5.
2. J. R. Wertz, D. F. Everett, J. J. Puschell (eds.), *Space Mission
   Engineering: The New SMAD*, Microcosm Press, 2011.
3. European Cooperation for Space Standardization, *ECSS-E-ST-10C, System
   Engineering General Requirements*, 2009.
