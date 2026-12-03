"""
Reproduction of a replay: run its scenario again with the code installed
here and compare the outcome with the one recorded.

The comparison is on the numbers that characterize a run (outcome, reason
of an abort, duration, velocity change, conditions at contact), within the
tolerances of REPRODUCTION_TOLERANCES. On the machine that produced the
replay, with the same versions, the reproduction is exact. On another one
the floating-point arithmetic of the libraries can differ in the last
digits, and a closed loop with thresholds and an optimizer can amplify
such differences a little; the tolerances admit that, and nothing more.
"""

from dataclasses import dataclass, field

from ios_mission_planner.replay.build import compare_summaries, run_summary
from ios_mission_planner.replay.campaign import campaign_base
from ios_mission_planner.replay.container import Replay, read_replay
from ios_mission_planner.sim.config import SimulationConfig
from ios_mission_planner.sim.serialization import config_from_dict


@dataclass
class Reproduction:
    """
    Result of a reproduction.

    Attributes
    ----------
    problems : list of str
        Quantities outside their tolerance; empty when reproduced.
    expected, actual : dict
        Summaries of the recorded and of the new run.
    same_code : bool
        Whether the replay was produced by the same commit as the code
        that reproduced it, with no uncommitted change on either side.
    result : SimulationResult
        The new run.

    Author: Giovanni Facchinetti, 2026
    """

    problems: list
    expected: dict
    actual: dict
    same_code: bool
    result: object = field(repr=False, default=None)

    @property
    def reproduced(self):
        return not self.problems


def scenario_of(replay):
    """The SimulationConfig recorded in a run replay."""

    return config_from_dict(replay.header["scenario"], SimulationConfig())


def reproduce(replay, seed=None):
    """
    Run the scenario of a replay again and compare.

    Parameters
    ----------
    replay : Replay or path
    seed : int, optional
        For a campaign replay, the seed of the run to reproduce; required.

    Returns
    -------
    Reproduction

    Author: Giovanni Facchinetti, 2026
    """

    from ios_mission_planner.replay.provenance import provenance
    from ios_mission_planner.sim.monte_carlo import sample_config
    from ios_mission_planner.sim.simulator import simulate

    if not isinstance(replay, Replay):
        replay = read_replay(replay)

    if replay.kind == "campaign":
        if seed is None:
            raise ValueError("give the seed of the run of the campaign to reproduce")
        base, dispersions = campaign_base(replay)
        config = sample_config(base, dispersions, int(seed))
        seeds = [run["seed"] for run in replay.header["runs"]]
        if int(seed) not in seeds:
            raise ValueError(f"the campaign has no run with seed {seed}")
        row = seeds.index(int(seed))
        recorded_run = replay.header["runs"][row]
        contact = []
        if "contact" in replay and not any(value != value for value in replay["contact"][row]):
            contact = [{"name": name, "value": float(value)}
                       for name, value in zip(replay.header["contact_quantities"], replay["contact"][row])]
        expected = {"outcome": recorded_run["outcome"], "abort_reason": recorded_run["abort_reason"],
                    "duration": recorded_run["duration"], "total_delta_v": recorded_run["delta_v"],
                    "contact": contact}
        result = simulate(config)
        actual = run_summary(result)
    else:
        result = simulate(scenario_of(replay))
        expected = replay.header["summary"]
        actual = run_summary(result)

    recorded = replay.header.get("provenance", {})
    current = provenance()
    same_code = (recorded.get("git_commit") is not None and recorded.get("git_commit") == current.get("git_commit")
                 and not recorded.get("git_dirty") and not current.get("git_dirty"))

    return Reproduction(compare_summaries(expected, actual), expected, actual, same_code, result)
