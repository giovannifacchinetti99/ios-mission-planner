"""
Replay of a Monte Carlo campaign: every run as a coarse trajectory with its
attitude and phase, its outcome and its conditions at contact, and the
recipe to rebuild any of them at full resolution.

A campaign of a hundred runs at full resolution would weigh a hundred
replays. It does not need to: each run is fixed by the base scenario, the
dispersions and its seed (sample_config draws the dispersed scenario from
the seed alone), so the campaign file keeps one sample every few seconds,
enough to see the spread of the trajectories, and the viewer asks for the
full replay of a run, to a server or on the command line, when one is
selected.
"""

import dataclasses
from datetime import datetime, timezone

import numpy as np

from ios_mission_planner.gnc.mission_manager import PHASE_LABELS, Phase
from ios_mission_planner.replay.build import (
    frame_info,
    geometry,
    phase_color,
    quaternions_from_matrices,
    reproduction_command,
)
from ios_mission_planner.replay.container import Channel, Replay
from ios_mission_planner.replay.provenance import provenance
from ios_mission_planner.sim.config import SimulationConfig
from ios_mission_planner.sim.monte_carlo import CONTACT_QUANTITIES, Dispersions
from ios_mission_planner.sim.serialization import config_hash, config_to_dict


def dispersions_to_dict(dispersions):
    return {f.name: float(getattr(dispersions, f.name)) for f in dataclasses.fields(dispersions)}


def dispersions_from_dict(data):
    """Dispersions from a dictionary; missing entries keep their defaults, unknown ones are errors."""

    known = {f.name for f in dataclasses.fields(Dispersions)}
    unknown = set(data or {}) - known
    if unknown:
        raise ValueError(f"not dispersions: {', '.join(sorted(unknown))} (known: {', '.join(sorted(known))})")
    return Dispersions(**{key: float(value) for key, value in (data or {}).items()})


def campaign_summary(campaign):
    """Statistics of a campaign: success rate and its interval, outcomes, contact conditions."""

    lower, upper = campaign.success_interval(0.95)
    return {
        "runs": int(campaign.n_runs),
        "success_rate": float(campaign.success_rate),
        "success_interval_95": [lower, upper],
        "outcomes": campaign.outcome_counts(),
        "contact_statistics": campaign.contact_statistics(),
        "delta_v_mean": float(np.mean(campaign.delta_v)),
        "delta_v_max": float(np.max(campaign.delta_v)),
        "duration_mean": float(np.mean(campaign.duration)),
    }


def replay_from_campaign(campaign, base=None, dispersions=None, title=None, description=None):
    """
    Replay of a Monte Carlo campaign.

    Parameters
    ----------
    campaign : ios_mission_planner.sim.monte_carlo.MonteCarloResult
        Must come from a version of run_monte_carlo that keeps the
        attitude and the phase of the trajectories.
    base : ios_mission_planner.sim.config.SimulationConfig, optional
        The base scenario of the campaign; the one recorded in the
        campaign by default.
    dispersions : ios_mission_planner.sim.monte_carlo.Dispersions, optional
        Likewise.
    title, description : str, optional

    Returns
    -------
    ios_mission_planner.replay.container.Replay

    Author: Giovanni Facchinetti, 2026
    """

    from ios_mission_planner.sim.simulator import approach_geometry

    base = campaign.base if base is None else base
    dispersions = campaign.dispersions if dispersions is None else dispersions
    if base is None:
        raise ValueError("the base scenario of the campaign is needed to reproduce its runs")
    dispersions = Dispersions() if dispersions is None else dispersions
    lengths = [len(t) for t in campaign.trajectory_times]
    offsets = np.concatenate([[0], np.cumsum(lengths)]).astype(np.uint32)

    attitudes = []
    for matrices in campaign.trajectory_attitudes:
        attitudes.append(quaternions_from_matrices(matrices))

    channels = {
        "run_offsets": Channel(offsets, "", "start of each run in the trajectory channels"),
        "traj_t": Channel(np.concatenate(campaign.trajectory_times).astype(np.float32), "s", "time of each sample"),
        "traj_pos": Channel(np.concatenate(campaign.trajectories).astype(np.float32), "m",
                            "true position of the deputy, LVLH"),
        "traj_att": Channel(np.concatenate(attitudes).astype(np.float32), "",
                            "true attitude of the deputy, body to LVLH, (x, y, z, w)"),
        "traj_phase": Channel(np.concatenate(campaign.trajectory_phases).astype(np.uint8), "", "mission phase"),
        "contact": Channel(np.asarray(campaign.contact, dtype=np.float32), "",
                           "conditions at contact, columns as header contact_quantities; NaN without contact"),
        "delta_v": Channel(np.asarray(campaign.delta_v, dtype=np.float32), "m/s", "velocity change of each run"),
        "duration": Channel(np.asarray(campaign.duration, dtype=np.float32), "s", "duration of each run"),
    }

    hold_positions, contact_position = approach_geometry(base)
    limits = {name: (list(bound) if isinstance(bound, tuple) else float(bound))
              for name, bound in campaign.limits.items()}

    header = {
        "kind": "campaign",
        "title": title or "Monte Carlo campaign",
        "description": description or "",
        "created": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "provenance": provenance(),
        "scenario": config_to_dict(base),
        "scenario_hash": config_hash(base),
        "dispersions": dispersions_to_dict(dispersions),
        "reproduce": {
            **reproduction_command(),
            "run": "python -m ios_mission_planner.replay campaign-run <this file> --seed <seed> -o run.iosr",
        },
        "summary": campaign_summary(campaign),
        "runs": [
            {"seed": int(seed), "outcome": outcome, "abort_reason": reason, "violations": list(violations),
             "delta_v": float(dv), "duration": float(duration)}
            for seed, outcome, reason, violations, dv, duration in zip(
                campaign.seeds, campaign.outcomes, campaign.abort_reasons, campaign.violations,
                campaign.delta_v, campaign.duration)
        ],
        "contact_quantities": list(CONTACT_QUANTITIES),
        "limits": limits,
        "frame": frame_info(base),
        "geometry": geometry(base),
        "phases": [{"id": int(p), "label": PHASE_LABELS[p], "color": phase_color(p)} for p in Phase],
        "hold_points": [np.asarray(p, dtype=float).tolist() for p in hold_positions],
        "contact_position": np.asarray(contact_position, dtype=float).tolist(),
        "corridor": {
            "half_angle_deg": float(base.guidance.corridor_half_angle_deg),
            "radius": float(base.guidance.corridor_radius),
        },
        "events": [],
    }

    return Replay(header=header, channels=channels)


def campaign_base(replay):
    """Base scenario and dispersions of a campaign replay."""

    from ios_mission_planner.sim.serialization import config_from_dict

    return config_from_dict(replay.header["scenario"], SimulationConfig()), \
        dispersions_from_dict(replay.header.get("dispersions"))
