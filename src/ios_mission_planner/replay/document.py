"""
Scenario documents: a YAML file that describes one entry of the replay
platform, a single run or a campaign, with a title and a description for
the gallery and the scenario itself as the changes to the reference
mission.

    title: Reference docking
    description: The approach from 5 km to contact of the reference mission.
    kind: run                  # or campaign
    config:                    # changes to SimulationConfig, nested as its dataclasses
      seed: 1
    replay:                    # optional: sampling of the replay
      far_step: 5
      near_range: 100.0
    campaign:                  # only for kind: campaign
      n_runs: 60
      first_seed: 1
      dispersions: {}          # changes to Dispersions
"""

from dataclasses import dataclass, field
from pathlib import Path

import yaml

from ios_mission_planner.replay.campaign import dispersions_from_dict
from ios_mission_planner.sim.monte_carlo import Dispersions
from ios_mission_planner.sim.serialization import config_from_dict

_KEYS = {"title", "description", "kind", "config", "replay", "campaign", "tags", "order"}
_REPLAY_KEYS = {"far_step", "near_range"}
_CAMPAIGN_KEYS = {"n_runs", "first_seed", "dispersions", "trajectory_step"}


@dataclass
class ScenarioDocument:
    """
    One scenario of the platform, read from a YAML document.

    Author: Giovanni Facchinetti, 2026
    """

    title: str
    description: str
    kind: str
    config: object
    far_step: int = 5
    near_range: float = 100.0
    n_runs: int = 0
    first_seed: int = 1
    trajectory_step: int = 10
    dispersions: Dispersions = field(default_factory=Dispersions)
    tags: list = field(default_factory=list)
    order: int = 0
    raw: dict = field(default_factory=dict, repr=False)
    path: Path = None


def document_from_dict(data, path=None):
    """
    ScenarioDocument from the content of a YAML document.

    Raises
    ------
    ValueError
        For an unknown key, a kind other than run or campaign, or an
        invalid scenario.

    Author: Giovanni Facchinetti, 2026
    """

    data = dict(data or {})
    unknown = set(data) - _KEYS
    if unknown:
        raise ValueError(f"unknown entries {sorted(unknown)} (known: {sorted(_KEYS)})")
    kind = data.get("kind", "run")
    if kind not in ("run", "campaign"):
        raise ValueError(f"kind must be run or campaign, not {kind!r}")

    replay = dict(data.get("replay") or {})
    if set(replay) - _REPLAY_KEYS:
        raise ValueError(f"unknown replay options {sorted(set(replay) - _REPLAY_KEYS)}")
    campaign = dict(data.get("campaign") or {})
    if set(campaign) - _CAMPAIGN_KEYS:
        raise ValueError(f"unknown campaign options {sorted(set(campaign) - _CAMPAIGN_KEYS)}")
    if kind == "campaign" and int(campaign.get("n_runs", 0)) < 1:
        raise ValueError("a campaign needs campaign.n_runs of at least 1")

    return ScenarioDocument(
        title=str(data.get("title") or (Path(path).stem if path else "Scenario")),
        description=str(data.get("description") or ""),
        kind=kind,
        config=config_from_dict(data.get("config") or {}),
        far_step=int(replay.get("far_step", 5)),
        near_range=float(replay.get("near_range", 100.0)),
        n_runs=int(campaign.get("n_runs", 0)),
        first_seed=int(campaign.get("first_seed", 1)),
        trajectory_step=int(campaign.get("trajectory_step", 10)),
        dispersions=dispersions_from_dict(campaign.get("dispersions")),
        tags=list(data.get("tags") or []),
        order=int(data.get("order", 0)),
        raw=data,
        path=Path(path) if path else None,
    )


def load_document(path):
    """Read a scenario document from a YAML file."""

    return document_from_dict(yaml.safe_load(Path(path).read_text(encoding="utf-8")), path)
