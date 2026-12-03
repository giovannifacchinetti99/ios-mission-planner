"""
The gallery of the website: a folder of scenario documents turned into
replay files and an index that the viewer lists.

Every scenario is simulated with the code being published, so the website
always shows what this version of the package computes. The summaries of
the runs can be compared with expected ones committed with the scenarios:
the continuous integration does so at every change, which turns "the
results are reproducible" from a claim into a test.
"""

import json
import shutil
from datetime import datetime, timezone
from pathlib import Path

from ios_mission_planner.replay.build import compare_summaries
from ios_mission_planner.replay.provenance import provenance

CAMPAIGN_TOLERANCE = {"success_rate": 0.05, "delta_v_mean": 0.03}


def _compact(replay):
    summary = replay.summary
    if replay.kind == "campaign":
        return {
            "runs": summary["runs"], "success_rate": summary["success_rate"],
            "success_interval_95": summary["success_interval_95"], "outcomes": summary["outcomes"],
            "delta_v_mean": summary["delta_v_mean"],
        }
    return {key: summary[key] for key in
            ("outcome", "abort_reason", "duration", "total_delta_v", "propellant", "contact")}


def compare_campaigns(expected, actual):
    problems = []
    if expected.get("runs") != actual.get("runs"):
        problems.append(f"runs: expected {expected.get('runs')}, got {actual.get('runs')}")
    for key, tolerance in CAMPAIGN_TOLERANCE.items():
        a, b = expected.get(key), actual.get(key)
        if a is None or b is None or abs(a - b) > tolerance * max(1.0, abs(a)):
            problems.append(f"{key}: expected {a}, got {b}")
    return problems


def write_defaults(output):
    """
    The reference scenario and the default dispersions, complete, for the
    scenario editor of the website: a document records only its changes
    from these.
    """

    from ios_mission_planner.replay.campaign import dispersions_to_dict
    from ios_mission_planner.sim.config import SimulationConfig
    from ios_mission_planner.sim.monte_carlo import Dispersions
    from ios_mission_planner.sim.serialization import config_to_dict

    defaults = {"config": config_to_dict(SimulationConfig()), "dispersions": dispersions_to_dict(Dispersions())}
    (Path(output) / "defaults.json").write_text(json.dumps(defaults, indent=1), encoding="utf-8")


def scenario_files(directory, only=None):
    from ios_mission_planner.replay.document import load_document

    documents = [load_document(path) for path in sorted(Path(directory).glob("*.yaml"))]
    if only:
        documents = [d for d in documents if d.path.stem in set(only)]
    return sorted(documents, key=lambda d: (d.order, d.path.stem))


def build_gallery(directory, output, workers=1, expected=None, write_expected=None, only=None):
    """
    Simulate every scenario document of a folder and write the gallery.

    Parameters
    ----------
    directory : pathlib.Path
        Folder of scenario documents, one per entry of the gallery.
    output : pathlib.Path
        Folder of the website: the replays go to output/runs, the
        scenarios to output/scenarios, the index to output/gallery.json.
    workers : int
        Processes for the campaigns.
    expected : pathlib.Path, optional
        JSON file of expected summaries, by scenario; each run is compared
        with its entry.
    write_expected : pathlib.Path, optional
        Write the summaries of this build as the new expected results.
    only : list of str, optional
        Names (file stems) of the scenarios to build.

    Returns
    -------
    list of str
        Differences from the expected results; empty if none, or if no
        expected results were given.

    Author: Giovanni Facchinetti, 2026
    """

    from ios_mission_planner.replay.cli import run_document

    output = Path(output)
    (output / "runs").mkdir(parents=True, exist_ok=True)
    (output / "scenarios").mkdir(parents=True, exist_ok=True)

    reference = json.loads(Path(expected).read_text(encoding="utf-8")) if expected else {}
    entries, summaries, problems = [], {}, []

    for document in scenario_files(directory, only):
        name = document.path.stem
        replay = run_document(document, workers=workers)
        replay_path = replay.save(output / "runs" / f"{name}.iosr")
        shutil.copy2(document.path, output / "scenarios" / f"{name}.yaml")

        compact = _compact(replay)
        summaries[name] = compact
        if name in reference:
            if replay.kind == "campaign":
                found = compare_campaigns(reference[name], compact)
            else:
                found = compare_summaries(reference[name], compact)
            problems += [f"{name}: {line}" for line in found]
        elif expected:
            problems.append(f"{name}: no expected result recorded")

        entries.append({
            "id": name, "title": document.title, "description": document.description,
            "kind": document.kind, "tags": document.tags,
            "file": f"runs/{name}.iosr", "scenario": f"scenarios/{name}.yaml",
            "bytes": replay_path.stat().st_size, "summary": compact,
            "scenario_hash": replay.header["scenario_hash"],
        })

    manifest = {
        "format": "ios-replay-gallery", "version": 1,
        "generated": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "provenance": provenance(), "entries": entries,
    }
    (output / "gallery.json").write_text(json.dumps(manifest, indent=1), encoding="utf-8")
    write_defaults(output)

    if write_expected:
        Path(write_expected).write_text(json.dumps(summaries, indent=1, sort_keys=True) + "\n", encoding="utf-8")

    return problems
