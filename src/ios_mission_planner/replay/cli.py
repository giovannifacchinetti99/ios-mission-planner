"""
Command line of the replay platform.

    python -m ios_mission_planner.replay run SCENARIO.yaml -o run.iosr [--html run.html]
    python -m ios_mission_planner.replay campaign SCENARIO.yaml -o campaign.iosr [--workers 4]
    python -m ios_mission_planner.replay campaign-run CAMPAIGN.iosr --seed 7 -o run.iosr
    python -m ios_mission_planner.replay reproduce RUN.iosr [--seed 7]
    python -m ios_mission_planner.replay info RUN.iosr
    python -m ios_mission_planner.replay scenario RUN.iosr -o scenario.yaml
    python -m ios_mission_planner.replay html RUN.iosr -o run.html
    python -m ios_mission_planner.replay gallery gallery/ -o site/replay [--check expected.json]

A scenario file is a scenario document (see replay.document) or a plain
scenario, the changes to the reference mission nested as SimulationConfig.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import yaml


def _progress(prefix):
    last = [0.0]

    def report(t, phase=None):
        now = time.monotonic()
        if now - last[0] > 2.0:
            last[0] = now
            print(f"\r{prefix} t = {t / 60:6.1f} min", end="", file=sys.stderr, flush=True)

    return report


def _document(path):
    from ios_mission_planner.replay.document import document_from_dict

    data = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    if not ({"config", "kind", "title"} & set(data)):
        data = {"config": data}
    return document_from_dict(data, path)


def run_document(document, workers=1, progress=True):
    """
    Simulate a scenario document and return its replay.

    Author: Giovanni Facchinetti, 2026
    """

    from ios_mission_planner.replay.build import replay_from_result
    from ios_mission_planner.replay.campaign import replay_from_campaign
    from ios_mission_planner.sim.monte_carlo import run_monte_carlo
    from ios_mission_planner.sim.simulator import simulate

    if document.kind == "campaign":
        def counter(done):
            if progress:
                print(f"\r{document.title}: {done}/{document.n_runs} runs", end="", file=sys.stderr, flush=True)

        campaign = run_monte_carlo(
            document.config, document.dispersions, n_runs=document.n_runs, first_seed=document.first_seed,
            workers=workers, trajectory_step=document.trajectory_step, progress=counter,
        )
        if progress:
            print(file=sys.stderr)
        return replay_from_campaign(campaign, document.config, document.dispersions,
                                    document.title, document.description)

    result = simulate(document.config, progress=_progress(document.title) if progress else None)
    if progress:
        print(f"\r{document.title}: {result.outcome} after {result.duration / 60:.1f} min" + " " * 10,
              file=sys.stderr)
    return replay_from_result(result, document.title, document.description,
                              far_step=document.far_step, near_range=document.near_range)


def _cmd_run(arguments):
    from ios_mission_planner.viz.viewer import export_html

    document = _document(arguments.scenario)
    if document.kind != "run":
        raise SystemExit("this scenario is a campaign: use the campaign command")
    replay = run_document(document)
    path = replay.save(arguments.output)
    print(f"wrote {path} ({path.stat().st_size / 1024:.0f} kB): {replay.summary['outcome']}")
    if arguments.html:
        print(f"wrote {export_html(replay, arguments.html)}")


def _cmd_campaign(arguments):
    document = _document(arguments.scenario)
    if arguments.runs:
        document.kind, document.n_runs = "campaign", arguments.runs
    if document.kind != "campaign":
        raise SystemExit("this scenario is a single run: give --runs to fly it as a campaign")
    replay = run_document(document, workers=arguments.workers)
    path = replay.save(arguments.output)
    summary = replay.summary
    print(f"wrote {path}: success {summary['success_rate']:.1%} "
          f"(95% interval {summary['success_interval_95'][0]:.1%} to {summary['success_interval_95'][1]:.1%})")


def _cmd_campaign_run(arguments):
    from ios_mission_planner.replay.build import replay_from_result
    from ios_mission_planner.replay.campaign import campaign_base
    from ios_mission_planner.replay.container import read_replay
    from ios_mission_planner.sim.monte_carlo import sample_config
    from ios_mission_planner.sim.simulator import simulate

    source = Path(arguments.source)
    if source.suffix == ".iosr":
        campaign = read_replay(source)
        base, dispersions = campaign_base(campaign)
        title = campaign.header.get("title", "Campaign")
    else:
        document = _document(source)
        base, dispersions, title = document.config, document.dispersions, document.title
    config = sample_config(base, dispersions, arguments.seed)
    result = simulate(config, progress=_progress(f"seed {arguments.seed}"))
    print(file=sys.stderr)
    replay = replay_from_result(result, f"{title}: run with seed {arguments.seed}",
                                f"One run of the campaign, rebuilt from its seed ({arguments.seed}).")
    path = replay.save(arguments.output)
    print(f"wrote {path}: {result.outcome}")


def _cmd_reproduce(arguments):
    from ios_mission_planner.replay.reproduce import reproduce

    report = reproduce(arguments.replay, seed=arguments.seed)
    print("same code as the replay" if report.same_code else "different or modified code")
    for key in ("outcome", "duration", "total_delta_v"):
        print(f"  {key:15s} recorded {report.expected.get(key)!s:>22}  now {report.actual.get(key)!s:>22}")
    if report.reproduced:
        print("reproduced")
        return 0
    print("NOT reproduced:")
    for line in report.problems:
        print("  " + line)
    return 1


def _cmd_info(arguments):
    from ios_mission_planner.replay.container import read_replay

    replay = read_replay(arguments.replay)
    header = replay.header
    print(f"{header.get('title')} ({header.get('kind')}, format {header.get('format')} v{header.get('version')})")
    provenance = header.get("provenance", {})
    print(f"  code: {provenance.get('package')} {provenance.get('version')} "
          f"commit {str(provenance.get('git_commit'))[:12]}{' (modified)' if provenance.get('git_dirty') else ''}")
    print(f"  scenario hash: {header.get('scenario_hash', '')[:16]}")
    print("  summary: " + json.dumps(header.get("summary"), indent=None, default=str)[:400])
    for name, channel in replay.channels.items():
        print(f"  {name:24s} {str(channel.data.dtype):8s} {str(channel.data.shape):14s} {channel.unit}")


def _cmd_scenario(arguments):
    from ios_mission_planner.replay.container import read_replay

    replay = read_replay(arguments.replay)
    document = {"title": replay.header.get("title"), "description": replay.header.get("description"),
                "kind": replay.kind, "config": replay.header["scenario"]}
    if replay.kind == "campaign":
        document["campaign"] = {"n_runs": len(replay.header["runs"]),
                                "first_seed": min(run["seed"] for run in replay.header["runs"]),
                                "dispersions": replay.header["dispersions"]}
    text = yaml.safe_dump(document, sort_keys=False)
    if arguments.output:
        Path(arguments.output).write_text(text, encoding="utf-8")
        print(f"wrote {arguments.output}")
    else:
        print(text)


def _cmd_html(arguments):
    from ios_mission_planner.replay.container import read_replay
    from ios_mission_planner.viz.viewer import export_html

    print(f"wrote {export_html(read_replay(arguments.replay), arguments.output, textures=arguments.textures)}")


def _cmd_gallery(arguments):
    from ios_mission_planner.replay.gallery import build_gallery

    problems = build_gallery(Path(arguments.directory), Path(arguments.output), workers=arguments.workers,
                             expected=Path(arguments.check) if arguments.check else None,
                             write_expected=Path(arguments.write_expected) if arguments.write_expected else None,
                             only=arguments.only)
    if problems:
        print("the gallery does not reproduce its expected results:")
        for line in problems:
            print("  " + line)
        return 1
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m ios_mission_planner.replay",
                                     description="Run, reproduce and replay in-orbit servicing missions.")
    commands = parser.add_subparsers(dest="command", required=True)

    run = commands.add_parser("run", help="simulate a scenario and write its replay")
    run.add_argument("scenario")
    run.add_argument("-o", "--output", default="run.iosr")
    run.add_argument("--html", help="also write a self-contained viewer page")
    run.set_defaults(handler=_cmd_run)

    campaign = commands.add_parser("campaign", help="run a Monte Carlo campaign and write its replay")
    campaign.add_argument("scenario")
    campaign.add_argument("-o", "--output", default="campaign.iosr")
    campaign.add_argument("--runs", type=int, help="number of runs, overriding the scenario")
    campaign.add_argument("--workers", type=int, default=1)
    campaign.set_defaults(handler=_cmd_campaign)

    one = commands.add_parser("campaign-run", help="rebuild one run of a campaign at full resolution")
    one.add_argument("source", help="campaign replay (.iosr) or scenario document")
    one.add_argument("--seed", type=int, required=True)
    one.add_argument("-o", "--output", default="run.iosr")
    one.set_defaults(handler=_cmd_campaign_run)

    again = commands.add_parser("reproduce", help="run a replay's scenario again and compare")
    again.add_argument("replay")
    again.add_argument("--seed", type=int, help="run of a campaign to reproduce")
    again.set_defaults(handler=_cmd_reproduce)

    info = commands.add_parser("info", help="describe a replay file")
    info.add_argument("replay")
    info.set_defaults(handler=_cmd_info)

    scenario = commands.add_parser("scenario", help="extract the scenario of a replay as YAML")
    scenario.add_argument("replay")
    scenario.add_argument("-o", "--output")
    scenario.set_defaults(handler=_cmd_scenario)

    html = commands.add_parser("html", help="write a self-contained viewer page for a replay")
    html.add_argument("replay")
    html.add_argument("-o", "--output", default="replay.html")
    html.add_argument("--textures", default="embed", help="embed, none, or the URL of a texture folder")
    html.set_defaults(handler=_cmd_html)

    gallery = commands.add_parser("gallery", help="build the gallery of the website from scenario documents")
    gallery.add_argument("directory", help="folder of scenario documents (*.yaml)")
    gallery.add_argument("-o", "--output", required=True, help="folder of the website")
    gallery.add_argument("--workers", type=int, default=1)
    gallery.add_argument("--check", help="expected summaries to compare with (JSON)")
    gallery.add_argument("--write-expected", help="write the summaries as the new expected results (JSON)")
    gallery.add_argument("--only", nargs="*", help="build only these scenarios (file stems)")
    gallery.set_defaults(handler=_cmd_gallery)

    arguments = parser.parse_args(argv)
    return arguments.handler(arguments) or 0


if __name__ == "__main__":
    sys.exit(main())
