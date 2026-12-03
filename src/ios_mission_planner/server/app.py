"""
The simulation server of the replay platform: a small web service that runs
scenario documents and returns their replays, so that the website can run
new missions for people who have nothing installed.

    uvicorn ios_mission_planner.server.app:app --host 0.0.0.0 --port 8000

or, with the Docker image of server/Dockerfile, which also serves the
viewer on the same address.

    GET  /api/health                 version of the code, queue
    GET  /api/defaults               the reference scenario and dispersions
    POST /api/runs                   {"document": {...}}: start a run or a campaign
    POST /api/campaign-runs          {"scenario", "dispersions", "seed"}: one run of a campaign
    GET  /api/runs/{id}              status and progress
    GET  /api/runs/{id}/replay       the replay file

Runs are cached by the hash of what determines them, the scenario, the kind
of run and the commit of the code: asking twice for the same mission costs
nothing the second time, and a link to a run is a link to a mission. The
limits below keep a public server usable: a cap on the simulated duration
and on the runs of a campaign, a cap on the requests per minute from one
address, and a bounded pool of worker processes.

Settings come from environment variables:

    IOS_SERVER_WORKERS            worker processes (0: threads, for tests)    2
    IOS_SERVER_CACHE              folder of the cached replays                 ./replay-cache
    IOS_SERVER_MAX_DURATION       longest simulated duration [s]               40000
    IOS_SERVER_MAX_CAMPAIGN_RUNS  most runs of a campaign                      60
    IOS_SERVER_RATE               submissions per minute from one address     12
    IOS_SERVER_ORIGINS            allowed origins (CORS), comma separated      *
    IOS_SERVER_SITE               folder of the built viewer to serve at /    (none)
"""

import hashlib
import json
import os
import threading
import time
import traceback
import uuid
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path


@dataclass
class Settings:
    workers: int = 2
    cache: Path = Path("replay-cache")
    max_duration: float = 40000.0
    max_campaign_runs: int = 60
    rate: int = 12
    origins: list = field(default_factory=lambda: ["*"])
    site: Path = None

    @classmethod
    def from_environment(cls):
        env = os.environ
        site = env.get("IOS_SERVER_SITE")
        return cls(
            workers=int(env.get("IOS_SERVER_WORKERS", 2)),
            cache=Path(env.get("IOS_SERVER_CACHE", "replay-cache")),
            max_duration=float(env.get("IOS_SERVER_MAX_DURATION", 40000.0)),
            max_campaign_runs=int(env.get("IOS_SERVER_MAX_CAMPAIGN_RUNS", 60)),
            rate=int(env.get("IOS_SERVER_RATE", 12)),
            origins=[o.strip() for o in env.get("IOS_SERVER_ORIGINS", "*").split(",") if o.strip()],
            site=Path(site) if site else None,
        )


def _write_progress(path, fraction, message):
    try:
        Path(path).write_text(json.dumps({"progress": float(fraction), "message": message}), encoding="utf-8")
    except OSError:
        pass


def execute(job):
    """
    Run one job in a worker: a scenario document, or one run of a
    campaign, written as a replay file next to its progress file.

    Author: Giovanni Facchinetti, 2026
    """

    from ios_mission_planner.replay.build import replay_from_result
    from ios_mission_planner.replay.campaign import dispersions_from_dict, replay_from_campaign
    from ios_mission_planner.replay.document import document_from_dict
    from ios_mission_planner.sim.monte_carlo import run_monte_carlo, sample_config
    from ios_mission_planner.sim.serialization import config_from_dict
    from ios_mission_planner.sim.simulator import simulate

    progress_path, output = job["progress"], job["output"]
    if job["type"] == "campaign-run":
        base = config_from_dict(job["scenario"])
        config = sample_config(base, dispersions_from_dict(job.get("dispersions")), int(job["seed"]))
        duration = max(config.max_duration, 1.0)
        result = simulate(config, progress=lambda t, phase: _write_progress(progress_path, t / duration, phase.name.lower()))
        replay = replay_from_result(result, job.get("title") or f"Run with seed {job['seed']}",
                                    "One run of a Monte Carlo campaign, rebuilt from its seed.")
    else:
        document = document_from_dict(job["document"])
        if document.kind == "campaign":
            campaign = run_monte_carlo(
                document.config, document.dispersions, n_runs=document.n_runs, first_seed=document.first_seed,
                trajectory_step=document.trajectory_step,
                progress=lambda done: _write_progress(progress_path, done / document.n_runs, f"{done} runs done"),
            )
            replay = replay_from_campaign(campaign, document.config, document.dispersions, document.title,
                                          document.description)
        else:
            duration = max(document.config.max_duration, 1.0)
            result = simulate(document.config,
                              progress=lambda t, phase: _write_progress(progress_path, t / duration, phase.name.lower()))
            replay = replay_from_result(result, document.title, document.description,
                                        far_step=document.far_step, near_range=document.near_range)
    replay.save(output)
    _write_progress(progress_path, 1.0, "done")
    return str(output)


class JobQueue:
    """The jobs of the server: submitted, running, done or failed, with their cache."""

    def __init__(self, settings):
        self.settings = settings
        settings.cache.mkdir(parents=True, exist_ok=True)
        if settings.workers > 0:
            self.pool = ProcessPoolExecutor(max_workers=settings.workers)
        else:
            self.pool = ThreadPoolExecutor(max_workers=1)
        self.jobs = {}
        self.lock = threading.Lock()

    def key(self, payload):
        from ios_mission_planner.replay.provenance import provenance

        code = provenance().get("git_commit") or provenance().get("version")
        text = json.dumps({"payload": payload, "code": code}, sort_keys=True, separators=(",", ":"))
        return hashlib.sha256(text.encode("utf-8")).hexdigest()[:32]

    def submit(self, payload, title):
        key = self.key(payload)
        output = self.settings.cache / f"{key}.iosr"
        with self.lock:
            if output.exists():
                job = {"id": key, "status": "done", "title": title, "progress": 1.0, "message": "from the cache",
                       "output": output}
                self.jobs[key] = job
                return job
            running = self.jobs.get(key)
            if running and running["status"] in ("queued", "running"):
                return running
            job = {"id": key, "status": "queued", "title": title, "progress": 0.0, "message": "",
                   "output": output, "created": time.time()}
            self.jobs[key] = job
        task = dict(payload, progress=str(self.settings.cache / f"{key}.progress"), output=str(output))
        future = self.pool.submit(execute, task)
        job["status"] = "running"
        future.add_done_callback(lambda f, job=job: self._finished(job, f))
        return job

    def _finished(self, job, future):
        error = future.exception()
        with self.lock:
            if error is None:
                job["status"], job["progress"], job["message"] = "done", 1.0, "done"
            else:
                job["status"] = "failed"
                job["error"] = "".join(traceback.format_exception_only(type(error), error)).strip()

    def status(self, key):
        job = self.jobs.get(key)
        if job is None:
            output = self.settings.cache / f"{key}.iosr"
            if output.exists():
                return {"id": key, "status": "done", "progress": 1.0, "replay": f"/api/runs/{key}/replay"}
            return None
        progress_path = self.settings.cache / f"{key}.progress"
        if job["status"] == "running" and progress_path.exists():
            try:
                data = json.loads(progress_path.read_text(encoding="utf-8"))
                job["progress"], job["message"] = data["progress"], data["message"]
            except (OSError, ValueError, KeyError):
                pass
        result = {k: job[k] for k in ("id", "status", "title", "progress", "message") if k in job}
        if "error" in job:
            result["error"] = job["error"]
        if job["status"] == "done":
            result["replay"] = f"/api/runs/{key}/replay"
        return result

    @property
    def counts(self):
        statuses = [job["status"] for job in self.jobs.values()]
        return {s: statuses.count(s) for s in ("queued", "running", "done", "failed")}


def create_app(settings=None):
    """
    The FastAPI application of the server.

    Author: Giovanni Facchinetti, 2026
    """

    from fastapi import FastAPI, HTTPException, Request
    from fastapi.middleware.cors import CORSMiddleware
    from fastapi.responses import FileResponse

    from ios_mission_planner.replay.campaign import dispersions_from_dict, dispersions_to_dict
    from ios_mission_planner.replay.document import document_from_dict
    from ios_mission_planner.replay.provenance import provenance
    from ios_mission_planner.sim.config import SimulationConfig
    from ios_mission_planner.sim.monte_carlo import Dispersions
    from ios_mission_planner.sim.serialization import config_from_dict, config_to_dict

    settings = settings or Settings.from_environment()
    queue = JobQueue(settings)
    app = FastAPI(title="ios-mission-planner replay server", version=provenance().get("version") or "0")
    app.add_middleware(CORSMiddleware, allow_origins=settings.origins, allow_methods=["GET", "POST"],
                       allow_headers=["*"])
    app.state.queue = queue
    recent = {}

    def check_rate(request):
        address = request.client.host if request.client else "unknown"
        now = time.time()
        stamps = [s for s in recent.get(address, []) if now - s < 60.0]
        if len(stamps) >= settings.rate:
            raise HTTPException(429, "too many runs from this address: wait a minute")
        recent[address] = stamps + [now]

    def check_limits(config, runs=1):
        if config.max_duration > settings.max_duration:
            raise HTTPException(400, f"max_duration is limited to {settings.max_duration:.0f} s on this server")
        if runs > settings.max_campaign_runs:
            raise HTTPException(400, f"a campaign is limited to {settings.max_campaign_runs} runs on this server")

    @app.get("/api/health")
    def health():
        info = provenance()
        return {"status": "ok", "version": info.get("version"), "commit": info.get("git_commit"),
                "jobs": queue.counts, "limits": {"max_duration": settings.max_duration,
                                                  "max_campaign_runs": settings.max_campaign_runs}}

    @app.get("/api/defaults")
    def defaults():
        return {"config": config_to_dict(SimulationConfig()), "dispersions": dispersions_to_dict(Dispersions())}

    @app.post("/api/runs", status_code=202)
    def submit(body: dict, request: Request):
        document = body.get("document")
        if not isinstance(document, dict):
            raise HTTPException(400, "the body must be {\"document\": {...}}")
        try:
            parsed = document_from_dict(document)
        except (ValueError, TypeError) as error:
            raise HTTPException(400, f"invalid scenario: {error}")
        check_limits(parsed.config, parsed.n_runs if parsed.kind == "campaign" else 1)
        check_rate(request)
        job = queue.submit({"type": "document", "document": document}, parsed.title)
        return queue.status(job["id"])

    @app.post("/api/campaign-runs", status_code=202)
    def submit_campaign_run(body: dict, request: Request):
        try:
            config = config_from_dict(body.get("scenario") or {})
            dispersions_from_dict(body.get("dispersions"))
            seed = int(body["seed"])
        except (ValueError, TypeError, KeyError) as error:
            raise HTTPException(400, f"invalid request: {error}")
        check_limits(config)
        check_rate(request)
        payload = {"type": "campaign-run", "scenario": body.get("scenario") or {},
                   "dispersions": body.get("dispersions") or {}, "seed": seed, "title": body.get("title")}
        job = queue.submit(payload, body.get("title") or f"seed {seed}")
        return queue.status(job["id"])

    @app.get("/api/runs/{key}")
    def status(key: str):
        result = queue.status(key)
        if result is None:
            raise HTTPException(404, "no such run")
        return result

    @app.get("/api/runs/{key}/replay")
    def replay(key: str):
        if not key.isalnum():
            raise HTTPException(404, "no such run")
        path = settings.cache / f"{key}.iosr"
        if not path.exists():
            raise HTTPException(404, "the replay is not ready")
        return FileResponse(path, media_type="application/octet-stream", filename=f"{key}.iosr")

    if settings.site is not None and Path(settings.site).exists():
        from fastapi.staticfiles import StaticFiles

        app.mount("/", StaticFiles(directory=settings.site, html=True), name="site")

    return app


def __getattr__(name):
    # the application is built on first use, so that importing this module
    # (for the tests, or for the documentation) starts no worker
    if name == "app":
        value = create_app()
        globals()["app"] = value
        return value
    raise AttributeError(name)
