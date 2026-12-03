import json
import time

import pytest
from conftest import make_near_hold_config

fastapi = pytest.importorskip("fastapi")
from fastapi.testclient import TestClient  # noqa: E402

from ios_mission_planner.replay import decode_replay  # noqa: E402
from ios_mission_planner.server.app import Settings, create_app  # noqa: E402
from ios_mission_planner.sim.serialization import config_to_dict  # noqa: E402


@pytest.fixture
def client(tmp_path):
    settings = Settings(workers=0, cache=tmp_path / "cache", max_duration=5000.0, max_campaign_runs=3, rate=4)
    with TestClient(create_app(settings)) as client:
        yield client


def _document(**overrides):
    config = make_near_hold_config()
    config.max_duration = 2000.0
    document = {"title": "Near hold", "kind": "run", "config": json.loads(json.dumps(config_to_dict(config)))}
    document.update(overrides)
    return document


def _wait(client, key, timeout=120.0):
    start = time.time()
    while time.time() - start < timeout:
        status = client.get(f"/api/runs/{key}").json()
        if status["status"] in ("done", "failed"):
            return status
        time.sleep(0.2)
    raise AssertionError("the run did not finish")


def test_health_and_defaults(client):
    health = client.get("/api/health").json()
    assert health["status"] == "ok" and health["limits"]["max_duration"] == 5000.0
    defaults = client.get("/api/defaults").json()
    assert defaults["config"]["chief"]["altitude_km"] == 500.0 and "position_offset" in defaults["dispersions"]


def test_a_document_runs_and_its_replay_downloads_and_is_cached(client):
    started = client.post("/api/runs", json={"document": _document()})
    assert started.status_code == 202
    status = _wait(client, started.json()["id"])
    assert status["status"] == "done", status
    replay = decode_replay(client.get(status["replay"]).content)
    assert replay.summary["outcome"] == "docked" and replay.header["title"] == "Near hold"

    # the same mission again is answered from the cache
    again = client.post("/api/runs", json={"document": _document()}).json()
    assert again["id"] == started.json()["id"] and again["status"] == "done"


def test_bad_requests_are_refused(client):
    assert client.post("/api/runs", json={"nothing": 1}).status_code == 400
    response = client.post("/api/runs", json={"document": {"config": {"chief": {"altitud_km": 1}}}})
    assert response.status_code == 400 and "altitud" in response.json()["detail"]
    response = client.post("/api/runs", json={"document": _document(config={"max_duration": 1e6})})
    assert response.status_code == 400 and "max_duration" in response.json()["detail"]
    response = client.post("/api/runs", json={"document": _document(kind="campaign", campaign={"n_runs": 10})})
    assert response.status_code == 400
    assert client.get("/api/runs/unknown").status_code == 404
    assert client.get("/api/runs/unknown/replay").status_code == 404


def test_one_run_of_a_campaign_is_rebuilt_from_its_seed(client):
    body = {"scenario": _document()["config"], "dispersions": {"position_offset": 0.05, "velocity_offset": 0.001,
                                                                "navigation_position_error": 0.02},
            "seed": 2, "title": "seed 2"}
    started = client.post("/api/campaign-runs", json=body)
    assert started.status_code == 202
    status = _wait(client, started.json()["id"])
    assert status["status"] == "done", status
    replay = decode_replay(client.get(status["replay"]).content)
    assert replay.header["scenario"]["seed"] == 2


def test_the_rate_of_submissions_is_limited(client):
    codes = [client.post("/api/runs", json={"document": _document(title=f"run {k}", config={"seed": k, "max_duration": 1.0})}).status_code
             for k in range(6)]
    assert codes[:4] == [202] * 4 and 429 in codes[4:]
