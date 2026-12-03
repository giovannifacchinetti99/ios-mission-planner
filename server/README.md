# The simulation server

The website of the replay platform is static: it plays the replays of the
gallery and any replay file you open in it. To run *new* missions from the
browser, without installing anything, it needs this server: a small web
service that runs scenario documents with the package and returns their
replays.

```text
GET  /api/health              version of the code, jobs, limits
GET  /api/defaults            the reference scenario and dispersions
POST /api/runs                {"document": {...}}: a run or a campaign
POST /api/campaign-runs       {"scenario", "dispersions", "seed"}: one run of a campaign
GET  /api/runs/{id}           status and progress
GET  /api/runs/{id}/replay    the replay file
```

A run is identified by the hash of its scenario, its kind and the commit of
the code, and its replay is cached: the same mission asked twice is
simulated once, and the address of a run is the address of a mission.

## On your machine

With the conda environment of the project (it includes FastAPI and
Uvicorn):

```bash
uvicorn ios_mission_planner.server.app:app --port 8000
```

and open the website with `?server=http://localhost:8000` added to its
address, or set the server in the *New mission* page of the viewer.

To serve the viewer from the same address, build it (`npm run build` in
`web/`) and point the server at it:

```bash
IOS_SERVER_SITE=web/dist uvicorn ios_mission_planner.server.app:app --port 8000
```

## With Docker

The image contains both the viewer and the server:

```bash
docker build -f server/Dockerfile -t ios-replay --build-arg GIT_COMMIT=$(git rev-parse HEAD) .
docker run -p 8000:8000 ios-replay
```

Add `--build-arg WITH_GALLERY=1` to simulate the gallery while the image is
built, so that the site opens on the gallery.

## Deploying it

Any service that runs a container will do. Three that have a free or
low-cost tier:

- **Google Cloud Run**: `gcloud run deploy ios-replay --source . --port 8000`
  after moving the Dockerfile to the root, or build and push the image to
  Artifact Registry and deploy it. Give it 2 CPUs and 2 GB of memory; a run
  of the reference mission takes about ten seconds of one CPU.
- **Hugging Face Spaces**: a Space of the Docker kind with this Dockerfile;
  set the port to 8000 in its README.
- **Fly.io**: `fly launch --dockerfile server/Dockerfile`, internal port
  8000.

To let the static website of the project (GitHub Pages) call a server
deployed elsewhere, set the allowed origins:

```bash
IOS_SERVER_ORIGINS=https://<user>.github.io
```

and open the website with `?server=https://<your server>`.

## Limits

A public server must stay usable. The defaults, all set by environment
variables:

| Variable | Meaning | Default |
| --- | --- | --- |
| `IOS_SERVER_WORKERS` | worker processes | 2 |
| `IOS_SERVER_CACHE` | folder of the cached replays | `replay-cache` |
| `IOS_SERVER_MAX_DURATION` | longest simulated duration [s] | 40000 |
| `IOS_SERVER_MAX_CAMPAIGN_RUNS` | most runs of a campaign | 60 |
| `IOS_SERVER_RATE` | submissions per minute from one address | 12 |
| `IOS_SERVER_ORIGINS` | origins allowed to call it (CORS) | `*` |
| `IOS_SERVER_SITE` | folder of the built viewer to serve at `/` | none |

The server runs the code of the package and nothing else: a scenario
document is plain data, parsed by `ios_mission_planner.replay.document`,
and a key that is not a parameter of the scenario is refused.
