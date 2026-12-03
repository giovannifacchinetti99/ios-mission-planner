# The 3D viewer

The viewer of the replay platform: a TypeScript and three.js application that
plays replay files (`.iosr`) written by `ios_mission_planner.replay`. It is
built into a single HTML file, with every script and style inlined, which is
both the page of the website and the template that
`ios_mission_planner.viz.viewer.export_html` fills with a replay.

```bash
npm ci
npm run dev        # development server on http://localhost:5173
npm test           # unit tests of the replay reader
npm run build      # dist/index.html, copied to src/ios_mission_planner/viz/static/viewer.html
```

The continuous integration fails if the copy in the package is not the build
of this source: after a change here, run `npm run build` and commit the copy.

To see the gallery in the development server, build it into `public/`
(ignored by git):

```bash
python -m ios_mission_planner.replay gallery ../gallery -o public --workers 4
```

## How it is organized

| Path | What it does |
| --- | --- |
| `src/replay/format.ts` | reads replay files: gzip, header, typed channels |
| `src/replay/sampler.ts` | time lookup and interpolation of the channels |
| `src/replay/camera.ts` | label of a frame of the pose camera: true pose and keypoint pixels |
| `src/math/frames.ts` | LVLH, scene, inertial and Earth-fixed frames |
| `src/scene/earth.ts` | the Earth, its atmosphere, the stars, the Sun, the orbits |
| `src/scene/spacecraft.ts` | the two spacecraft, built from the geometry of the replay, and the plumes |
| `src/scene/aids.ts` | trajectory, corridors, uncertainty ellipsoid, line of sight, field of view |
| `src/scene/campaign.ts` | the runs of a Monte Carlo campaign |
| `src/scene/textures.ts` | procedural textures: insulation, solar cells, radiators |
| `src/ui/` | timeline, plots, gallery, run description, scenario editor, server client |
| `src/app.ts` | puts it together: loading, playback, cameras, layers |
| `tools/make_textures.py` | rebuilds the Earth textures from NASA imagery |

## Address parameters

`t` (seconds), `cam` (`overview`, `side`, `chase`, `port`, `approach`,
`orbit`), `play` (0 or 1), `speed`, `layers` (for example
`-corridor,-plots`), `run` (address of a replay file) and `server` (address
of a simulation server, see `../server/README.md`).

## Credits

Earth imagery: NASA Blue Marble and Black Marble (public domain), clouds of
20 March 2026 from VIIRS and MODIS through NASA GIBS, land and water mask from
the OpenStreetMap layer of GIBS (ODbL). three.js is MIT-licensed.
