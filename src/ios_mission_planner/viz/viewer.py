"""
The 3D viewer of a simulation as a self-contained web page.

The viewer itself is a web application, under web/ in the repository,
built into one HTML file that ships with the package (viz/static). Writing
a page for a run inserts into that file the replay of the run and the
Earth textures, encoded in base64: the page then opens in any recent
browser, offline, with no server and nothing to install. The same
application, served by the website, loads replay files instead and lists
the gallery.
"""

import base64
import html
from pathlib import Path

import numpy as np

STATIC = Path(__file__).resolve().parent / "static"
VIEWER = STATIC / "viewer.html"
TEXTURES = {
    "earth_day": "earth_day_2048.jpg",
    "earth_night": "earth_night_2048.jpg",
    "earth_clouds_water": "earth_clouds_water_2048.jpg",
}

DATA_MARK = "@@IOS_REPLAY_DATA@@"
TEXTURE_MARK = "@@IOS_REPLAY_TEXTURES@@"
TITLE_MARK = "@@IOS_REPLAY_TITLE@@"

# LVLH (radial, along-track, cross-track) to the axes of the 3D scene, in
# which the direction of flight is to the right and the radial direction
# is up: (X, Y, Z) = (y, x, -z). The determinant is +1, so rotations keep
# their handedness.
LVLH_TO_SCENE = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


def rotation_to_scene_quaternion(rotation):
    """
    Quaternion (x, y, z, w), in the convention of 3D graphics libraries,
    of a rotation matrix that maps the components of a vector in the
    rotated object to its components in the scene: v_scene = R v_object.

    This is the active convention, the transpose of the inertial-to-body
    matrices used by the attitude modules of this package, which is why
    the conversion has its own function instead of reusing theirs.

    Parameters
    ----------
    rotation : array_like, shape (3, 3)

    Returns
    -------
    numpy.ndarray, shape (4,)

    Author: Giovanni Facchinetti, 2026
    Reference: Shepperd, "Quaternion from Rotation Matrix," Journal of
    Guidance and Control, 1(3), 1978
    """

    from ios_mission_planner.replay.build import quaternions_from_matrices

    return quaternions_from_matrices(np.asarray(rotation, dtype=float)[None])[0]


def _texture_payload(textures, size=2048):
    if textures in (None, "none"):
        return "{}"
    if textures == "embed":
        entries = []
        for name, file in TEXTURES.items():
            data = base64.b64encode((STATIC / "textures" / file).read_bytes()).decode("ascii")
            entries.append(f'"{name}":"data:image/jpeg;base64,{data}"')
        return "{" + ",".join(entries) + "}"
    base = str(textures).rstrip("/")
    return "{" + ",".join(f'"{name}":"{base}/{file.replace("2048", str(size))}"'
                          for name, file in TEXTURES.items()) + "}"


def export_html(replay, path, textures="embed", title=None, texture_size=2048):
    """
    Write the viewer page of a replay.

    Parameters
    ----------
    replay : ios_mission_planner.replay.container.Replay
    path : str or pathlib.Path
    textures : str
        "embed" to carry the Earth textures inside the page (about 1 MB),
        "none" to draw a plain Earth, or the URL of a folder that holds
        them.
    title : str, optional
        Title of the page; the title of the replay by default.
    texture_size : int
        Width of the linked textures, 2048 or 4096 (the website has the
        larger ones); embedded textures are always 2048 wide.

    Returns
    -------
    pathlib.Path

    Author: Giovanni Facchinetti, 2026
    """

    if not VIEWER.exists():
        raise FileNotFoundError(f"{VIEWER} is missing: build the viewer with `npm run build` in web/")

    template = VIEWER.read_text(encoding="utf-8")
    for mark in (DATA_MARK, TEXTURE_MARK, TITLE_MARK):
        if template.count(mark) != 1:
            raise ValueError(f"the viewer page must contain {mark} exactly once")

    payload = base64.b64encode(replay.to_bytes()).decode("ascii")
    page = (template
            .replace(TITLE_MARK, html.escape(title or replay.header.get("title", "Replay")))
            .replace(TEXTURE_MARK, _texture_payload(textures, texture_size))
            .replace(DATA_MARK, payload))

    path = Path(path)
    path.write_text(page, encoding="utf-8")
    return path


def export_viewer(result, path, title=None, far_step=5, near_range=100.0, textures="embed", description=None,
                  texture_size=2048):
    """
    Write a 3D viewer of a simulation as a single HTML file.

    The file contains the replay of the run and the code that plays it
    back: the two spacecraft in the LVLH frame of the chief, the Earth
    below at its true orientation with the clouds and the city lights,
    the Sun where it was, the trajectory, the approach corridor, the
    navigation estimate and its uncertainty, the thruster firings, the
    events on a timeline, and plots that follow the playback. It opens in
    any recent browser, with no server, nothing to install and no network.

    Parameters
    ----------
    result : ios_mission_planner.sim.simulator.SimulationResult
    path : str or pathlib.Path
        Output file.
    title, description : str, optional
    far_step, near_range :
        Sampling, see ios_mission_planner.replay.build.sample_indices.
    textures, texture_size :
        See export_html.

    Returns
    -------
    pathlib.Path

    Author: Giovanni Facchinetti, 2026
    """

    from ios_mission_planner.replay.build import replay_from_result

    replay = replay_from_result(result, title, description, far_step=far_step, near_range=near_range)
    return export_html(replay, path, textures=textures, texture_size=texture_size)
