"""
Build the Earth textures of the 3D viewer from public NASA imagery.

The viewer draws the Earth with three equirectangular maps, longitude -180
to 180 degrees from left to right and latitude 90 to -90 degrees from top
to bottom:

- earth_day: the surface without clouds, from the Blue Marble Next
  Generation mosaic, with the oceans darkened to the colour they have
  from orbit;
- earth_night: the lights of the cities, from the Black Marble ("The
  Earth at Night"), with the faint blue background removed so that only
  the lights remain;
- earth_clouds_water: two masks in one image, the clouds in the red
  channel and the water in the green one. The clouds are those of one
  real day, taken from the true-colour mosaics of VIIRS on Suomi NPP and
  of MODIS on Terra and Aqua served by NASA GIBS; the median of the three
  removes the sun glint, which each instrument sees in a different place.
  The water mask, from the GIBS land and water layer, tells the viewer
  where the surface reflects the Sun like a mirror.

Every source is public domain (NASA imagery) or open data (the
OpenStreetMap-derived land and water layer of GIBS, ODbL); the viewer
credits them on screen.

Usage:

    python web/tools/make_textures.py --date 2026-03-20 --cache .texture-cache

writes the textures in two sizes, 4096 x 2048 for the website
(web/public/textures) and 2048 x 1024 for the single-file pages written by
export_viewer (src/ios_mission_planner/viz/static/textures).

Author: Giovanni Facchinetti, 2026
"""

import argparse
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image

Image.MAX_IMAGE_PIXELS = None

ROOT = Path(__file__).resolve().parents[2]
SITE_DIR = ROOT / "web" / "public" / "textures"
PACKAGE_DIR = ROOT / "src" / "ios_mission_planner" / "viz" / "static" / "textures"

DAY_URL = "https://upload.wikimedia.org/wikipedia/commons/4/4d/Whole_world_-_land_and_oceans.jpg"
BATHYMETRY_URL = ("https://upload.wikimedia.org/wikipedia/commons/5/56/"
                  "Blue_Marble_Next_Generation_%2B_topography_%2B_bathymetry.jpg")
NIGHT_URL = "https://upload.wikimedia.org/wikipedia/commons/b/ba/The_earth_at_night.jpg"
GIBS = ("https://gibs.earthdata.nasa.gov/wms/epsg4326/best/wms.cgi?SERVICE=WMS&REQUEST=GetMap"
        "&VERSION=1.3.0&LAYERS={layer}&CRS=EPSG:4326&BBOX=-90,-180,90,180&WIDTH=4096&HEIGHT=2048"
        "&FORMAT={format}{time}")
CLOUD_LAYERS = (
    "VIIRS_SNPP_CorrectedReflectance_TrueColor",
    "MODIS_Terra_CorrectedReflectance_TrueColor",
    "MODIS_Aqua_CorrectedReflectance_TrueColor",
)
WATER_LAYER = "OSM_Land_Water_Map"


def fetch(url, path):
    """Download url to path unless it is already there."""

    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        request = urllib.request.Request(url, headers={"User-Agent": "ios-mission-planner-textures/1.0"})
        with urllib.request.urlopen(request, timeout=300) as response:
            path.write_bytes(response.read())
    return path


def load(path, size):
    return np.asarray(Image.open(path).convert("RGB").resize(size, Image.LANCZOS), dtype=np.float32) / 255.0


def smoothstep(low, high, x):
    t = np.clip((x - low) / (high - low), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def water_mask(path, size):
    """1 on water, 0 on land, from the land and water layer of GIBS."""

    grey = np.asarray(Image.open(path).convert("L").resize(size, Image.LANCZOS), dtype=np.float32) / 255.0
    return smoothstep(0.38, 0.46, grey)


def day_map(day_path, bathymetry_path, water, size):
    """Surface colour, with the open ocean toned to its colour from orbit."""

    day = load(day_path, size)
    bathymetry = load(bathymetry_path, size)
    deep = np.array([0.020, 0.055, 0.115], dtype=np.float32)
    # a hint of the bathymetry keeps the shallow seas lighter than the deep ocean
    shelf = 0.55 * deep + 0.45 * np.clip(bathymetry * np.array([0.35, 0.55, 0.75]), 0.0, 1.0)
    ocean = 0.6 * deep + 0.4 * shelf
    w = water[..., None]
    return day * (1.0 - w) + ocean * w


def night_map(night_path, size):
    """City lights only: the warm pixels, without the blue background."""

    night = load(night_path, size)
    r, b = night[..., 0], night[..., 2]
    lights = smoothstep(0.04, 0.35, r - 0.55 * b)
    return np.clip(night * lights[..., None] * 1.4, 0.0, 1.0)


def cloud_map(paths, size):
    """
    Cloud cover of one day: bright and colourless pixels, as the median of
    the instruments that saw them, ignoring the gaps of each mosaic.
    """

    alphas, valid = [], []
    for path in paths:
        image = load(path, size)
        lo, hi = image.min(axis=-1), image.max(axis=-1)
        saturation = (hi - lo) / np.maximum(hi, 1e-3)
        alphas.append(smoothstep(0.35, 0.80, lo) * (1.0 - smoothstep(0.10, 0.30, saturation)))
        valid.append(hi > 0.02)
    alphas, valid = np.array(alphas), np.array(valid)
    # where no instrument has data (the polar night) there is no cloud
    masked = np.where(valid, alphas, np.nan)
    seen = valid.any(axis=0)
    cloud = np.zeros(masked.shape[1:], dtype=np.float32)
    cloud[seen] = np.nanmedian(masked[:, seen], axis=0)
    return cloud


def save(array, path, quality=86):
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.clip(array * 255.0 + 0.5, 0, 255).astype(np.uint8)).save(
        path, quality=quality, optimize=True, progressive=True,
    )
    print(f"wrote {path.relative_to(ROOT)} ({path.stat().st_size / 1024:.0f} kB)")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--date", default="2026-03-20", help="day of the cloud cover, YYYY-MM-DD")
    parser.add_argument("--cache", type=Path, default=ROOT / ".texture-cache", help="download folder")
    arguments = parser.parse_args()

    cache = arguments.cache
    day_path = fetch(DAY_URL, cache / "whole_world_8192.jpg")
    bathymetry_path = fetch(BATHYMETRY_URL, cache / "bmng_topo_bathy_3600.jpg")
    night_path = fetch(NIGHT_URL, cache / "earth_at_night_13500.jpg")
    cloud_paths = [
        fetch(GIBS.format(layer=layer, format="image/jpeg", time=f"&TIME={arguments.date}"),
              cache / f"{layer}_{arguments.date}.jpg")
        for layer in CLOUD_LAYERS
    ]
    water_path = fetch(GIBS.format(layer=WATER_LAYER, format="image/png", time=""), cache / "land_water.png")

    for directory, size in ((SITE_DIR, (4096, 2048)), (PACKAGE_DIR, (2048, 1024))):
        water = water_mask(water_path, size)
        save(day_map(day_path, bathymetry_path, water, size), directory / f"earth_day_{size[0]}.jpg")
        save(night_map(night_path, size), directory / f"earth_night_{size[0]}.jpg", quality=82)
        clouds = cloud_map(cloud_paths, size)
        masks = np.stack([clouds, water, np.zeros_like(water)], axis=-1)
        save(masks, directory / f"earth_clouds_water_{size[0]}.jpg", quality=78)


if __name__ == "__main__":
    main()
