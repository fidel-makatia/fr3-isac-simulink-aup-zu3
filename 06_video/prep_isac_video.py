"""
Stage 6a — Export compact `video_data.json` + 32-CPI Range-Doppler HUD thumbnails
for the Blender 5.2 Cycles OptiX 1080p film (`render_isac_blender.py` + `composite_isac_video.py`).
"""

from __future__ import annotations

import csv
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.cm as cm
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
RD_THUMBS = HERE / "rd_thumbs"
RD_THUMBS.mkdir(parents=True, exist_ok=True)


def load_geojson_city(scene_dir: Path) -> tuple[list[dict], list[list[list[float]]]]:
    """Load exact rotated Downtown Austin polygon footprints & street centerlines from GeoJSON."""
    b_geo = json.loads((scene_dir / "canyon_buildings.geojson").read_text(encoding="utf-8"))
    s_geo = json.loads((scene_dir / "canyon_streets.geojson").read_text(encoding="utf-8"))

    buildings: list[dict] = []
    for feat in b_geo["features"]:
        h = float(feat["properties"].get("height_m", 18.0))
        geom = feat["geometry"]
        polys = geom["coordinates"] if geom["type"] == "Polygon" else [p[0] for p in geom["coordinates"]]
        ring = polys[0] if geom["type"] == "Polygon" else polys[0]
        pts = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in ring[:-1]]
        if len(pts) >= 3:
            buildings.append({"pts": pts, "h": round(h, 2), "is_glass": bool(h >= 38.0)})

    streets: list[list[list[float]]] = []
    for feat in s_geo["features"]:
        coords = feat["geometry"]["coordinates"]
        streets.append([[round(float(c[0]), 3), round(float(c[1]), 3)] for c in coords])
    return buildings, streets


def main() -> None:
    npz = np.load(ROOT / "02_sionna_isac" / "export" / "isac_rd_maps_32cpi.npz")
    rd_iso_db = npz["rd_maps_iso_db"]  # [32, 64, 64]

    with (ROOT / "02_sionna_isac" / "export" / "sionna_isac_trajectory_32cpi.csv").open("r", encoding="utf-8") as fp:
        sio_rows = list(csv.DictReader(fp))
    with (ROOT / "04_fpga_hil" / "export" / "fpga_silicon_32cpi_tracks.csv").open("r", encoding="utf-8") as fp:
        hw_rows = list(csv.DictReader(fp))
    hil_sum = json.loads((ROOT / "04_fpga_hil" / "export" / "hardware_hil_summary.json").read_text(encoding="utf-8"))
    hfss_sum = json.loads((ROOT / "01_hfss_isac" / "export" / "hfss_isac_summary.json").read_text(encoding="utf-8"))

    # Render 32 crisp Range-Doppler inferno thumbnails (192x192) for the HUD
    cmap = matplotlib.colormaps["inferno"]
    for c in range(32):
        norm = np.clip(rd_iso_db[c] / 30.0, 0.0, 1.0)
        # Flip vertically so Range 0 is at bottom and Range 96m is at top
        rgb = (cmap(norm[::-1, :])[:, :, :3] * 255.0).astype(np.uint8)
        im = Image.fromarray(rgb).resize((208, 156), resample=Image.NEAREST)
        im.save(RD_THUMBS / f"rd_{c:02d}.png")

    buildings, streets = load_geojson_city(ROOT / "02_sionna_isac" / "scene")
    vdata = {
        "bs_pos": npz["bs_pos"].tolist(),
        "veh_pos": npz["veh_pos"].tolist(),
        "uav_pos": npz["uav_pos"].tolist(),
        "buildings": buildings,
        "streets": streets,
        "sio_rows": sio_rows,
        "hw_rows": hw_rows,
        "hil_summary": hil_sum,
        "hfss_summary": hfss_sum,
    }
    (HERE / "video_data.json").write_text(json.dumps(vdata, indent=2), encoding="utf-8")
    print(f"[Stage 6a] Prepared video_data.json ({len(buildings)} buildings, 32 Range-Doppler HUD maps)", flush=True)


if __name__ == "__main__":
    main()
