"""Write a Gazebo world for one terrain patch: a 16-bit heightmap image, a soil texture and the world file.

    python scripts/make_gazebo_world.py --patch landing
    gz sim data/gazebo/jezero_landing.sdf
"""

from __future__ import annotations

import argparse
from pathlib import Path
from string import Template

import numpy as np
from PIL import Image

from marsscout.config import load_config
from marsscout.heightmap import PIXEL_MAX, Heightmap, from_terrain
from marsscout.terrain import Terrain, from_config

TEMPLATE = Path(__file__).resolve().parents[1] / "gazebo" / "jezero_world.sdf.template"
SOIL_RGB = (0.62, 0.40, 0.26)  # our choice of a Mars-like brown, not taken from images
SOIL_PIXELS = 512
FLAT_NORMAL_RGB = (128, 128, 255)  # normal-map colour for "the surface points straight out"
VIEW_UP_M = 150.0
VIEW_TILT_YAW = "0.4 0.785"  # looking down a little, towards the north-east
# Settings of a Gazebo window plugin that has nothing to show (it only adds behaviour to the 3D view).
HIDDEN = ('<gz-gui><property key="state" type="string">floating</property><property key="width" type="double">5</property>'
          '<property key="height" type="double">5</property><property key="showTitleBar" type="bool">false</property></gz-gui>')


def soil_texture(seed: int = 0) -> np.ndarray:
    """Mottled brown that tiles without seams (noise built from sine waves is periodic).

    Gazebo's renderer crashes on a heightmap without a texture; the mottling also makes motion visible.
    """
    rng = np.random.default_rng(seed)
    f = np.hypot(*np.meshgrid(np.fft.fftfreq(SOIL_PIXELS), np.fft.fftfreq(SOIL_PIXELS)))
    f[0, 0] = 1.0
    noise = np.real(np.fft.ifft2(np.fft.fft2(rng.standard_normal((SOIL_PIXELS, SOIL_PIXELS))) / f))
    shade = 1 + 0.08 * noise / noise.std()
    return np.clip(255 * shade[:, :, None] * np.array(SOIL_RGB), 0, 255).astype(np.uint8)


def start_view(hm: Heightmap, terrain: Terrain) -> str:
    """Camera pose above the terrain's south-west quarter."""
    rows, cols = terrain.shape
    row, col = 3 * rows // 4, cols // 4
    x, y = hm.to_world(row, col)
    return f"{x:.0f} {y:.0f} {hm.z()[row, col] + VIEW_UP_M:.0f} 0 {VIEW_TILT_YAW}"


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/default.yaml")
    parser.add_argument("--patch", choices=["landing", "rough"], default="landing")
    parser.add_argument("--out", default="data/gazebo", help="output folder")
    args = parser.parse_args()

    cfg = load_config(args.config, args.patch)
    terrain = from_config(cfg["terrain"], cfg["seed"])
    hm = from_terrain(terrain)

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    image = out / f"jezero_{args.patch}_heightmap.png"
    Image.fromarray(hm.pixels).save(image)
    Image.fromarray(soil_texture()).save(out / "soil.png")
    Image.new("RGB", (4, 4), FLAT_NORMAL_RGB).save(out / "soil_normal.png")

    pixels = len(hm.pixels)
    world = out / f"jezero_{args.patch}.sdf"
    world.write_text(Template(TEMPLATE.read_text(encoding="utf-8")).substitute(
        patch=args.patch, heightmap=image.name, relief=f"{hm.relief_m:.4f}",
        visual_side=hm.side_m, collision_side=pixels * hm.cell_m, camera_pose=start_view(hm, terrain), hidden=HIDDEN,
    ), encoding="utf-8")

    rows, cols = terrain.shape
    west, north = hm.to_world(0, 0)
    east, south = hm.to_world(rows - 1, cols - 1)
    print(f"{world}: {pixels} x {pixels} pixel heightmap of {hm.cell_m} m cells; terrain from x {west:.0f} to {east:.0f} m, "
          f"y {south:.0f} to {north:.0f} m; z = 0 is DEM height {hm.z0_m:.2f} m, relief {hm.relief_m:.2f} m, "
          f"height step {1000 * hm.relief_m / PIXEL_MAX:.1f} mm")


if __name__ == "__main__":
    main()
