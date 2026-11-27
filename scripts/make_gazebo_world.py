"""Write a Gazebo world for one terrain patch: a 16-bit heightmap image, a ground texture and the world file.

python scripts/make_gazebo_world.py --patch landing
gz sim data/gazebo/jezero_landing.sdf
"""

from __future__ import annotations

import argparse
from pathlib import Path
from string import Template

import gz_tools
import numpy as np
from PIL import Image
from scipy.ndimage import map_coordinates

from marsscout.config import load_config
from marsscout.heightmap import PIXEL_MAX, Heightmap, from_terrain
from marsscout.terrain import Terrain, from_config

TEMPLATE = Path(__file__).resolve().parents[1] / "gazebo" / "jezero_world.sdf.template"
SOIL_RGB = (0.62, 0.40, 0.26)  # our choice of a Mars-like brown, not taken from images
SUN_DIRECTION = (
    0.5,
    0.3,
    -0.6,
)  # the way the world's sunlight travels (east, north, up); the texture is shaded to match
SHADE_LIMITS = (0.35, 1.5)  # brightness range of the shading, 1 = flat ground
STEEP_DARKENING = 0.4  # share of brightness lost at the rover's slope limit and beyond
MOTTLE = 0.05  # fine random brightness changes, so that motion over featureless ground is visible
MOTTLE_PIXELS = 512
TEXELS_PER_CELL = 2
FLAT_NORMAL_RGB = (128, 128, 255)  # normal-map colour for "the surface points straight out"
VIEW_UP_M = 150.0
VIEW_TILT_YAW = "0.4 0.785"  # looking down a little, towards the north-east
# Settings of a Gazebo window plugin that has nothing to show (it only adds behaviour to the 3D view).
HIDDEN = (
    '<gz-gui><property key="state" type="string">floating</property>'
    '<property key="width" type="double">5</property>'
    '<property key="height" type="double">5</property>'
    '<property key="showTitleBar" type="bool">false</property></gz-gui>'
)


def mottle(seed: int = 0) -> np.ndarray:
    """Smooth random pattern with mean 0 and spread 1 that tiles without seams (Fourier noise is periodic)."""
    rng = np.random.default_rng(seed)
    f = np.hypot(*np.meshgrid(np.fft.fftfreq(MOTTLE_PIXELS), np.fft.fftfreq(MOTTLE_PIXELS)))
    f[0, 0] = 1.0
    noise = np.real(np.fft.ifft2(np.fft.fft2(rng.standard_normal((MOTTLE_PIXELS, MOTTLE_PIXELS))) / f))
    return noise / noise.std()


def ground_texture(hm: Heightmap, max_slope_deg: float) -> np.ndarray:
    """Colour picture draped over the whole heightmap, made from the heights alone.

    Brown, shaded as the world's sun would light each slope (a hillshade) and darker the steeper
    the ground is, so that terrain features show from far away.
    """
    d_south, d_east = np.gradient(hm.z(), hm.cell_m)
    to_sun = -np.array(SUN_DIRECTION) / np.linalg.norm(SUN_DIRECTION)
    # The ground's upward normal is (-d_east, d_south, 1); brightness is relative to flat ground.
    lit = (
        (-d_east * to_sun[0] + d_south * to_sun[1] + to_sun[2])
        / np.sqrt(1 + d_east**2 + d_south**2)
        / to_sun[2]
    )
    slope_deg = np.degrees(np.arctan(np.hypot(d_south, d_east)))
    shade = np.clip(lit, *SHADE_LIMITS) * (1 - STEEP_DARKENING * np.clip(slope_deg / max_slope_deg, 0, 1))

    # Texel centres in heightmap pixels: the picture spans from the first to the last pixel.
    texels = TEXELS_PER_CELL * (len(shade) - 1)
    centres = (np.arange(texels) + 0.5) / TEXELS_PER_CELL
    shade = map_coordinates(shade, np.meshgrid(centres, centres, indexing="ij"), order=1)
    shade *= 1 + MOTTLE * np.tile(mottle(), (texels // MOTTLE_PIXELS, texels // MOTTLE_PIXELS))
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
    terrain = from_config(cfg["terrain"])
    hm = from_terrain(terrain)

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    image = out / f"jezero_{args.patch}_heightmap.png"
    Image.fromarray(hm.pixels).save(image)
    texture = out / f"jezero_{args.patch}_ground.png"
    Image.fromarray(ground_texture(hm, cfg["traversability"]["max_slope_deg"])).save(texture)
    Image.new("RGB", (4, 4), FLAT_NORMAL_RGB).save(out / "flat_normal.png")

    pixels = len(hm.pixels)
    world = out / f"jezero_{args.patch}.sdf"
    world.write_text(
        Template(TEMPLATE.read_text(encoding="utf-8")).substitute(
            patch=args.patch,
            heightmap=image.name,
            relief=f"{hm.relief_m:.4f}",
            visual_side=hm.side_m,
            collision_side=pixels * hm.cell_m,
            camera_pose=start_view(hm, terrain),
            hidden=HIDDEN,
            physics=gz_tools.REAL_TIME,
            texture=texture.name,
            sun_direction=" ".join(map(str, SUN_DIRECTION)),
        ),
        encoding="utf-8",
    )

    rows, cols = terrain.shape
    west, north = hm.to_world(0, 0)
    east, south = hm.to_world(rows - 1, cols - 1)
    print(
        f"{world}: {pixels} x {pixels} pixel heightmap of {hm.cell_m} m cells; terrain from x {west:.0f} to "
        f"{east:.0f} m, "
        f"y {south:.0f} to {north:.0f} m; z = 0 is DEM height {hm.z0_m:.2f} m, relief {hm.relief_m:.2f} m, "
        f"height step {1000 * hm.relief_m / PIXEL_MAX:.1f} mm"
    )


if __name__ == "__main__":
    main()
