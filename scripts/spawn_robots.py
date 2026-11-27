"""Put the rover and the helicopter into a running Gazebo world, at the mission start.

    # first, in another terminal:
    PYTHONPATH=$PWD/gazebo/systems:$PYTHONPATH gz sim -r data/gazebo/jezero_landing.sdf
    python scripts/spawn_robots.py --patch landing

The rover is set down facing east; the helicopter stands beside it. The window's camera moves to them.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import gz_tools
import numpy as np

from marsscout.config import load_config
from marsscout.heightmap import from_terrain
from marsscout.terrain import from_config

MODELS = Path("data/models")
ROVER_DROP_M = 0.3  # the rover is let go this far above the ground and settles on its suspension
HELICOPTER_EAST_M = 5.0  # where the helicopter stands, measured from the rover
CAMERA_OFFSET_M = (-9.0, -7.0, 4.0)  # camera position, measured from the rover
CAMERA_YAW_PITCH = (0.66, 0.25)  # looking back at the rover, a little downwards


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/default.yaml")
    parser.add_argument("--patch", choices=["landing", "rough"], default="landing")
    args = parser.parse_args()

    cfg = load_config(args.config, args.patch)
    hm = from_terrain(from_config(cfg["terrain"]))
    row, col = (int(v) for v in cfg["mission"]["start_m"])
    x, y = hm.to_world(row, col)
    world = f"jezero_{args.patch}"

    gz_tools.spawn(world, MODELS / "rover" / "model.sdf", x, y, hm.z()[row, col] + ROVER_DROP_M)
    side = int(HELICOPTER_EAST_M / hm.cell_m)
    gz_tools.spawn(
        world, MODELS / "helicopter" / "model.sdf", x + HELICOPTER_EAST_M, y, hm.z()[row, col + side]
    )

    # Camera orientation as a quaternion: yaw about z, then pitch about the turned y axis.
    yaw, pitch = CAMERA_YAW_PITCH
    cy, sy, cp, sp = np.cos(yaw / 2), np.sin(yaw / 2), np.cos(pitch / 2), np.sin(pitch / 2)
    camera = (
        f"pose: {{position: {{x: {x + CAMERA_OFFSET_M[0]}, y: {y + CAMERA_OFFSET_M[1]}, "
        f"z: {hm.z()[row, col] + CAMERA_OFFSET_M[2]}}}, "
        f"orientation: {{x: {-sy * sp}, y: {cy * sp}, z: {sy * cp}, w: {cy * cp}}}}}"
    )
    gz_tools.service("/gui/move_to/pose", "gz.msgs.GUICamera", camera)
    print(f"{world}: rover at x {x:.0f} m, y {y:.0f} m; helicopter {HELICOPTER_EAST_M:.0f} m east of it")


if __name__ == "__main__":
    main()
