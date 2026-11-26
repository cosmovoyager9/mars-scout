"""Check a Gazebo world against the DEM: does the ground in Gazebo sit where the planner's grid says?

    python scripts/check_gazebo_world.py --patch rough

Runs Gazebo without a window on a copy of the world with probes added:
- physics: small boxes are dropped at random points; each must come to rest on the DEM surface;
- rendering: depth cameras look straight down; each pixel's ground height must match the DEM;
- gravity: one box falls from high up; its fall distance and the simulated time give g.
Needs the world from scripts/make_gazebo_world.py and `gz` on the PATH (ROS 2 Jazzy sourced).
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import map_coordinates

from marsscout.config import load_config
from marsscout.heightmap import Heightmap, from_terrain
from marsscout.terrain import from_config

BOX_M = 0.1
DROP_M = 0.02  # gap under each box at the start: a short drop, so it settles where it was put
SETTLE_S = 4.0  # simulated seconds until the boxes are read
CAMERA_UP_M = 100.0
CAMERA_FOV_RAD = 0.4
CAMERA_PIXELS = 201
EDGE_M = 30.0  # probes stay this far inside the terrain
FALL_FROM_M = 2000.0

PLUGINS = """
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>"""
BOX = """
    <model name="box{i}"><pose>{x} {y} {z} 0 0 0</pose><link name="link">
      <inertial><mass>1</mass><inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia></inertial>
      <collision name="c"><geometry><box><size>{s} {s} {s}</size></box></geometry></collision></link></model>"""
CAMERA = """
    <model name="camera{i}"><static>true</static><pose>{x} {y} {z} 0 1.5707963 0</pose><link name="link">
      <sensor name="depth" type="depth_camera"><topic>depth{i}</topic><update_rate>1</update_rate><always_on>1</always_on>
        <camera><horizontal_fov>{fov}</horizontal_fov><image><width>{n}</width><height>{n}</height></image>
          <clip><near>1</near><far>1000</far></clip></camera></sensor></link></model>"""


def gz_message(topic: str, timeout_s: float = 20.0) -> dict:
    out = subprocess.run(["gz", "topic", "-e", "-t", topic, "-n", "1", "--json-output"],
                         check=True, capture_output=True, text=True, timeout=timeout_s).stdout
    return json.loads(out)


def dem_z(hm: Heightmap, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """World height of the heightmap surface at world points, bilinear between cells."""
    rows, cols = hm.to_grid(x, y)
    return map_coordinates(hm.z(), [np.ravel(rows), np.ravel(cols)], order=1).reshape(np.shape(x))


def ground_seen(depth_msg: dict, x0: float, y0: float, z0: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """World points hit by a depth camera at (x0, y0, z0) that looks straight down with image-up = east."""
    n = depth_msg["width"]
    depth = np.frombuffer(base64.b64decode(depth_msg["data"]), dtype="<f4").reshape(n, n).astype(float)
    focal = (n / 2) / np.tan(CAMERA_FOV_RAD / 2)
    v, u = np.mgrid[0:n, 0:n] - (n - 1) / 2
    return x0 - v / focal * depth, y0 - u / focal * depth, z0 - depth


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/default.yaml")
    parser.add_argument("--patch", choices=["landing", "rough"], default="landing")
    parser.add_argument("--world-dir", default="data/gazebo")
    parser.add_argument("--boxes", type=int, default=20)
    parser.add_argument("--cameras", type=int, default=4)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()

    cfg = load_config(args.config, args.patch)
    terrain = from_config(cfg["terrain"], cfg["seed"])
    hm = from_terrain(terrain)
    world_dir = Path(args.world_dir).resolve()
    name = f"jezero_{args.patch}"

    rng = np.random.default_rng(args.seed)
    rows, cols = terrain.shape
    edge = int(EDGE_M / hm.cell_m)
    probe_rows = rng.uniform(edge, rows - 1 - edge, args.boxes)
    probe_cols = rng.uniform(edge, cols - 1 - edge, args.boxes)
    x, y = hm.to_world(probe_rows, probe_cols)
    z = dem_z(hm, x, y)

    probes = PLUGINS
    for i in range(args.boxes):
        probes += BOX.format(i=i, x=x[i], y=y[i], z=z[i] + BOX_M / 2 + DROP_M, s=BOX_M)
    for i in range(args.cameras):
        probes += CAMERA.format(i=i, x=x[i], y=y[i], z=z[i] + CAMERA_UP_M, fov=CAMERA_FOV_RAD, n=CAMERA_PIXELS)
    probes += BOX.format(i="_falling", x=0, y=0, z=FALL_FROM_M, s=BOX_M)
    sdf = (world_dir / f"{name}.sdf").read_text(encoding="utf-8").replace("</world>", probes + "\n  </world>")

    # The copy sits next to the original so that the heightmap's relative path still works.
    with tempfile.NamedTemporaryFile("w", suffix=".sdf", dir=world_dir) as world:
        world.write(sdf)
        world.flush()
        started = time.time()
        server = subprocess.Popen(["gz", "sim", "-s", "-r", "--headless-rendering", world.name],
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        try:
            sim_s = 0.0
            while sim_s < SETTLE_S:
                sim_s = float(gz_message(f"/world/{name}/stats", 120.0).get("simTime", {}).get("sec", 0))
            pose_msg = gz_message(f"/world/{name}/pose/info")
            depths = [gz_message(f"/depth{i}") for i in range(args.cameras)]
            stats = gz_message(f"/world/{name}/stats")
        finally:
            os.killpg(server.pid, signal.SIGKILL)
    print(f"{name}: Gazebo answered after {time.time() - started:.0f} s; real-time factor {stats['realTimeFactor']:.2f} "
          f"with {args.boxes} boxes and {args.cameras} depth cameras")

    poses = {p["name"]: p for p in pose_msg["pose"]}
    stamp = pose_msg["header"]["stamp"]
    fall_s = float(stamp.get("sec", 0)) + float(stamp.get("nsec", 0)) / 1e9
    fallen = FALL_FROM_M - poses["box_falling"]["position"]["z"]
    print(f"gravity: a box fell {fallen:.2f} m in {fall_s:.3f} simulated seconds: g = {2 * fallen / fall_s**2:.3f} m/s^2")

    rest = np.array([[poses[f"box{i}"]["position"][k] for k in "xyz"] for i in range(args.boxes)])
    spin = np.array([[poses[f"box{i}"]["orientation"].get(k, 0.0) for k in "xy"] for i in range(args.boxes)])
    cos_tilt = 1 - 2 * (spin**2).sum(axis=1)  # a box lying on a slope has its centre (half its size) / cos(tilt) above it
    gap = rest[:, 2] - BOX_M / 2 / cos_tilt - dem_z(hm, rest[:, 0], rest[:, 1])
    moved = np.hypot(rest[:, 0] - x, rest[:, 1] - y)
    print(f"physics, {args.boxes} boxes: box minus DEM surface: mean {1000 * gap.mean():+.1f} mm, "
          f"worst {1000 * np.abs(gap).max():.1f} mm; largest sideways slide {moved.max():.3f} m")

    for i, msg in enumerate(depths):
        gx, gy, gz_seen = ground_seen(msg, x[i], y[i], z[i] + CAMERA_UP_M)
        err = gz_seen - dem_z(hm, gx, gy)
        print(f"rendering, camera {i} at x {x[i]:.0f} m, y {y[i]:.0f} m ({np.ptp(gx):.0f} m wide view): "
              f"seen minus DEM: mean {1000 * err.mean():+.1f} mm, rms {1000 * err.std():.1f} mm, "
              f"worst {1000 * np.abs(err).max():.1f} mm")


if __name__ == "__main__":
    main()
