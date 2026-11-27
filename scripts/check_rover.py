"""Check the Gazebo rover: does it stand, flex and drive the way its commands say, and at what tilt
does it tip?

    python scripts/check_rover.py                  # flat ground, then a bump under one wheel
    python scripts/check_rover.py --patch rough    # the same drive on a terrain patch, from the mission start
    python scripts/check_rover.py --tilt           # tilt table: how far it can lean before it slides or tips

The tilt table has no table: the rover stands on flat ground with its wheels braked and the
world's gravity is turned by the tilt angle, which loads a standing rover exactly as a tilted
plane would. For each direction the largest angle at which it stays put is found by halving the
interval between an angle that holds and one that does not. Twice: on plain ground, where wheel
friction 1 lets it slide from 45 degrees on, and against a low rail on the downhill side, where
it cannot slide and only tipping is left (on plain ground a slide can end in a tumble, which is
then reported as tipping). NASA states that the real rover withstands a 45 degree tilt in any
direction without tipping; the chassis' mass height is calibrated to that.

Runs Gazebo without a window, as fast as the computer allows. Needs the rover from
scripts/make_rover_model.py and, for --patch, the world from scripts/make_gazebo_world.py.
"""

from __future__ import annotations

import argparse
import tempfile
from collections.abc import Callable
from pathlib import Path

import gz_tools
import numpy as np
import yaml
from scipy.ndimage import map_coordinates

from marsscout.config import load_config
from marsscout.drive import wheel_commands
from marsscout.heightmap import from_terrain
from marsscout.terrain import from_config

ROVER = Path("data/models/rover").resolve()
WHEELS = ["lf", "rf", "lm", "rm", "lr", "rr"]  # the order of wheels_xy_m in configs/gazebo_rover.yaml
STEERED = ["lf", "rf", "lr", "rr"]
SETTLE_S = 5.0  # simulated seconds to come to rest, or to finish steering before a drive is timed
DRIVE_S = 30.0
ARC_RADIUS_M = 5.0
BUMP_M = 0.15
GRAVITY = 3.71
HOLD_S = 12.0  # tilt table: simulated seconds the rover must stay put
TIPPED_DEG, MOVED_M = 15.0, 1.0
TILT_STEP_DEG = 0.5
# height of the rail; it lies 1 cm clear of the wheels, so the rover gathers no speed before it meets it
RAIL_M = 0.15

FLAT_WORLD = """<?xml version="1.0"?>
<sdf version="1.11"><world name="flat">
  <gravity>{gravity}</gravity>
  {fast}
  <model name="ground"><static>true</static><link name="link">
    <collision name="collision">
      <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
    </collision>
  </link></model>
  {extra}
  <include><uri>file://{rover}</uri><pose>0 0 {drop} 0 0 0</pose></include>
</world></sdf>"""
DOWN = f"0 0 {-GRAVITY}"
RAIL = """<model name="rail"><static>true</static><pose>{x} {y} {half} 0 0 0</pose><link name="link">
    <collision name="collision">
      <geometry><box><size>{size_x} {size_y} {height}</size></box></geometry>
    </collision>
  </link></model>"""
# A low platform under the left front wheel only.
BUMP = """<model name="bump"><static>true</static><pose>{x} {y} {half} 0 0 0</pose><link name="link">
    <collision name="collision"><geometry><box><size>0.8 0.6 {height}</size></box></geometry></collision>
  </link></model>"""


def yaw_pitch_roll(q: dict) -> np.ndarray:
    w, x, y, z = (q.get(k, 0.0) for k in "wxyz")
    return np.array(
        [
            np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
            np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
            np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        ]
    )


def xyz(pose: dict) -> np.ndarray:
    return np.array([pose["position"].get(k, 0.0) for k in "xyz"])


def command(speed_m_s: float, turn_rad_s: float, rover: dict) -> None:
    steer, spin = wheel_commands(
        speed_m_s, turn_rad_s, np.array(rover["wheels_xy_m"]), rover["wheel"]["radius_m"]
    )
    for name, angle, rate in zip(WHEELS, steer, spin):
        if name in STEERED:
            gz_tools.publish(
                f"/model/rover/joint/steer_{name}_joint/cmd_pos", "gz.msgs.Double", f"data: {angle}"
            )
        gz_tools.publish(f"/model/rover/joint/wheel_{name}_joint/cmd_vel", "gz.msgs.Double", f"data: {rate}")


def drive(world: str, label: str, speed_m_s: float, turn_rad_s: float, rover: dict) -> None:
    """Command a motion, let the steering finish, then time the rover over DRIVE_S simulated seconds."""
    command(speed_m_s, turn_rad_s, rover)
    t0, start = gz_tools.wait_until(world, gz_tools.poses(world)[0] + SETTLE_S)
    t1, end = gz_tools.wait_until(world, t0 + DRIVE_S)
    moved = xyz(end["rover"]) - xyz(start["rover"])
    turned = yaw_pitch_roll(end["rover"]["orientation"])[0] - yaw_pitch_roll(start["rover"]["orientation"])[0]
    turned = (turned + np.pi) % (2 * np.pi) - np.pi
    # Distance along the path: for an arc, radius times angle rather than the straight chord.
    travelled = (
        np.linalg.norm(moved)
        if turn_rad_s == 0 or speed_m_s == 0
        else abs(turned) * np.linalg.norm(moved) / (2 * abs(np.sin(turned / 2)))
    )
    print(
        f"{label}: commanded {speed_m_s:.4f} m/s and {turn_rad_s:+.5f} rad/s; measured over {t1 - t0:.1f} s: "
        f"{travelled / (t1 - t0):.4f} m/s and {turned / (t1 - t0):+.5f} rad/s; climbed {moved[2]:+.3f} m"
    )
    command(0.0, 0.0, rover)


def wheel_centres(found: dict[str, dict]) -> np.ndarray:
    """World positions of the six axles (Gazebo reports each part relative to the rover)."""
    w, x, y, z = (found["rover"]["orientation"].get(k, 0.0) for k in "wxyz")
    turn = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )
    return xyz(found["rover"]) + np.array([xyz(found[f"wheel_{name}"]) for name in WHEELS]) @ turn.T


def stand(world: str, label: str, ground: Callable | None, rover: dict) -> None:
    """Report how the rover sits once at rest; with `ground(x, y)` also the gap under each wheel."""
    _, found = gz_tools.wait_until(world, gz_tools.poses(world)[0] + SETTLE_S)
    _, pitch, roll = np.degrees(yaw_pitch_roll(found["rover"]["orientation"]))
    # A part's pose is given relative to the body, so a rocker's pitch is its joint angle.
    left, right = (
        np.degrees(yaw_pitch_roll(found[f"rocker_{side}"]["orientation"])[1]) for side in ("left", "right")
    )
    line = (
        f"{label}: body pitch {pitch:+.2f} deg, roll {roll:+.2f} deg; "
        f"rockers left {left:+.2f}, right {right:+.2f} deg (sum {left + right:+.3f})"
    )
    if ground is not None:
        centres = wheel_centres(found)
        gaps = centres[:, 2] - ground(centres[:, 0], centres[:, 1]) - rover["wheel"]["radius_m"]
        line += "; wheel bottoms above the ground (mm): " + " ".join(
            f"{name} {1000 * gap:+.0f}" for name, gap in zip(WHEELS, gaps)
        )
    print(line)


def run(world_text: str, world: str, folder: Path, rover: dict, tests: list[tuple]) -> None:
    # The copy sits in `folder` so that a terrain world still finds its heightmap.
    with tempfile.NamedTemporaryFile("w", suffix=".sdf", dir=folder) as file:
        file.write(world_text)
        file.flush()
        with gz_tools.server(file.name):
            for test, *arguments in tests:
                test(world, *arguments, rover)


def tilt_directions(rover: dict) -> dict[str, tuple[tuple[float, float], str]]:
    """Per direction: which way is downhill in the rover's own axes (x forward, y left), and the rail that
    stops a slide that way."""
    wheels, wheel = np.array(rover["wheels_xy_m"]), rover["wheel"]
    front = wheels[:, 0].max() + wheel["radius_m"] + 0.06
    rear = wheels[:, 0].min() - wheel["radius_m"] - 0.06
    side = wheels[:, 1].max() + wheel["width_m"] / 2 + 0.06

    def rail(x: float, y: float, size_x: float, size_y: float) -> str:
        return RAIL.format(x=x, y=y, half=RAIL_M / 2, height=RAIL_M, size_x=size_x, size_y=size_y)

    return {
        "nose up (as when climbing)": ((-1.0, 0.0), rail(rear, 0, 0.1, 4)),
        "nose down": ((1.0, 0.0), rail(front, 0, 0.1, 4)),
        "left side down": ((0.0, 1.0), rail(0, side, 4, 0.1)),
    }


def tilt_outcome(angle_deg: float, downhill: tuple[float, float], rail: str, rover: dict) -> str:
    """'holds', 'tips' or 'slides' for the rover standing braked on a slope of this angle."""
    pull = GRAVITY * np.sin(np.radians(angle_deg))
    gravity = f"{pull * downhill[0]} {pull * downhill[1]} {-GRAVITY * np.cos(np.radians(angle_deg))}"
    text = FLAT_WORLD.format(gravity=gravity, fast=gz_tools.FAST, rover=ROVER, drop=0.02, extra=rail)
    with tempfile.NamedTemporaryFile("w", suffix=".sdf", dir=ROVER) as file:
        file.write(text)
        file.flush()
        with gz_tools.server(file.name):
            start_s, start = gz_tools.poses("flat")
            command(0.0, 0.0, rover)  # brakes: the wheel motors hold zero speed
            _, end = gz_tools.wait_until("flat", start_s + HOLD_S)
    q = end["rover"]["orientation"]
    lean = np.degrees(np.arccos(np.clip(1 - 2 * (q.get("x", 0.0) ** 2 + q.get("y", 0.0) ** 2), -1, 1)))
    if lean > TIPPED_DEG:
        return "tips"
    return "slides" if np.linalg.norm(xyz(end["rover"]) - xyz(start["rover"])) > MOVED_M else "holds"


def tilt_limit(downhill: tuple[float, float], rail: str, rover: dict) -> str:
    low, high, fails_as = 20.0, 70.0, "tips"
    while high - low > TILT_STEP_DEG:
        middle = (low + high) / 2
        result = tilt_outcome(middle, downhill, rail, rover)
        if result == "holds":
            low = middle
        else:
            high, fails_as = middle, result
    return f"holds at {low:.1f} deg, {fails_as} at {high:.1f} deg"


def tilt_table(rover: dict) -> None:
    print(
        f"chassis mass {rover['chassis_mass_height_m']} m above the ground; NASA's design figure: no tipping "
        "up to 45 deg"
    )
    for name, (downhill, rail) in tilt_directions(rover).items():
        plain, railed = tilt_limit(downhill, "", rover), tilt_limit(downhill, rail, rover)
        print(f"{name}: on plain ground {plain}; against a rail {railed}", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/default.yaml")
    parser.add_argument("--rover", default="configs/gazebo_rover.yaml")
    parser.add_argument(
        "--patch", choices=["landing", "rough"], help="drive on this terrain patch instead of flat ground"
    )
    parser.add_argument("--world-dir", default="data/gazebo")
    parser.add_argument("--tilt", action="store_true", help="run the tilt table instead")
    args = parser.parse_args()
    rover = yaml.safe_load(Path(args.rover).read_text(encoding="utf-8"))
    if args.tilt:
        tilt_table(rover)
        return
    top = rover["max_speed_m_s"]
    reach = np.hypot(*np.array(rover["wheels_xy_m"]).T).max()  # the fastest wheel when turning on the spot
    drives = [
        (drive, "straight", top, 0.0),
        (drive, f"left arc of {ARC_RADIUS_M:.0f} m", top / 2, top / 2 / ARC_RADIUS_M),
        (drive, "turn on the spot", 0.0, top / reach),
    ]

    if args.patch is None:
        flat = FLAT_WORLD.format(gravity=DOWN, fast=gz_tools.FAST, rover=ROVER, drop=0.02, extra="")
        run(flat, "flat", ROVER, rover, [(stand, "flat ground", lambda x, y: 0.0), *drives])
        x, y = rover["wheels_xy_m"][0]
        bump = BUMP.format(x=x, y=y, half=BUMP_M / 2, height=BUMP_M)
        bumped = FLAT_WORLD.format(
            gravity=DOWN, fast=gz_tools.FAST, rover=ROVER, drop=BUMP_M + 0.02, extra=bump
        )
        run(bumped, "flat", ROVER, rover, [(stand, f"left front wheel on a {BUMP_M} m bump", None)])
        return

    cfg = load_config(args.config, args.patch)
    hm = from_terrain(from_config(cfg["terrain"]))

    def ground(x: np.ndarray, y: np.ndarray) -> np.ndarray:
        return map_coordinates(hm.z(), hm.to_grid(x, y), order=1)

    row, col = (int(v) for v in cfg["mission"]["start_m"])
    x, y = hm.to_world(row, col)
    z = hm.z()[row, col]
    world_dir = Path(args.world_dir).resolve()
    name = f"jezero_{args.patch}"
    include = f"<include><uri>file://{ROVER}</uri><pose>{x} {y} {z + 0.3} 0 0 0</pose></include>\n</world>"
    text = (
        (world_dir / f"{name}.sdf")
        .read_text(encoding="utf-8")
        .replace("</world>", include)
        .replace(gz_tools.REAL_TIME, gz_tools.FAST)
    )
    assert gz_tools.FAST in text, (
        "world file without the standard physics line: run scripts/make_gazebo_world.py again"
    )
    print(
        f"{name}: rover put down at the mission start, x {x:.0f} m, y {y:.0f} m, ground at z {z:.2f} m, "
        "facing east"
    )
    run(text, name, world_dir, rover, [(stand, "at rest on the terrain", ground), *drives])


if __name__ == "__main__":
    main()
