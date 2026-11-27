"""Check the Gazebo rover: at what tilt does it tip over (or slide) when standing still?

    python scripts/check_rover_tilt.py | tee results/gazebo/check_rover_tilt.txt

A tilt table without the table: the rover stands on flat ground with its wheels braked and the
world's gravity is turned by the tilt angle, which loads a standing rover exactly as a tilted
plane would. For each direction the largest angle at which it stays put is found by halving the
interval between an angle that holds and one that does not. Twice: on plain ground, where wheel
friction 1 lets it slide from 45 degrees on, and against a low rail on the downhill side, where
it cannot slide and only tipping is left (on plain ground a slide can end in a tumble, which is
then reported as tipping). NASA states that the real rover withstands a 45 degree
tilt in any direction without tipping; the chassis' mass height is calibrated to that.
"""

from __future__ import annotations

import tempfile
from pathlib import Path

import numpy as np
import yaml

import gz_tools
from check_rover import ROVER, command, xyz

GRAVITY = 3.71
HOLD_S = 12.0  # simulated seconds the rover must stay put
TIPPED_DEG, MOVED_M = 15.0, 1.0
STEP_DEG = 0.5
RAIL_M = 0.15  # height of the rail; it lies 1 cm clear of the wheels, so the rover gathers no speed before it meets it

WORLD = """<?xml version="1.0"?>
<sdf version="1.11"><world name="flat">
  <gravity>{gx} {gy} {gz}</gravity>
  {fast}
  <model name="ground"><static>true</static><link name="link">
    <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
  </link></model>
  {rail}
  <include><uri>file://{rover}</uri><pose>0 0 0.02 0 0 0</pose></include>
</world></sdf>"""
RAIL = """<model name="rail"><static>true</static><pose>{x} {y} {half} 0 0 0</pose><link name="link">
    <collision name="collision"><geometry><box><size>{size_x} {size_y} {height}</size></box></geometry></collision></link></model>"""


def directions(rover: dict) -> dict[str, tuple[tuple[float, float], str]]:
    """Per direction: which way is downhill in the rover's own axes (x forward, y left), and the rail that stops a slide that way."""
    wheels, wheel = np.array(rover["wheels_xy_m"]), rover["wheel"]
    front, rear = wheels[:, 0].max() + wheel["radius_m"] + 0.06, wheels[:, 0].min() - wheel["radius_m"] - 0.06
    side = wheels[:, 1].max() + wheel["width_m"] / 2 + 0.06

    def rail(x: float, y: float, size_x: float, size_y: float) -> str:
        return RAIL.format(x=x, y=y, half=RAIL_M / 2, height=RAIL_M, size_x=size_x, size_y=size_y)

    return {"nose up (as when climbing)": ((-1.0, 0.0), rail(rear, 0, 0.1, 4)), "nose down": ((1.0, 0.0), rail(front, 0, 0.1, 4)),
            "left side down": ((0.0, 1.0), rail(0, side, 4, 0.1))}  # fmt: skip


def body_tilt_deg(orientation: dict) -> float:
    """Angle between the rover's up axis and the ground's."""
    x, y = orientation.get("x", 0.0), orientation.get("y", 0.0)
    return float(np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1))))


def outcome(angle_deg: float, downhill: tuple[float, float], rail: str, rover: dict) -> str:
    """'holds', 'tips' or 'slides' for the rover standing braked on a slope of this angle."""
    pull = GRAVITY * np.sin(np.radians(angle_deg))
    text = WORLD.format(gx=pull * downhill[0], gy=pull * downhill[1], gz=-GRAVITY * np.cos(np.radians(angle_deg)), fast=gz_tools.FAST, rail=rail, rover=ROVER)
    with tempfile.NamedTemporaryFile("w", suffix=".sdf", dir=ROVER) as file:
        file.write(text)
        file.flush()
        with gz_tools.server(file.name):
            start_s, start = gz_tools.poses("flat")
            command(0.0, 0.0, rover)  # brakes: the wheel motors hold zero speed
            _, end = gz_tools.wait_until("flat", start_s + HOLD_S)
    if body_tilt_deg(end["rover"]["orientation"]) > TIPPED_DEG:
        return "tips"
    return "slides" if np.linalg.norm(xyz(end["rover"]) - xyz(start["rover"])) > MOVED_M else "holds"


def limit(downhill: tuple[float, float], rail: str, rover: dict) -> str:
    low, high, fails_as = 20.0, 70.0, "tips"
    while high - low > STEP_DEG:
        middle = (low + high) / 2
        result = outcome(middle, downhill, rail, rover)
        if result == "holds":
            low = middle
        else:
            high, fails_as = middle, result
    return f"holds at {low:.1f} deg, {fails_as} at {high:.1f} deg"


def main() -> None:
    rover = yaml.safe_load(Path("configs/gazebo_rover.yaml").read_text(encoding="utf-8"))
    print(f"chassis mass {rover['chassis_mass_height_m']} m above the ground; NASA's design figure: no tipping up to 45 deg in any direction")
    for name, (downhill, rail) in directions(rover).items():
        print(f"{name}: on plain ground {limit(downhill, '', rover)}; against a rail {limit(downhill, rail, rover)}", flush=True)


if __name__ == "__main__":
    main()
