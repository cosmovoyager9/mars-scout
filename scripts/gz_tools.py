"""Run Gazebo without a window and talk to it through the `gz` command (shared by the check scripts)."""

from __future__ import annotations

import json
import os
import signal
import subprocess
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

import numpy as np

ROS_SETUP = "/opt/ros/jazzy/setup.bash"
SYSTEMS = Path(__file__).resolve().parents[1] / "gazebo" / "systems"  # our Gazebo plugins
# Physics settings of every world: 1 ms steps and the PGS contact solver. With the engine's default
# solver (Dantzig) the standing rover slid down slopes of 29 degrees that wheel friction 1 holds to 45
# (docs/GAZEBO.md).
PHYSICS = (
    '<physics name="{name}" type="ignored"><max_step_size>0.001</max_step_size>'
    "<real_time_factor>{factor}</real_time_factor>"
    "<dart><solver><solver_type>pgs</solver_type></solver></dart></physics>"
)
REAL_TIME = PHYSICS.format(name="real_time", factor=1)
FAST = PHYSICS.format(name="fast", factor=0)  # as fast as the computer can


@contextmanager
def server(world: Path | str) -> Iterator[None]:
    """A running Gazebo server for the world file, stopped on leaving the `with` block.

    ROS is sourced afresh for it: the project's Python environment clears PYTHONPATH, which
    Gazebo needs to load Python plugins.
    """
    gazebo = f"exec gz sim -s -r --headless-rendering {world}"
    command = f"source {ROS_SETUP} && PYTHONPATH={SYSTEMS}:$PYTHONPATH {gazebo}"
    process = subprocess.Popen(
        ["bash", "-c", command], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True
    )
    try:
        yield
    finally:
        os.killpg(process.pid, signal.SIGKILL)


def message(topic: str, timeout_s: float = 20.0) -> dict:
    """The next message on a topic.

    `gz topic` sometimes crashes while exiting when messages come quickly, after or before
    printing; a printed message is still good, and with none we ask again.
    """
    for _ in range(5):
        out = subprocess.run(
            ["gz", "topic", "-e", "-t", topic, "-n", "1", "--json-output"],
            capture_output=True,
            text=True,
            timeout=timeout_s,
        ).stdout
        if out.strip():
            return json.loads(out.splitlines()[0])  # a fast simulation can slip a second message in
    raise RuntimeError(f"no message on {topic}")


def publish(topic: str, message_type: str, text: str) -> None:
    subprocess.run(["gz", "topic", "-t", topic, "-m", message_type, "-p", text], check=True, timeout=20)


def stamp_s(msg: dict) -> float:
    """Simulated time at which a message was sent."""
    stamp = msg["header"]["stamp"]
    return float(stamp.get("sec", 0)) + float(stamp.get("nsec", 0)) / 1e9


def poses(world_name: str, timeout_s: float = 20.0) -> tuple[float, dict[str, dict]]:
    """Simulated time and the pose of everything in the world, by name."""
    msg = message(f"/world/{world_name}/pose/info", timeout_s)
    return stamp_s(msg), {p["name"]: p for p in msg["pose"]}


def wait_until(world_name: str, sim_s: float, timeout_s: float = 120.0) -> tuple[float, dict[str, dict]]:
    """Poses at the first look after the simulated time has passed `sim_s`."""
    while True:
        now, found = poses(world_name, timeout_s)
        if now >= sim_s:
            return now, found


def service(name: str, request_type: str, request: str) -> None:
    subprocess.run(
        [
            "gz",
            "service",
            "-s",
            name,
            "--reqtype",
            request_type,
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "5000",
            "--req",
            request,
        ],
        check=True,
        capture_output=True,
        timeout=20,
    )


def pose_text(x: float, y: float, z: float, yaw: float = 0.0) -> str:
    """A position and heading (`yaw` in rad, anticlockwise from east) in the text form `gz` requests use."""
    return (
        f"position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{z: {np.sin(yaw / 2)}, w: {np.cos(yaw / 2)}}}"
    )


def set_pose(world_name: str, model: str, x: float, y: float, z: float, yaw: float = 0.0) -> None:
    """Put a model somewhere else."""
    service(f"/world/{world_name}/set_pose", "gz.msgs.Pose", f'name: "{model}", {pose_text(x, y, z, yaw)}')


def spawn(world_name: str, model_sdf: Path, x: float, y: float, z: float, yaw: float = 0.0) -> None:
    """Add a model from its file to the running world."""
    service(
        f"/world/{world_name}/create",
        "gz.msgs.EntityFactory",
        f'sdf_filename: "{model_sdf.resolve()}", pose: {{{pose_text(x, y, z, yaw)}}}',
    )
