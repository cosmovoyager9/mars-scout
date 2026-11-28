"""Start one mission: Gazebo's simulation and its window, the bridge between Gazebo and ROS, our three
nodes, RViz.

    ros2 launch marsscout_ros mission.launch.py          # default: a 60 m drive on the landing patch
    ros2 launch marsscout_ros mission.launch.py patch:=rough speed:=0.5 window:=false rviz:=false
    ros2 launch marsscout_ros demo.launch.py                          # the recorded demo: see that file

Our nodes run with the project's own Python (.venv) because the core library's packages (numba)
are installed there and clash with the system's Python packages.

Gazebo's simulation (server) and its window are two processes here. Under WSL2 the window now
and then crashes in the graphics driver while it starts; started together as plain `gz sim`,
that took the simulation down with it. Now a crashed window is opened again and the mission
goes on; when the simulation itself ends, everything ends.
"""

import subprocess
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WHEELS = ["lf", "rf", "lm", "rm", "lr", "rr"]
STEERED = ["lf", "rf", "lr", "rr"]
WINDOW_TRIES = 4  # how often Gazebo's window is opened before giving up on it
# With `colcon build --symlink-install` this file is a link into the repository, four folders down.
REPO = Path(__file__).resolve().parents[4]

ARGUMENTS = {
    "repo": (str(REPO), "top folder of the mars-scout repository"),
    "patch": ("landing", "terrain patch: landing or rough"),
    "start": ("[1700.0, 300.0]", "start, metres [south, east] of the patch's north-west corner"),
    "goal": ("[1660.0, 345.0]", "goal, same convention"),
    "strategy": ("most_unseen", "none, fixed_lookahead or most_unseen"),
    "map_correction": ("corrected", "uncorrected or corrected"),
    "speed": ("", "rover top speed in m/s (default: the real rover's, from configs/gazebo_rover.yaml)"),
    "note": ("", "a line of text shown in RViz above the route"),
    "follow": ("false", "the Gazebo window's camera follows the rover"),
    "follow_offset": ("x: -6, y: 6, z: 4.5", "where that camera sits from the rover, metres east, north, up"),
    "window": ("true", "show the Gazebo window"),
    "rviz": ("true", "show RViz"),
}


def setup(context):
    value = {name: LaunchConfiguration(name).perform(context) for name in ARGUMENTS}
    repo = Path(value["repo"])
    if not (repo / "configs" / "default.yaml").exists():
        raise RuntimeError(
            f"{repo} is not the mars-scout repository: build with --symlink-install or pass repo:=<path>"
        )
    world = f"jezero_{value['patch']}"
    if subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True, timeout=20).stdout.strip():
        raise RuntimeError(
            "a Gazebo simulation is already running on this computer: close it first (two simulations would "
            "mix)"
        )

    gazebo = ExecuteProcess(
        cmd=[
            "gz",
            "sim",
            "-s",
            "-r",
            *([] if value["window"] == "true" else ["--headless-rendering"]),
            str(repo / "data" / "gazebo" / f"{world}.sdf"),
        ],
        additional_env={
            "PYTHONPATH": f"{repo / 'gazebo' / 'systems'}:" + context.environment.get("PYTHONPATH", "")
        },  # our Gazebo plugin
        output="screen",
        on_exit=Shutdown(reason="Gazebo's simulation has ended"),
    )

    number, to_ros, to_gazebo = "std_msgs/msg/Float64", "[", "]"
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            f"/clock@rosgraph_msgs/msg/Clock{to_ros}gz.msgs.Clock",
            f"/model/rover/pose@geometry_msgs/msg/PoseStamped{to_ros}gz.msgs.Pose",
            *[
                f"/model/rover/joint/wheel_{name}_joint/cmd_vel@{number}{to_gazebo}gz.msgs.Double"
                for name in WHEELS
            ],
            *[
                f"/model/rover/joint/steer_{name}_joint/cmd_pos@{number}{to_gazebo}gz.msgs.Double"
                for name in STEERED
            ],
            *[
                f"/model/helicopter/joint/rotor_{name}_joint/cmd_vel@{number}{to_gazebo}gz.msgs.Double"
                for name in ("top", "bottom")
            ],
            f"/world/{world}/create@ros_gz_interfaces/srv/SpawnEntity",
            f"/world/{world}/set_pose@ros_gz_interfaces/srv/SetEntityPose",
        ],
    )

    # Whatever the speed, RViz says so: nobody should take a fast rover for the real one.
    real_speed = yaml.safe_load((repo / "configs" / "gazebo_rover.yaml").read_text(encoding="utf-8"))[
        "max_speed_m_s"
    ]
    speed = float(value["speed"] or real_speed)
    times = speed / real_speed
    faster = (
        [] if abs(times - 1) < 0.01 else [f"Rover shown at {times:.0f}x real speed (flights not sped up)"]
    )
    label = "\n".join([*([value["note"]] if value["note"] else []), *faster])

    # The window's camera tracking plugin takes its target through two services. It keeps the camera fixed in
    # the target's own frame, so the target is not the rover (the view would turn and tilt with it) but the
    # view point the mission node keeps at the rover's place. The plugin drops a target that is not in its
    # scene yet, so: wait for the rover, ask until the window answers, and ask once more when its scene has
    # caught up.
    ask = "gz service --timeout 2000 --reptype gz.msgs.Boolean"
    target = f"{ask} -s /gui/follow --reqtype gz.msgs.StringMsg --req 'data: \"view_point\"' 2>/dev/null"
    target += " | grep -q true"
    offset = f"{ask} -s /gui/follow/offset --reqtype gz.msgs.Vector3d --req '{value['follow_offset']}'"
    offset += " > /dev/null 2>&1"
    follow = (
        f"for try in $(seq 30); do gz topic -l 2>/dev/null | grep -q /model/rover/pose && {target} && break; "
        "sleep 2; done; "
        f"{offset}; sleep 5; {target}; {offset}"
    )

    def window(tries_left: int) -> list:
        """Gazebo's window, with the camera following the rover if asked for; opened again if it crashes."""
        gui = ExecuteProcess(cmd=["gz", "sim", "-g"], output="screen")
        actions = [gui]
        if value["follow"] == "true":
            actions.append(ExecuteProcess(cmd=["bash", "-c", follow]))

        def reopen(event, _context):
            if event.returncode in (0, None) or _context.is_shutdown:
                return None  # closed by hand, or everything is stopping
            if tries_left <= 1:
                print("Gazebo's window crashed again; the mission goes on without it")
                return None
            print(f"Gazebo's window crashed while starting (exit code {event.returncode}); opening it again")
            return window(tries_left - 1)

        return [*actions, RegisterEventHandler(OnProcessExit(target_action=gui, on_exit=reopen))]

    def ours(module: str, parameters: dict) -> Node:
        return Node(
            executable=str(repo / ".venv" / "bin" / "python"),
            arguments=["-m", f"marsscout_ros.{module}"],
            cwd=str(repo),
            parameters=[{"use_sim_time": True, **parameters}],
            output="screen",
        )

    nodes = [
        ours(
            "mission_node",
            {
                "patch": value["patch"],
                "start_m": yaml.safe_load(value["start"]),
                "goal_m": yaml.safe_load(value["goal"]),
                "strategy": value["strategy"],
                "map_correction": value["map_correction"],
                "label": label,
            },
        ),
        ours("rover_driver", {"speed_m_s": speed}),
        ours("helicopter_pilot", {"patch": value["patch"]}),
    ]
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(Path(__file__).resolve().parents[1] / "rviz" / "mission.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    return [gazebo, bridge, *nodes, rviz, *(window(WINDOW_TRIES) if value["window"] == "true" else [])]


def generate_launch_description():
    return LaunchDescription(
        [
            *[
                DeclareLaunchArgument(name, default_value=default, description=text)
                for name, (default, text) in ARGUMENTS.items()
            ],
            OpaqueFunction(function=setup),
        ]
    )
