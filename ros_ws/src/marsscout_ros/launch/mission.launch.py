"""Start one mission: Gazebo with the terrain, the bridge between Gazebo and ROS, our three nodes, RViz.

    ros2 launch marsscout_ros mission.launch.py                       # default: a 60 m drive on the landing patch
    ros2 launch marsscout_ros mission.launch.py patch:=rough speed:=0.5 window:=false rviz:=false

Our nodes run with the project's own Python (.venv) because the core library's packages (numba)
are installed there and clash with the system's Python packages.
"""

from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WHEELS = ["lf", "rf", "lm", "rm", "lr", "rr"]
STEERED = ["lf", "rf", "lr", "rr"]
RVIZ_DELAY_S = 8.0
# With `colcon build --symlink-install` this file is a link into the repository, four folders down.
REPO = Path(__file__).resolve().parents[4]

ARGUMENTS = {
    "repo": (str(REPO), "top folder of the mars-scout repository"),
    "patch": ("landing", "terrain patch: landing or rough"),
    "start": ("[1700.0, 300.0]", "start, metres [south, east] of the patch's north-west corner"),
    "goal": ("[1660.0, 345.0]", "goal, same convention"),
    "strategy": ("uncertainty_driven", "none, fixed_lookahead or uncertainty_driven"),
    "unseen_cost": ("bias_corrected", "prior or bias_corrected"),
    "speed": ("0.0422", "rover top speed in m/s (0.0422 = the real rover's 152 m/h)"),
    "window": ("true", "show the Gazebo window"),
    "rviz": ("true", "show RViz"),
}


def setup(context):
    value = {name: LaunchConfiguration(name).perform(context) for name in ARGUMENTS}
    repo = Path(value["repo"])
    if not (repo / "configs" / "default.yaml").exists():
        raise RuntimeError(f"{repo} is not the mars-scout repository: build with --symlink-install or pass repo:=<path>")
    world = f"jezero_{value['patch']}"

    gazebo = ExecuteProcess(
        cmd=["gz", "sim", "-r", *([] if value["window"] == "true" else ["-s", "--headless-rendering"]), str(repo / "data" / "gazebo" / f"{world}.sdf")],
        additional_env={"PYTHONPATH": f"{repo / 'gazebo' / 'systems'}:" + context.environment.get("PYTHONPATH", "")},  # our Gazebo plugin
        output="screen",
    )  # fmt: skip

    number, to_ros, to_gazebo = "std_msgs/msg/Float64", "[", "]"
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen", arguments=[
        f"/clock@rosgraph_msgs/msg/Clock{to_ros}gz.msgs.Clock",
        f"/model/rover/pose@geometry_msgs/msg/PoseStamped{to_ros}gz.msgs.Pose",
        *[f"/model/rover/joint/wheel_{name}_joint/cmd_vel@{number}{to_gazebo}gz.msgs.Double" for name in WHEELS],
        *[f"/model/rover/joint/steer_{name}_joint/cmd_pos@{number}{to_gazebo}gz.msgs.Double" for name in STEERED],
        *[f"/model/helicopter/joint/rotor_{name}_joint/cmd_vel@{number}{to_gazebo}gz.msgs.Double" for name in ("top", "bottom")],
        f"/world/{world}/create@ros_gz_interfaces/srv/SpawnEntity",
        f"/world/{world}/set_pose@ros_gz_interfaces/srv/SetEntityPose",
    ])  # fmt: skip

    def ours(module: str, parameters: dict) -> Node:
        return Node(executable=str(repo / ".venv" / "bin" / "python"), arguments=["-m", f"marsscout_ros.{module}"], cwd=str(repo),
                    parameters=[{"use_sim_time": True, **parameters}], output="screen")  # fmt: skip

    nodes = [
        ours("mission_node", {"patch": value["patch"], "start_m": yaml.safe_load(value["start"]), "goal_m": yaml.safe_load(value["goal"]),
                              "strategy": value["strategy"], "unseen_cost": value["unseen_cost"]}),
        ours("rover_driver", {"speed_m_s": float(value["speed"])}),
        ours("helicopter_pilot", {"patch": value["patch"]}),
    ]  # fmt: skip
    rviz = Node(package="rviz2", executable="rviz2", arguments=["-d", str(Path(__file__).resolve().parents[1] / "rviz" / "mission.rviz")],
                parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz")))  # fmt: skip
    # RViz starts a little later: started in the same instant as the Gazebo window, Gazebo crashed in the graphics driver (seen once, WSL2).
    return [gazebo, bridge, *nodes, TimerAction(period=RVIZ_DELAY_S, actions=[rviz])]


def generate_launch_description():
    return LaunchDescription([*[DeclareLaunchArgument(name, default_value=default, description=text) for name, (default, text) in ARGUMENTS.items()],
                              OpaqueFunction(function=setup)])  # fmt: skip
