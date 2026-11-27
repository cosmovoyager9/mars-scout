"""The demo: a 173 m drive on the rough patch, chosen to illustrate a case where scouting changes the route.

    ros2 launch marsscout_ros demo.launch.py                    # with scouting
    ros2 launch marsscout_ros demo.launch.py strategy:=none     # the same drive without the helicopter

The planned route first runs towards a field of hazards the orbital map does not show. The
helicopter scans across it before the rover moves, and the route goes around. How the stretch
was found: scripts/find_demo_routes.py and scripts/find_demo_stretch.py (docs/ROS.md, "Demo").
The rover drives at 10 times its real top speed; RViz says so.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

DEMO = {
    "patch": "rough",
    "start": "[417.0, 700.0]",
    "goal": "[534.0, 828.0]",
    "speed": "0.422",
    "follow": "true",
    "note": "Demo route chosen to illustrate a case where scouting changes the route",
}


def generate_launch_description():
    mission = PythonLaunchDescriptionSource(str(Path(__file__).resolve().parent / "mission.launch.py"))
    passed_on = {name: LaunchConfiguration(name) for name in ("strategy", "window", "rviz")}
    return LaunchDescription(
        [
            DeclareLaunchArgument("strategy", default_value="most_unseen"),
            DeclareLaunchArgument("window", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            IncludeLaunchDescription(mission, launch_arguments={**DEMO, **passed_on}.items()),
        ]
    )
