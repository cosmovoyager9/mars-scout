"""Rover driver: follows the planned route with the rover's wheels.

Ten times a second it looks at where the rover is (Gazebo's true pose) and where the route goes,
picks a forward speed and turn rate (pure pursuit, from the core library) and turns them into a
steering angle and a spin for each wheel. No route, or a route of one point: stand still.

Run from the repository's top folder (the launch file does this).
"""

from __future__ import annotations

from pathlib import Path as FilePath

import numpy as np
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Float64

from marsscout.drive import pure_pursuit, wheel_commands
from marsscout_ros.common import LATCHED, heading_of, run_node

WHEELS = ["lf", "rf", "lm", "rm", "lr", "rr"]  # the order of wheels_xy_m in configs/gazebo_rover.yaml
STEERED = ["lf", "rf", "lr", "rr"]
RATE_HZ = 10.0
LOOKAHEAD_S, LOOKAHEAD_MIN_M = 4.0, 1.5


class RoverDriver(Node):
    def __init__(self) -> None:
        super().__init__("rover_driver")
        rover = yaml.safe_load(
            FilePath(self.declare_parameter("rover_config", "configs/gazebo_rover.yaml").value).read_text(
                encoding="utf-8"
            )
        )
        self.wheels, self.radius = np.array(rover["wheels_xy_m"]), rover["wheel"]["radius_m"]
        self.speed = self.declare_parameter("speed_m_s", rover["max_speed_m_s"]).value
        # Aim point: a few seconds of driving ahead, but never closer than about the rover's own length.
        self.lookahead = self.declare_parameter(
            "lookahead_m", max(LOOKAHEAD_MIN_M, LOOKAHEAD_S * self.speed)
        ).value
        self.route = np.empty((0, 2))
        self.pose: PoseStamped | None = None

        self.spin_pubs = [
            self.create_publisher(Float64, f"/model/rover/joint/wheel_{name}_joint/cmd_vel", 10)
            for name in WHEELS
        ]
        self.steer_pubs = {
            name: self.create_publisher(Float64, f"/model/rover/joint/steer_{name}_joint/cmd_pos", 10)
            for name in STEERED
        }
        self.create_subscription(Path, "plan", self.on_plan, LATCHED)
        self.create_subscription(PoseStamped, "/model/rover/pose", self.on_pose, 10)
        self.create_timer(1 / RATE_HZ, self.drive)
        self.get_logger().info(f"top speed {self.speed} m/s, aiming {self.lookahead} m ahead")

    def on_plan(self, plan: Path) -> None:
        self.route = np.array([[p.pose.position.x, p.pose.position.y] for p in plan.poses]).reshape(-1, 2)

    def on_pose(self, pose: PoseStamped) -> None:
        self.pose = pose

    def drive(self) -> None:
        speed = turn = 0.0
        if self.pose is not None and len(self.route) > 1:
            here = self.pose.pose.position
            speed, turn = pure_pursuit(
                [here.x, here.y],
                heading_of(self.pose.pose.orientation),
                self.route,
                self.lookahead,
                self.speed,
                self.wheels,
            )
        steer, spin = wheel_commands(speed, turn, self.wheels, self.radius)
        for name, angle, rate, publisher in zip(WHEELS, steer, spin, self.spin_pubs):
            publisher.publish(Float64(data=float(rate)))
            if name in self.steer_pubs:
                self.steer_pubs[name].publish(Float64(data=float(angle)))


def main() -> None:
    run_node(RoverDriver)


if __name__ == "__main__":
    main()
