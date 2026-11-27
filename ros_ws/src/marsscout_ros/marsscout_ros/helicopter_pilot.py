"""Helicopter pilot: flies each flight the mission node asks for, by placing the helicopter.

The helicopter is kinematic (no flight physics): twenty times a second the pilot works out where
it should be and tells Gazebo to put it there. A flight is a vertical climb, a cruise along the
given points at constant speed a fixed height above the ground, and a vertical descent, timed
as in the core library (flight time = take-off and landing time + distance / speed). While it
cruises, the strip of ground its camera scans is drawn for RViz; after landing the belief map shows
what the scan found instead. When it has landed it says so.

Run from the repository's top folder (the launch file does this).
"""

from __future__ import annotations

import math
from pathlib import Path as FilePath

import numpy as np
import yaml
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from scipy.ndimage import maximum_filter1d
from std_msgs.msg import Empty, Float64
from visualization_msgs.msg import Marker, MarkerArray

from marsscout.config import load_config
from marsscout_ros.common import LATCHED, MAP_FRAME, pose_at, run_node, stamped

RATE_HZ = 20.0
GROUND_WINDOW_M = 20  # the cruise height is kept above the highest ground within this stretch of the path


class HelicopterPilot(Node):
    def __init__(self) -> None:
        super().__init__("helicopter_pilot")
        patch = self.declare_parameter("patch", "landing").value
        cfg = load_config(self.declare_parameter("config", "configs/default.yaml").value, patch)["helicopter"]
        model = yaml.safe_load(
            FilePath(
                self.declare_parameter("helicopter_config", "configs/gazebo_helicopter.yaml").value
            ).read_text(encoding="utf-8")
        )
        self.speed, self.up_down_s, self.scan_radius = (
            cfg["speed_m_s"],
            cfg["takeoff_landing_s"],
            cfg["scan_radius_m"],
        )
        self.height = self.declare_parameter("cruise_height_m", 5.0).value
        self.rotor_spin = model["rotor_spin_rad_s"]
        self.flight: dict | None = None
        self.strips = MarkerArray()

        self.place = self.create_client(SetEntityPose, f"/world/jezero_{patch}/set_pose")
        self.rotor_pubs = [
            self.create_publisher(Float64, f"/model/helicopter/joint/rotor_{name}_joint/cmd_vel", 10)
            for name in ("top", "bottom")
        ]
        self.pose_pub = self.create_publisher(PoseStamped, "helicopter/pose2d", 10)
        self.strips_pub = self.create_publisher(MarkerArray, "scan_strips", LATCHED)
        self.done_pub = self.create_publisher(Empty, "flight_done", 10)
        self.create_subscription(Path, "flight", self.on_flight, 10)
        self.create_timer(1 / RATE_HZ, self.fly)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def on_flight(self, path: Path) -> None:
        points = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in path.poses])
        along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(points[:, :2], axis=0).T))])
        strip = Marker(id=len(self.strips.markers), type=Marker.LINE_STRIP)
        strip.header.frame_id = MAP_FRAME
        strip.pose.orientation.w = 1.0
        strip.scale.x = 2 * self.scan_radius
        strip.color.r, strip.color.g, strip.color.b, strip.color.a = 0.2, 0.8, 1.0, 0.35
        self.strips.markers.append(strip)
        self.flight = {
            "points": points,
            "along": along,
            "start_s": self.now_s(),
            "strip": strip,
            "cruise_z": maximum_filter1d(points[:, 2], GROUND_WINDOW_M) + self.height,
        }
        self.spin_rotors(self.rotor_spin)

    def spin_rotors(self, rate: float) -> None:
        for publisher, sign in zip(self.rotor_pubs, (1.0, -1.0)):
            publisher.publish(Float64(data=sign * rate))

    def fly(self) -> None:
        if self.flight is None:
            return
        f = self.flight
        points, along = f["points"], f["along"]
        t, half, cruise_s = self.now_s() - f["start_s"], self.up_down_s / 2, along[-1] / self.speed
        d = float(np.clip((t - half) * self.speed, 0.0, along[-1]))  # metres cruised so far
        x, y, cruise_z = (float(np.interp(d, along, v)) for v in (points[:, 0], points[:, 1], f["cruise_z"]))
        if t < half:  # climbing
            z = points[0, 2] + (cruise_z - points[0, 2]) * t / half
        elif t < half + cruise_s:
            z = cruise_z
        else:  # descending
            z = cruise_z + (points[-1, 2] - cruise_z) * min(1.0, (t - half - cruise_s) / half)
        i = min(int(np.searchsorted(along, d)), len(along) - 2)
        heading = math.atan2(points[i + 1, 1] - points[i, 1], points[i + 1, 0] - points[i, 0])

        request = SetEntityPose.Request(
            entity=Entity(name="helicopter", type=Entity.MODEL), pose=pose_at(x, y, z, heading)
        )
        self.place.call_async(request)
        self.pose_pub.publish(stamped(pose_at(x, y, 0.4, heading), self.get_clock().now().to_msg()))
        if len(f["strip"].points) < np.searchsorted(
            along, d, side="right"
        ):  # the scanned strip grows with the cruise
            f["strip"].points = [
                Point(x=px, y=py, z=0.2) for px, py in points[: np.searchsorted(along, d, side="right"), :2]
            ]
            self.strips_pub.publish(self.strips)

        if t >= self.up_down_s + cruise_s:
            self.flight = None
            self.spin_rotors(0.0)
            f["strip"].action = Marker.DELETE
            self.strips_pub.publish(self.strips)
            self.done_pub.publish(Empty())
            self.get_logger().info(f"landed after {t:.1f} s and {along[-1]:.0f} m")


def main() -> None:
    run_node(HelicopterPilot)


if __name__ == "__main__":
    main()
