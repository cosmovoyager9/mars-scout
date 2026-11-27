"""Small helpers shared by the nodes."""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

MAP_FRAME = "map"  # the Gazebo world frame: x east, y north
# For topics whose last message a late subscriber (RViz, a restarted node) should still get.
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def heading_of(q: Quaternion) -> float:
    """Yaw (rad, anticlockwise from east) of an orientation."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_at(x: float, y: float, z: float = 0.0, heading: float = 0.0) -> Pose:
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
    pose.orientation.z, pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
    return pose


def stamped(pose: Pose, stamp) -> PoseStamped:
    out = PoseStamped(pose=pose)
    out.header.frame_id, out.header.stamp = MAP_FRAME, stamp
    return out


def run_node(node_class: type[Node]) -> None:
    """Run a node until it is stopped (Ctrl-C, or the launch file shutting down)."""
    rclpy.init()
    try:
        rclpy.spin(node_class())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except SystemExit as stop:
        print(stop)
    except Exception:
        if rclpy.ok():  # a real error; once shutdown has begun, rclpy's own complaints about it are noise
            raise
