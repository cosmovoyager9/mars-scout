"""Mission node: the team's brain. It runs the core library's mission (belief map, planner,
scouting strategy) against the rover's true position in Gazebo.

Every time the rover reaches the next cell of its route, the mission senses the ground around it,
replans and lets the scouting strategy decide on a flight. The rover driver gets the route; the helicopter
pilot gets the flight, and the rover is held until the helicopter has landed (in the core
library a flight takes no rover time). Localisation is perfect: the pose is Gazebo's own.

Run from the repository's top folder (the launch file does this), where configs/ and data/ are.
"""

from __future__ import annotations

import array
import json
import math
from pathlib import Path as FilePath

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from ros_gz_interfaces.srv import SpawnEntity
from std_msgs.msg import Empty
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from marsscout.belief import Truth, prior_from_config
from marsscout.config import load_config
from marsscout.heightmap import from_terrain
from marsscout.planners import Cell
from marsscout.sim import Mission
from marsscout.terrain import from_config
from marsscout_ros.common import LATCHED, MAP_FRAME, heading_of, pose_at, run_node, stamped

MODELS = FilePath("data/models")
ROVER_DROP_M = 0.3  # the rover is let go this far above the ground and settles on its suspension
HELICOPTER_BESIDE_M = 4.0  # the helicopter starts this far east of the rover (they share a cell in the core library)
OFF_ROUTE_CELLS = 2.0  # further than this from its place on the route, the rover has left it: plan afresh from where it is
TRACK_STEP_M = 0.25  # spacing of the points of the driven track shown in RViz
MAP_PERIOD_S = 2.0  # the belief maps are large; send them at most this often
LAYER_M = 0.1  # spacing of the display layers in RViz
# RViz colours a map by fixed tables. In its "map" table 0..100 runs from white to black and -128 is red;
# in its "costmap" table 0 is see-through and 1 is blue.
BLACK_AT_COST = 2.5  # belief cost drawn black (1 = flat and smooth = white); few drivable cells cost more
HAZARD, UNSEEN = -128, 1


class MissionNode(Node):
    def __init__(self) -> None:
        super().__init__("mission")
        patch = self.declare_parameter("patch", "landing").value
        cfg = load_config(self.declare_parameter("config", "configs/default.yaml").value, patch)
        cfg["mission"]["start_m"] = list(self.declare_parameter("start_m", cfg["mission"]["start_m"]).value)
        cfg["mission"]["goal_m"] = list(self.declare_parameter("goal_m", cfg["mission"]["goal_m"]).value)
        cfg["mission"]["unseen_cost"] = self.declare_parameter("unseen_cost", "bias_corrected").value
        cfg["scouting"]["strategy"] = self.declare_parameter("strategy", "uncertainty_driven").value
        self.result_file = FilePath(self.declare_parameter("result_file", "results/ros/last_mission.json").value)
        self.cfg, self.world = cfg, f"jezero_{patch}"

        terrain = from_config(cfg["terrain"], cfg["seed"])
        self.truth = Truth.from_terrain(terrain, cfg["traversability"])
        belief = prior_from_config(terrain, cfg["prior"], cfg["traversability"], cfg["seed"])
        self.frame = from_terrain(terrain)  # converts between grid cells and Gazebo's x, y
        self.mission = Mission(self.truth, belief, cfg)
        self.started = self.holding = self.finished = self.map_changed = False
        self.track: list[tuple[float, float]] = []  # the rover's true positions, for RViz
        self.last_xy: tuple[float, float] | None = None
        self.under: Cell | None = None  # the cell under the rover's centre
        self.driven_m = self.true_cost = 0.0
        self.hazard_entries = 0

        self.plan_pub = self.create_publisher(Path, "plan", LATCHED)
        self.driven_pub = self.create_publisher(Path, "driven", LATCHED)
        self.flight_pub = self.create_publisher(Path, "flight", 10)
        self.cost_pub = self.create_publisher(OccupancyGrid, "belief/cost", LATCHED)
        self.unseen_pub = self.create_publisher(OccupancyGrid, "belief/unseen", LATCHED)
        self.rover_pub = self.create_publisher(PoseStamped, "rover/pose2d", 10)
        self.ends_pub = self.create_publisher(MarkerArray, "ends", LATCHED)
        self.tf = TransformBroadcaster(self)

        self.helicopter_xy = self.spawn_robots()
        self.publish_ends()
        self.publish_maps()
        self.create_subscription(PoseStamped, "/model/rover/pose", self.on_pose, 10)
        self.create_subscription(Empty, "flight_done", self.on_landed, 10)
        self.create_timer(MAP_PERIOD_S, self.publish_maps)
        self.get_logger().info(f"{self.world}: {cfg['scouting']['strategy']}, unseen cost {cfg['mission']['unseen_cost']}, "
                               f"from cell {self.mission.cell} to {self.mission.goal}")

    # Grid <-> Gazebo -------------------------------------------------------------------------

    def xy(self, cell: tuple[float, float]) -> tuple[float, float]:
        return self.frame.to_world(*cell)

    def ground_z(self, cell: Cell) -> float:
        return float(self.frame.z()[cell])

    def spawn_robots(self) -> tuple[float, float]:
        """Put both robots at the start, the rover facing the goal. Returns where the helicopter stands."""
        spawn = self.create_client(SpawnEntity, f"/world/{self.world}/create")
        while not spawn.wait_for_service(timeout_sec=2.0):
            self.get_logger().info("waiting for Gazebo...")
        start, goal = self.mission.cell, self.mission.goal
        (x, y), (goal_x, goal_y) = self.xy(start), self.xy(goal)
        beside = (start[0], start[1] + round(HELICOPTER_BESIDE_M / self.frame.cell_m))
        robots = {"rover": pose_at(x, y, self.ground_z(start) + ROVER_DROP_M, math.atan2(goal_y - y, goal_x - x)),
                  "helicopter": pose_at(*self.xy(beside), self.ground_z(beside))}  # fmt: skip
        for name, pose in robots.items():
            request = SpawnEntity.Request()
            request.entity_factory.name, request.entity_factory.pose = name, pose
            request.entity_factory.sdf_filename = str((MODELS / name / "model.sdf").resolve())
            rclpy.spin_until_future_complete(self, spawn.call_async(request))
        return self.xy(beside)

    # The mission ------------------------------------------------------------------------------

    def on_pose(self, msg: PoseStamped) -> None:
        position = msg.pose.position
        xy = (position.x, position.y)
        self.rover_pub.publish(stamped(pose_at(*xy, 4 * LAYER_M, heading_of(msg.pose.orientation)), msg.header.stamp))
        self.send_rover_frame(msg)
        if self.finished:
            return
        here = self.frame.to_grid(*xy)
        self.measure(xy, (round(here[0]), round(here[1])))
        if not self.started:
            self.started = True
            self.decide()
            return
        # The mission's cell moves along the planned route, not to whichever cell is under the rover: a rover
        # driving along the edge between two rows of cells would switch cell, and with it route, every metre.
        plan = self.mission.plan
        if len(plan) > 1 and math.dist(here, plan[1]) < math.dist(here, plan[0]):
            self.mission.move_to(plan[1])
        elif math.dist(here, self.mission.cell) > OFF_ROUTE_CELLS:
            self.mission.move_to(self.under)
        else:
            return
        if self.mission.cell == self.mission.goal:
            self.finish("reached the goal")
        else:
            self.decide()

    def measure(self, xy: tuple[float, float], under: Cell) -> None:
        """Score the drive on the rover's true position: distance, cost and hazard cells entered; extend the track."""
        if self.last_xy is not None:
            step_m = math.dist(self.last_xy, xy)
            self.driven_m += step_m
            self.true_cost += step_m * self.truth.cost[under]  # same unit as the planner's route cost: metres x cost
        if under != self.under:
            self.hazard_entries += bool(self.truth.hazard[under])
        self.last_xy, self.under = xy, under
        if not self.track or math.dist(self.track[-1], xy) >= TRACK_STEP_M:
            self.track.append(xy)
            self.publish_route(self.driven_pub, self.track)

    def send_rover_frame(self, msg: PoseStamped) -> None:
        """Tell RViz where the rover is as a frame, so that the map frame exists and a view can follow the rover."""
        frame = TransformStamped()
        frame.header.frame_id, frame.header.stamp, frame.child_frame_id = MAP_FRAME, msg.header.stamp, "rover"
        t, p = frame.transform.translation, msg.pose.position
        t.x, t.y, t.z = p.x, p.y, p.z
        frame.transform.rotation = msg.pose.orientation
        self.tf.sendTransform(frame)

    def decide(self) -> None:
        """One step of the core mission at the rover's cell; pass on whatever it decided."""
        flights = len(self.mission.result.flights)
        if not self.mission.think():
            self.finish("no route left on the belief map")
            return
        self.map_changed = True
        if len(self.mission.result.flights) > flights:
            self.holding = True
            self.publish_route(self.plan_pub, [])  # the rover waits while the helicopter flies
            self.publish_flight(self.mission.result.flights[-1])
        elif not self.holding:
            self.publish_plan()

    def on_landed(self, _: Empty) -> None:
        self.holding = False
        self.publish_plan()

    def finish(self, why: str) -> None:
        self.finished = True
        self.publish_route(self.plan_pub, [])
        self.publish_maps()
        result = self.mission.result
        summary = {"world": self.world, "strategy": self.cfg["scouting"]["strategy"], "unseen_cost": self.cfg["mission"]["unseen_cost"],
                   "start_cell": result.path[0], "goal_cell": self.mission.goal, "ended": why, "reached_goal": result.reached_goal,
                   "driven_m": self.driven_m, "route_cells": result.steps, "hazard_entries": self.hazard_entries, "replans": result.replans,
                   "true_cost_along_track": self.true_cost,
                   "flights": len(result.flights), "flown_m": result.flown_m, "sim_time_s": self.get_clock().now().nanoseconds / 1e9}  # fmt: skip
        self.result_file.parent.mkdir(parents=True, exist_ok=True)
        self.result_file.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        self.get_logger().info(f"mission over: {why}; {summary}")

    # What RViz and the other nodes get --------------------------------------------------------

    def publish_plan(self) -> None:
        self.publish_route(self.plan_pub, [self.xy(cell) for cell in self.mission.plan])

    def publish_route(self, publisher, points: list[tuple[float, float]]) -> None:
        stamp = self.get_clock().now().to_msg()
        route = Path(poses=[stamped(pose_at(*xy, 3 * LAYER_M), stamp) for xy in points])
        route.header.frame_id, route.header.stamp = MAP_FRAME, stamp
        publisher.publish(route)

    def publish_flight(self, waypoints: list[Cell]) -> None:
        """The flight as points a metre apart, each with the ground height under it."""
        points = []
        for a, b in zip(waypoints, waypoints[1:]):
            steps = max(1, round(math.dist(a, b) * self.frame.cell_m))
            points += [(a[0] + (b[0] - a[0]) * i / steps, a[1] + (b[1] - a[1]) * i / steps) for i in range(steps)]
        points.append(waypoints[-1])
        stamp = self.get_clock().now().to_msg()
        flight = Path(poses=[stamped(pose_at(*self.xy(p), self.ground_z((round(p[0]), round(p[1])))), stamp) for p in points])
        # The helicopter takes off from where it really stands (beside the rover on the first flight).
        flight.poses[0].pose.position.x, flight.poses[0].pose.position.y = self.helicopter_xy
        self.helicopter_xy = self.xy(waypoints[-1])
        flight.header.frame_id, flight.header.stamp = MAP_FRAME, stamp
        self.flight_pub.publish(flight)
        self.get_logger().info(f"flight {len(self.mission.result.flights)}: {waypoints[0]} -> {waypoints[1]} -> {waypoints[2]}")

    def publish_maps(self) -> None:
        """The belief as two maps: driving cost in grey with hazards in red, and a blue tint for ground not yet seen up close."""
        if self.started and (self.holding or not self.map_changed):
            return  # a scan is shown once the helicopter has landed
        self.map_changed = False
        belief = self.mission.belief
        # Square root: most ground is cheap, and this spreads the small differences there over more shades of grey.
        cost = 100 * np.sqrt(np.clip((belief.cost - 1) / (BLACK_AT_COST - 1), 0, 1))
        cost[~np.isfinite(belief.cost)] = HAZARD
        # Heights only stack the layers in RViz's top-down view: cost, unseen tint, then routes and robots.
        self.publish_grid(self.cost_pub, cost, 0.0)
        self.publish_grid(self.unseen_pub, UNSEEN * (belief.uncertainty > 0), LAYER_M)

    def publish_grid(self, publisher, grid: np.ndarray, height: float) -> None:
        rows, cols = grid.shape
        west, south = self.xy((rows - 1, 0))
        msg = OccupancyGrid()
        msg.header.frame_id, msg.header.stamp = MAP_FRAME, self.get_clock().now().to_msg()
        msg.info.resolution, msg.info.width, msg.info.height = self.frame.cell_m, cols, rows
        msg.info.origin = pose_at(west - self.frame.cell_m / 2, south - self.frame.cell_m / 2, height)
        # A map message starts at its south-west corner; our grids start in the north.
        msg.data = array.array("b", np.round(grid[::-1]).astype(np.int8).tobytes())
        publisher.publish(msg)

    def publish_ends(self) -> None:
        markers = MarkerArray()
        for i, (cell, rgb) in enumerate(((self.mission.cell, (0.1, 0.4, 1.0)), (self.mission.goal, (0.1, 0.9, 0.2)))):
            marker = Marker(id=i, type=Marker.CYLINDER, pose=pose_at(*self.xy(cell), 3 * LAYER_M))
            marker.header.frame_id = MAP_FRAME
            marker.scale.x = marker.scale.y = 3.0
            marker.scale.z = 0.2
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = *rgb, 0.9
            markers.markers.append(marker)
        self.ends_pub.publish(markers)


def main() -> None:
    run_node(MissionNode)


if __name__ == "__main__":
    main()
