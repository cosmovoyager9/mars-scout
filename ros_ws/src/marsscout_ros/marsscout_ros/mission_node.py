"""Mission node: the team's brain. It runs the core library's mission (belief map, planner,
scouting strategy) against the rover's true position in Gazebo.

Every metre the rover drives, the mission senses the ground around it (line of sight from the
mast camera), replans and lets the scouting strategy decide on a flight. The rover driver gets the route;
the helicopter
pilot gets the flight, and the rover is held until the helicopter has landed (in the core
library a flight takes no rover time). Localisation is perfect: the pose is Gazebo's own.

Run from the repository's top folder (the launch file does this), where configs/ and data/ are.
"""

from __future__ import annotations

import array
import json
import math
import time
from pathlib import Path as FilePath

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from ros_gz_interfaces.srv import SpawnEntity
from rosgraph_msgs.msg import Clock as RosClock
from std_msgs.msg import Empty
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from marsscout.belief import Truth, block, park, prior_from_config
from marsscout.config import load_config
from marsscout.heightmap import from_terrain
from marsscout.planners import Cell
from marsscout.sim import Mission, cell_of
from marsscout.terrain import from_config
from marsscout_ros.common import LATCHED, MAP_FRAME, heading_of, pose_at, run_node, stamped

MODELS = FilePath("data/models")
ROVER_DROP_M = 0.3  # the rover is let go this far above the ground and settles on its suspension
HELICOPTER_BESIDE_M = 4.0  # the helicopter starts this far east of the rover, as an obstacle like any landing
# the mission takes a step (sense, replan, scout) every time the rover has driven this far: a cell's length
STEP_M = 1.0
ROUTE_SPACING_M = 1.0  # spacing of the points of the route sent to the driver
# What the Gazebo window's camera follows: a point kept at the rover's place that does not turn with it
# (gazebo/systems/view_point.py).
VIEW_POINT = """<sdf version="1.9"><model name="view_point">
  <link name="point"><gravity>false</gravity></link>
  <plugin filename="gz-sim-python-system-loader-system" name="gz::sim::systems::PythonSystemLoader">
    <module_name>view_point</module_name>
  </plugin>
</model></sdf>"""
MAX_STRAYS = 5  # a rover carried onto known no-go ground this often gives up
GAZEBO_WAIT_S = 60  # how long to wait for the simulation at the start
# no clock tick from Gazebo for this long (real time): the simulation is gone (a paused one still ticks)
GAZEBO_SILENT_S = 10.0
OFF_LINE_M = (
    1.0  # further than this beside its line, the rover has left it: the mission plans from where it really is
)
TRACK_STEP_M = 0.25  # spacing of the points of the driven track shown in RViz
MAP_PERIOD_S = 2.0  # the belief maps are large; send them at most this often
LAYER_M = 0.1  # spacing of the display layers in RViz
# RViz colours a map by fixed tables. In its "map" table 0..100 runs from white to black and -128 is red;
# in its "costmap" table 0 is see-through and 1 is blue.
BLACK_AT_COST = 2.5  # belief cost drawn black (1 = flat and smooth = white); few drivable cells cost more
HAZARD, UNSEEN = -128, 1
LABEL_NORTH_M, LABEL_HEIGHT_M = 30.0, 4.0  # the label: how far north of start and goal, and its letter height


class MissionNode(Node):
    def __init__(self) -> None:
        super().__init__("mission")
        patch = self.declare_parameter("patch", "landing").value
        cfg = load_config(self.declare_parameter("config", "configs/default.yaml").value, patch)
        cfg["mission"]["start_m"] = list(self.declare_parameter("start_m", cfg["mission"]["start_m"]).value)
        cfg["mission"]["goal_m"] = list(self.declare_parameter("goal_m", cfg["mission"]["goal_m"]).value)
        cfg["mission"]["map_correction"] = self.declare_parameter(
            "map_correction", cfg["mission"]["map_correction"]
        ).value
        cfg["scouting"]["strategy"] = self.declare_parameter("strategy", cfg["scouting"]["strategy"]).value
        self.result_file = FilePath(
            self.declare_parameter("result_file", "results/ros/last_mission.json").value
        )
        label = self.declare_parameter("label", "").value  # text shown in RViz above the route
        self.cfg, self.world = cfg, f"jezero_{patch}"

        terrain = from_config(cfg["terrain"])
        self.truth = Truth.from_terrain(terrain, cfg["traversability"], cfg["footprint"])
        belief = prior_from_config(
            terrain, cfg["prior"], cfg["traversability"], cfg["seed"], cfg["footprint"]
        )
        self.frame = from_terrain(terrain)  # converts between grid cells and Gazebo's x, y
        self.mission = Mission(self.truth, belief, cfg)
        self.started = self.holding = self.finished = self.map_changed = False
        self.track: list[tuple[float, float]] = []  # the rover's true positions, for RViz
        self.last_xy: tuple[float, float] | None = None
        self.under: Cell | None = None  # the cell under the rover's centre
        self.driven_m = self.true_cost = 0.0
        self.hazard_entries = 0
        self.strays = 0  # times the rover found itself on ground it already knew to be no-go
        self.leg: np.ndarray | None = (
            # the straight line the rover is on: from where the mission placed it to its aim point (cells)
            None
        )
        self.off_line_m: list[float] = []  # the rover's distance from that line, at every pose

        self.plan_pub = self.create_publisher(Path, "plan", LATCHED)
        self.before_scan_pub = self.create_publisher(Path, "plan_before_scan", LATCHED)
        self.driven_pub = self.create_publisher(Path, "driven", LATCHED)
        self.flight_pub = self.create_publisher(Path, "flight", 10)
        self.cost_pub = self.create_publisher(OccupancyGrid, "belief/cost", LATCHED)
        self.unseen_pub = self.create_publisher(OccupancyGrid, "belief/unseen", LATCHED)
        self.rover_pub = self.create_publisher(PoseStamped, "rover/pose2d", 10)
        self.ends_pub = self.create_publisher(MarkerArray, "ends", LATCHED)
        self.label_pub = self.create_publisher(Marker, "label", LATCHED)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)

        self.spawn_robots()
        self.publish_ends()
        self.publish_overview(label)
        self.publish_maps()
        self.create_subscription(PoseStamped, "/model/rover/pose", self.on_pose, 10)
        self.create_subscription(Empty, "flight_done", self.on_landed, 10)
        self.create_timer(MAP_PERIOD_S, self.publish_maps)
        self.last_tick_s = time.monotonic()
        self.create_subscription(RosClock, "/clock", self.on_tick, 10)
        self.create_timer(
            1.0, self.check_gazebo, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )  # real time: simulated time stops with Gazebo
        self.get_logger().info(
            f"{self.world}: {cfg['scouting']['strategy']}, map {cfg['mission']['map_correction']}, "
            f"from cell {self.mission.cell} to {self.mission.goal}"
        )

    # Grid <-> Gazebo -------------------------------------------------------------------------

    def xy(self, cell: tuple[float, float]) -> tuple[float, float]:
        return self.frame.to_world(*cell)

    def ground_z(self, cell: Cell) -> float:
        return float(self.frame.z()[cell])

    def spawn_robots(self) -> None:
        """Put both robots at the start, the rover facing the goal and the helicopter beside it."""
        spawn = self.create_client(SpawnEntity, f"/world/{self.world}/create")
        for _ in range(GAZEBO_WAIT_S // 2):
            if spawn.wait_for_service(timeout_sec=2.0):
                break
            self.get_logger().info("waiting for Gazebo...")
        else:
            raise SystemExit(f"no Gazebo simulation of {self.world} answered within {GAZEBO_WAIT_S} s")
        start, goal = self.mission.cell, self.mission.goal
        (x, y), (goal_x, goal_y) = self.xy(start), self.xy(goal)
        beside = (start[0], start[1] + round(HELICOPTER_BESIDE_M / self.frame.cell_m))
        robots = {
            "rover": pose_at(x, y, self.ground_z(start) + ROVER_DROP_M, math.atan2(goal_y - y, goal_x - x)),
            "helicopter": pose_at(*self.xy(beside), self.ground_z(beside)),
        }
        for name, pose in robots.items():
            request = SpawnEntity.Request()
            request.entity_factory.name, request.entity_factory.pose = name, pose
            request.entity_factory.sdf_filename = str((MODELS / name / "model.sdf").resolve())
            rclpy.spin_until_future_complete(self, spawn.call_async(request))
        request = SpawnEntity.Request()
        request.entity_factory.sdf, request.entity_factory.pose = VIEW_POINT, robots["rover"]
        rclpy.spin_until_future_complete(self, spawn.call_async(request))
        self.mission.planner.update(park(self.mission.belief, beside))
        if self.mission.scout:
            self.mission.scout.heli.cell = beside

    # The mission ------------------------------------------------------------------------------

    def check_gazebo(self) -> None:
        if not self.finished and time.monotonic() - self.last_tick_s > GAZEBO_SILENT_S:
            self.finish("Gazebo's simulation is gone")
            raise SystemExit("mission stopped: Gazebo's simulation is gone")

    def on_tick(self, _: RosClock) -> None:
        self.last_tick_s = time.monotonic()

    def on_pose(self, msg: PoseStamped) -> None:
        position = msg.pose.position
        xy = (position.x, position.y)
        self.rover_pub.publish(
            stamped(pose_at(*xy, 4 * LAYER_M, heading_of(msg.pose.orientation)), msg.header.stamp)
        )
        self.send_rover_frame(msg)
        if self.finished:
            return
        here = self.frame.to_grid(*xy)
        self.measure(xy, cell_of(here))
        if not self.started:
            self.started = True
            self.decide()
        elif (
            math.dist(here, self.mission.position) * self.frame.cell_m >= STEP_M
            or cell_of(here) == self.mission.goal
        ):
            self.mission.move_to(self.place_on_line(here))
            if self.mission.cell == self.mission.goal:
                self.finish("reached the goal")
            else:
                self.decide()

    def place_on_line(self, here: tuple[float, float]) -> tuple[float, float]:
        """Where the mission takes the rover to be: the point of its line nearest to it. Planning from the
        rover's true position instead would move the line under a rover that slips sideways, and nothing would
        bring it back;
        from a point on the line the route stays put and the driver steers back onto it."""
        (row, col), beside_m = self.nearest_on_line(here)
        return (row, col) if beside_m <= OFF_LINE_M else (float(here[0]), float(here[1]))

    def nearest_on_line(self, here: tuple[float, float]) -> tuple[tuple[float, float], float]:
        if self.leg is None or len(self.leg) < 2:
            return (float(here[0]), float(here[1])), 0.0
        start, along = self.leg[0], self.leg[1] - self.leg[0]
        share = float(np.clip((np.array(here) - start) @ along / max(along @ along, 1e-9), 0.0, 1.0))
        row, col = start + share * along
        return (float(row), float(col)), math.dist(here, (row, col)) * self.frame.cell_m

    def measure(self, xy: tuple[float, float], under: Cell) -> None:
        """Score the drive on the rover's true position: distance, cost and hazards met; extend the track.

        As in the benchmark, a hazard entry is a true hazard under the rover's body (closer than its
        half-width).
        """
        over_hazard = bool(self.truth.contact[under])
        if self.last_xy is not None:
            step_m = math.dist(self.last_xy, xy)
            self.driven_m += step_m
            if (
                not over_hazard
            ):  # metres with a hazard under the body have no cost; they are counted as hazard entries
                self.true_cost += (
                    step_m * self.truth.ground[under]
                )  # the terrain's cost alone, as in the benchmark: metres x cost
        if under != self.under:
            self.hazard_entries += over_hazard
        self.last_xy, self.under = xy, under
        if not self.holding:
            self.off_line_m.append(self.nearest_on_line(self.frame.to_grid(*xy))[1])
        if not self.track or math.dist(self.track[-1], xy) >= TRACK_STEP_M:
            self.track.append(xy)
            self.publish_route(self.driven_pub, self.track)

    def send_rover_frame(self, msg: PoseStamped) -> None:
        """Tell RViz where the rover is as a frame, so that the map frame exists and a view can follow the
        rover."""
        frame = TransformStamped()
        frame.header.frame_id, frame.header.stamp, frame.child_frame_id = MAP_FRAME, msg.header.stamp, "rover"
        t, p = frame.transform.translation, msg.pose.position
        t.x, t.y, t.z = p.x, p.y, p.z
        frame.transform.rotation = msg.pose.orientation
        self.tf.sendTransform(frame)

    def decide(self) -> None:
        """One step of the core mission at the rover's cell; pass on whatever it decided."""
        flights = len(self.mission.result.flights)
        if self.strayed() and not self.give_up_passage():
            self.finish("could not hold its route")
            return
        if not self.mission.think():
            self.finish("no route left on the belief map")
            return
        self.map_changed = True
        if len(self.mission.result.flights) > flights:
            self.holding = True
            self.publish_route(self.plan_pub, [])  # the rover waits while the helicopter flies
            self.publish_route(
                self.before_scan_pub, [self.xy(cell) for cell in self.mission.plan_before_scan]
            )
            self.publish_flight(self.mission.result.flights[-1])
        elif not self.holding:
            self.publish_plan()

    def strayed(self) -> bool:
        """The rover stands on ground the belief already had as no-go: it could not hold its route here.
        (The grid rover of the benchmark never does this; one driven by a real controller on a side slope
        can.)"""
        mission = self.mission
        return mission.retreat is None and not math.isfinite(mission.belief.cost[mission.cell])

    def give_up_passage(self) -> bool:
        """Block the free ground around the rover, so that after backing out the next route goes another way
        instead of trying the same passage again. False once this has happened too often."""
        self.strays += 1
        if self.strays > MAX_STRAYS:
            return False
        belief, (row, col) = self.mission.belief, self.mission.cell
        around = [
            (r, c)
            for r in range(row - 2, row + 3)
            for c in range(col - 2, col + 3)
            if math.isfinite(belief.cost[r, c])
        ]
        if around:
            self.mission.planner.update(block(belief, around))
        return True

    def on_landed(self, _: Empty) -> None:
        self.holding = False
        self.publish_plan()

    def finish(self, why: str) -> None:
        self.finished = True
        self.publish_route(self.plan_pub, [])
        self.publish_maps()
        result = self.mission.result
        summary = {
            "world": self.world,
            "strategy": self.cfg["scouting"]["strategy"],
            "map_correction": self.cfg["mission"]["map_correction"],
            "start_cell": result.path[0],
            "goal_cell": self.mission.goal,
            "ended": why,
            "reached_goal": result.reached_goal,
            "driven_m": self.driven_m,
            "mission_steps": result.steps,
            "hazard_entries": self.hazard_entries,
            "replans": result.replans,
            "true_cost_along_track": self.true_cost,
            "strays": self.strays,
            "back_out_steps": result.back_out_steps,
            "off_line_m": dict(
                zip(
                    ("median", "p95", "max"),
                    np.percentile(self.off_line_m or [0.0], [50, 95, 100]).round(3).tolist(),
                )
            ),
            "flights": len(result.flights),
            "flown_m": result.flown_m,
            "sim_time_s": self.get_clock().now().nanoseconds / 1e9,
        }
        self.result_file.parent.mkdir(parents=True, exist_ok=True)
        self.result_file.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        self.get_logger().info(f"mission over: {why}; {summary}")

    # What RViz and the other nodes get --------------------------------------------------------

    def publish_plan(self) -> None:
        """The way ahead as the core library straightened it, as points a metre apart for the driver."""
        legs = self.mission.route()
        self.leg = legs[:2]
        along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(legs, axis=0).T))]) * self.frame.cell_m
        at = np.append(np.arange(0.0, along[-1], ROUTE_SPACING_M), along[-1])
        self.publish_route(
            self.plan_pub,
            [self.xy((np.interp(d, along, legs[:, 0]), np.interp(d, along, legs[:, 1]))) for d in at],
        )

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
            points += [
                (a[0] + (b[0] - a[0]) * i / steps, a[1] + (b[1] - a[1]) * i / steps) for i in range(steps)
            ]
        points.append(waypoints[-1])
        stamp = self.get_clock().now().to_msg()
        flight = Path(
            poses=[
                stamped(pose_at(*self.xy(p), self.ground_z((round(p[0]), round(p[1])))), stamp)
                for p in points
            ]
        )
        flight.header.frame_id, flight.header.stamp = MAP_FRAME, stamp
        self.flight_pub.publish(flight)
        self.get_logger().info(
            f"flight {len(self.mission.result.flights)}: {waypoints[0]} -> {waypoints[1]} -> {waypoints[2]}"
        )

    def publish_maps(self) -> None:
        """The belief as two maps: driving cost in grey with hazards in red, and a blue tint for ground not
        yet seen up close."""
        if self.started and (self.holding or not self.map_changed):
            return  # a scan is shown once the helicopter has landed
        self.map_changed = False
        belief = self.mission.belief
        # Square root: most ground is cheap, and this spreads the small differences there over more shades of
        # grey.
        cost = 100 * np.sqrt(np.clip((belief.cost - 1) / (BLACK_AT_COST - 1), 0, 1))
        cost[~np.isfinite(belief.cost)] = HAZARD
        # Heights only stack the layers in RViz's top-down view: cost, unseen tint, then routes and robots.
        self.publish_grid(self.cost_pub, cost, 0.0)
        self.publish_grid(self.unseen_pub, UNSEEN * ~belief.known, LAYER_M)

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

    def publish_overview(self, label: str) -> None:
        """A frame in the middle between start and goal for RViz to look at, and the label north of both."""
        (x0, y0), (x1, y1) = self.xy(self.mission.cell), self.xy(self.mission.goal)
        centre = TransformStamped()
        centre.header.frame_id, centre.child_frame_id = MAP_FRAME, "mission_centre"
        centre.transform.translation.x, centre.transform.translation.y = (x0 + x1) / 2, (y0 + y1) / 2
        centre.transform.rotation.w = 1.0
        self.static_tf.sendTransform(centre)
        text = Marker(
            type=Marker.TEXT_VIEW_FACING,
            text=label,
            pose=pose_at((x0 + x1) / 2, max(y0, y1) + LABEL_NORTH_M, 5 * LAYER_M),
        )
        text.header.frame_id = MAP_FRAME
        text.scale.z = LABEL_HEIGHT_M
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        self.label_pub.publish(text)

    def publish_ends(self) -> None:
        markers = MarkerArray()
        for i, (cell, rgb) in enumerate(
            ((self.mission.cell, (0.1, 0.4, 1.0)), (self.mission.goal, (0.1, 0.9, 0.2)))
        ):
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
