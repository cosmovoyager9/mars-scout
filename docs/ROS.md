# ROS 2 layer: a mission in Gazebo

The core library (`src/marsscout/`) decides everything: belief map, route planning, scouting. The ROS 2 package `ros_ws/src/marsscout_ros` connects it to the Gazebo rover and helicopter and shows the mission in RViz. Tested with ROS 2 Jazzy and Gazebo Harmonic. World and robots: [`GAZEBO.md`](GAZEBO.md). Rover and helicopter models courtesy NASA/JPL-Caltech.

## Run

Once (and again after adding files to the package):

    cd ros_ws && colcon build --symlink-install && cd ..

Each time, in a terminal without `.venv` activated:

    source ros_ws/install/setup.bash
    ros2 launch marsscout_ros mission.launch.py speed:=0.5

| Argument | Default | Meaning |
|---|---|---|
| `patch` | `landing` | terrain patch, `landing` or `rough` |
| `start`, `goal` | `[1700.0, 300.0]`, `[1660.0, 345.0]` | metres [south, east] of the patch's north-west corner, as in `configs/default.yaml`; the default is a 60 m drive |
| `strategy` | `uncertainty_driven` | `none`, `fixed_lookahead` or `uncertainty_driven` |
| `unseen_cost` | `bias_corrected` | `prior` or `bias_corrected` |
| `speed` | `0.0422` | rover top speed in m/s. The default is the real rover's (152 m/h); `0.5` is about 12 times faster and is not realistic |
| `window`, `rviz` | `true` | show the Gazebo window / RViz |

When the mission ends, the mission node writes a summary to `results/ros/last_mission.json`.

## Nodes

```
                    plan (route)                wheel speeds + steering angles
  mission  ───────────────────────►  rover_driver  ─────────────────────────►  Gazebo rover
     ▲  │ flight (points to fly)                                                     │
     │  └────────────────────────►  helicopter_pilot ── "put it here" 20×/s ──►  Gazebo helicopter
     │         flight_done  ◄───────────┘                                            │
     └──────────────────────── rover's true pose ◄───────────────────────────────────┘
```

- **`mission`** (`mission_node.py`): the brain. It owns the core library's `Mission` (truth, belief, planner, scouting strategy). Each time the rover reaches the next 1 m cell of its planned route (it is then nearer to that cell's centre than to the previous one's) it runs one mission step there: sense the ground within the rover's camera range, replan (D* Lite), and let the strategy decide on a flight. It sends the route to the rover driver and a flight to the pilot, and holds the rover until the helicopter has landed (in the core library a flight takes no rover time). It also puts both robots into Gazebo at the start, scores the drive on the rover's true position and publishes everything RViz shows.
- **`rover_driver`** (`rover_driver.py`): the driver. Ten times a second it compares the rover's pose with the route, picks a forward speed and turn rate (pure pursuit: aim at the route point 3 m ahead), and turns them into a steering angle and spin for each wheel (`marsscout.drive`). No route: stand still.
- **`helicopter_pilot`** (`helicopter_pilot.py`): the pilot. The helicopter is kinematic, so "flying" means telling Gazebo twenty times a second where it is: straight up, along the flight's points at 5 m/s and 5 m above the ground, straight down. Flight time is the core library's (20 s for take-off and landing + distance / speed). It spins the rotors, draws the strip being scanned for RViz as it goes (removed on landing, when the belief map shows what was found), and reports when it has landed.
- **`parameter_bridge`** (from `ros_gz_bridge`, not ours): the interpreter between Gazebo's messages and ROS's: clock and rover pose into ROS, wheel, steering and rotor commands and the "create" and "set pose" services into Gazebo.
- **RViz**: the top-down map view (`rviz/mission.rviz`).

Our three nodes run with the project's own Python (`.venv`): the core library needs numba, which is installed there and fails to import under the system Python (it trips over the system's older `coverage` package).

## Topics

| Topic | Type | From → to | Content |
|---|---|---|---|
| `/model/rover/pose` | `geometry_msgs/PoseStamped` | Gazebo → mission, rover_driver | the rover's true pose, 20 Hz |
| `/plan` | `nav_msgs/Path` | mission → rover_driver, RViz | route still to drive; empty = stop |
| `/driven` | `nav_msgs/Path` | mission → RViz | the rover's true track so far, a point every 0.25 m |
| `/flight` | `nav_msgs/Path` | mission → helicopter_pilot | a flight as points 1 m apart, z = ground height |
| `/flight_done` | `std_msgs/Empty` | helicopter_pilot → mission | the helicopter has landed |
| `/belief/cost` | `nav_msgs/OccupancyGrid` | mission → RViz | believed driving cost on a square-root scale: 0 = cost 1 (flat and smooth), 100 = cost 2.5 or more; −128 = hazard |
| `/belief/unseen` | `nav_msgs/OccupancyGrid` | mission → RViz | 1 = known from the orbital map only, 0 = seen up close by the rover or the helicopter |
| `/scan_strips` | `visualization_msgs/MarkerArray` | helicopter_pilot → RViz | the strip of ground being scanned, growing during a flight, removed on landing |
| `/tf` | transform `map` → `rover` | mission → RViz | the rover's true pose as a frame (a view can follow it) |
| `/ends`, `/rover/pose2d`, `/helicopter/pose2d` | markers, poses | → RViz | start and goal, robot positions on the map |
| `/model/rover/joint/wheel_*_joint/cmd_vel`, `.../steer_*_joint/cmd_pos` | `std_msgs/Float64` | rover_driver → Gazebo | wheel spin (rad/s), steering angle (rad) |
| `/model/helicopter/joint/rotor_*_joint/cmd_vel` | `std_msgs/Float64` | helicopter_pilot → Gazebo | rotor spin |

Frame `map` is the Gazebo world frame (x east, y north). RViz is flat: heights there only stack the layers.

## What RViz shows

- **Ground:** the belief's driving cost in grey: white = easy, darker = costlier (steeper or rougher), **red = hazard**. The values −128 and 0–100 are chosen to get exactly these colours from RViz's fixed "map" colour table.
- **Blue tint:** ground known from the orbital map only. It looks smooth and nearly hazard-free because the orbital map cannot see metre-scale detail. Where the rover's cameras or a helicopter scan have seen the ground, the tint is gone and the true detail shows.
- **Light blue band:** the strip the helicopter is scanning right now. **Green line:** planned route. **Magenta line:** the rover's true track. Orange arrow: rover; cyan arrow: helicopter (in flight); blue and green discs: start and goal.

## What is simplified

- **Perfect localisation:** the nodes use Gazebo's true rover pose. An estimator comes later (EKF step).
- **Perfect sensing, as in the core library:** "seeing" copies the truth map into the belief around the rover and under a flight; no camera is simulated.
- **A flight is instant for the mission and takes time only in Gazebo:** the belief gets the whole scan when the flight is decided; the rover waits and RViz shows the scan when the helicopter has landed.
- **The helicopter starts 4 m east of the rover** instead of on the same cell, so the two models don't overlap.
- **The rover does not move cell to cell.** The mission steps through the cells of the planned route as the rover passes them (45 on the default route, as in the core library), while the rover itself drives smoothly, rounds the route's corners and crosses other cells. Distance, route cost (metres × the true cost of the cell under the rover) and hazard cells entered are therefore measured on the rover's true track.
- **The rover counts as a point** at its centre for cost and hazards, as in the core library; its wheels are about 1.1 m to either side.
- **Routes follow the grid:** the planner moves between neighbouring cells, so a route consists of stretches in 8 directions (see "Limits" in [`RESULTS.md`](RESULTS.md)); the driver rounds the corners but does not straighten the route.

## Checked

A 60 m mission per patch (default start and goal, `uncertainty_driven`, `bias_corrected`, `speed:=0.5`, no windows), against the core library alone on the same mission (2026-11-27; `results/ros/landing_60m_speed0.5.json`, `results/ros/rough_60m_speed0.5.json`):

| | landing, in Gazebo | landing, core library alone | rough, in Gazebo | rough, core library alone |
|---|---|---|---|---|
| Reached the goal | yes | yes | yes | yes |
| Distance | 60.3 m driven, 45 route cells | 45 moves | 60.1 m driven, 45 route cells | 45 moves |
| True route cost | 68.9 (along the track) | 70.3 | 100.9 (along the track) | 103.5 |
| Flights | 1, 53.2 m | 1, 53.2 m | 0 | 0 |
| Hazard cells entered | 0 | 0 | 0 | 0 |
| Simulated time | 161 s | – | 133 s | – |

One mission per patch at 12 times the real rover's top speed: a check that the pieces work together, not a result. No flight happened on the rough patch because no landing pad was known at that start, in Gazebo as in the core library.

With the Gazebo window and RViz open the same landing mission also completed on 2026-11-26 (before the route-following and display changes of 2026-11-27); the simulation then ran at 0.37 of real time (one measurement).

## Known issues (WSL2)

- Only one mission at a time: a second Gazebo on the same machine publishes on the same topics and the two missions mix.
- RViz prints one error when it first draws a map ("indexed_8bit_image ... active samplers with a different type refer to the same texture image unit"), with the graphics card and with software drawing alike.
- Gazebo's window once crashed in the graphics driver when RViz started in the same instant; the launch file now starts RViz 8 s later, and the crash has not come back in the one run since.
- ROS does not accept Gazebo's default steering topic names (a name part that is just "0"); the rover model names them `.../steer_<wheel>_joint/cmd_pos`.
