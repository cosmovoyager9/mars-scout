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
| `strategy` | `most_unseen` | `none`, `fixed_lookahead` or `most_unseen` |
| `map_correction` | `corrected` | `uncorrected` or `corrected` |
| `speed` | the real rover's | rover top speed in m/s. The default is read from `configs/gazebo_rover.yaml` (0.0422 m/s, 152 m/h); `0.5` is about 12 times faster and is not realistic |
| `follow` | `false` | the Gazebo window's camera follows the rover (`follow_offset`: where it sits from the rover, default 6 m west, 6 m north, 4.5 m up, in the world's directions) |
| `note` | empty | a line of text shown in RViz above the route |
| `window`, `rviz` | `true` | show the Gazebo window / RViz |

When the mission ends, the mission node writes a summary to `results/ros/last_mission.json`. Whenever `speed` is not the real rover's, RViz shows "Rover shown at N× real speed (flights not sped up)".

## Demo

    ros2 launch marsscout_ros demo.launch.py                    # with scouting
    ros2 launch marsscout_ros demo.launch.py strategy:=none     # the same drive without the helicopter

A 173 m drive on the rough patch, from cell (417, 700) to (534, 828), with the rover at 0.422 m/s, **ten times its real top speed**; the Gazebo camera follows the rover and RViz carries the labels "Demo route chosen to illustrate a case where scouting changes the route" and "Rover shown at 10x real speed (flights not sped up)". Before the rover moves, the helicopter scans 155 m along the planned route, across a field of hazards the orbital map does not show; the plan then goes around the field (grey line in RViz: the plan before the scan; green: after).

**The route was chosen because scouting changes it; it is an illustration, not a result.** It is a stretch of benchmark pair 15 of the rough patch, the pair where scouting lowered the route cost most in the first benchmark run (`python scripts/find_demo_route.py`). With the core library alone (`python scripts/find_demo_route.py --start 417 700 --goal 534 828`), the rover without a helicopter works its way through the hazard field and the scouted route costs far less; the script prints the figures and saves a picture in `results/demo_candidates/`.

Checked in Gazebo on 2026-11-28 without windows (`results/ros/pair15_stretch_10x.json`): goal reached after 184.2 m and 550 s of simulated time, 2 flights (199 m flown), no stray, no back-out, route cost along the track 291.8. No hazard came under the rover's body, counted as in the benchmark with a disc of its 1.35 m half-width around its centre; its corners reach 1.9 m, so this does not prove that no corner touched hazard ground. The rover stayed at least 4.0 m from the helicopter wherever it stood (from the recorded poses). One run, at ten times real speed. In the run of 2026-11-27, before the helicopter kept clear of the route, it had landed on the route 3.6 m from the goal and the rover passed 0.6 m from it.

How well the rover held its line, over five recorded runs of this stretch and a gentler one, (559, 912) → (695, 1015), during the changes of that day: while driving a leg it was at most 0.23–0.37 m from it (median 0.01–0.02 m, 95 % 0.12–0.18 m; from the recorded poses and plans). The mission's own measure (`off_line_m` in the summary), which also counts the moments right after the plan changes and the rover is not yet on its new leg, peaked at 0.22–0.87 m. The planner's 0.40 m safety margin was chosen with the first figure in view; it is not a bound on either.

Two earlier attempts on this stretch failed, and each led to a fix: the rover tipped over backwards on a 29° climb (the model's mass sat too high and the planner let a point rover pass 1 m from hazards: `GAZEBO.md`, tilt), and later it went back and forth beside the hazard field without end (the route moved with a rover that slipped sideways, and a failed passage was tried again and again).

## Nodes

```
                    plan (route)                wheel speeds + steering angles
  mission  ───────────────────────►  rover_driver  ─────────────────────────►  Gazebo rover
     ▲  │ flight (points to fly)                                                     │
     │  └────────────────────────►  helicopter_pilot ── "put it here" 20×/s ──►  Gazebo helicopter
     │         flight_done  ◄───────────┘                                            │
     └──────────────────────── rover's true pose ◄───────────────────────────────────┘
```

- **`mission`** (`mission_node.py`): the brain. It owns the core library's `Mission` (truth, belief, planner, scouting strategy). Every metre the rover drives it runs one mission step: sense the ground in line of sight of the mast camera, replan (D* Lite), and let the strategy decide on a flight. The mission takes the rover to be at the nearest point of the straight leg it is on (unless it is more than 1 m beside it), so the leg stays where it is and the driver steers back onto it. It sends the route to the rover driver and a flight to the pilot, and holds the rover until the helicopter has landed (in the core library a flight takes no rover time). It also puts both robots into Gazebo at the start, scores the drive on the rover's true position and publishes everything RViz shows.
- **`rover_driver`** (`rover_driver.py`): the driver. Ten times a second it compares the rover's pose with the route, picks a forward speed and turn rate (pure pursuit: aim at the route point 4 s of driving ahead, at least 1.5 m), and turns them into a steering angle and spin for each wheel (`marsscout.drive`). No route: stand still.
- **`helicopter_pilot`** (`helicopter_pilot.py`): the pilot. The helicopter is kinematic, so "flying" means telling Gazebo twenty times a second where it is: straight up, along the flight's points at 5 m/s and 5 m above the ground, straight down. Flight time is the core library's (20 s for take-off and landing + distance / speed). It spins the rotors, draws the strip being scanned for RViz as it goes (removed on landing, when the belief map shows what was found), and reports when it has landed.
- **`parameter_bridge`** (from `ros_gz_bridge`, not ours): the interpreter between Gazebo's messages and ROS's: clock and rover pose into ROS, wheel, steering and rotor commands and the "create" and "set pose" services into Gazebo.
- **RViz**: the top-down map view (`rviz/mission.rviz`).
- **Gazebo** runs as two processes, the simulation (`gz sim -s`) and its window (`gz sim -g`). When the simulation ends, the launch ends; the mission node also stops by itself if the simulation never answers or its clock goes silent for 10 s.

Our three nodes run with the project's own Python (`.venv`): the core library needs numba, which is installed there and fails to import under the system Python (it trips over the system's older `coverage` package).

## Topics

| Topic | Type | From → to | Content |
|---|---|---|---|
| `/model/rover/pose` | `geometry_msgs/PoseStamped` | Gazebo → mission, rover_driver | the rover's true pose, 20 Hz |
| `/plan` | `nav_msgs/Path` | mission → rover_driver, RViz | the way ahead as straight legs, a point every metre; empty = stop |
| `/plan_before_scan` | `nav_msgs/Path` | mission → RViz | the route as it was when the latest flight took off |
| `/label` | `visualization_msgs/Marker` | mission → RViz | text above the route: the launch file's `note` and the speed-up |
| `/driven` | `nav_msgs/Path` | mission → RViz | the rover's true track so far, a point every 0.25 m |
| `/flight` | `nav_msgs/Path` | mission → helicopter_pilot | a flight as points 1 m apart, z = ground height |
| `/flight_done` | `std_msgs/Empty` | helicopter_pilot → mission | the helicopter has landed |
| `/belief/cost` | `nav_msgs/OccupancyGrid` | mission → RViz | believed driving cost on a square-root scale: 0 = cost 1 (flat and smooth), 100 = cost 2.5 or more; −128 = hazard |
| `/belief/unseen` | `nav_msgs/OccupancyGrid` | mission → RViz | 1 = known from the orbital map only, 0 = seen up close by the rover or the helicopter |
| `/scan_strips` | `visualization_msgs/MarkerArray` | helicopter_pilot → RViz | the strip of ground being scanned, growing during a flight, removed on landing |
| `/tf`, `/tf_static` | transforms `map` → `rover`, `map` → `mission_centre` | mission → RViz | the rover's true pose as a frame; the point halfway between start and goal, which the RViz view looks at |
| `/ends`, `/rover/pose2d`, `/helicopter/pose2d` | markers, poses | → RViz | start and goal, robot positions on the map |
| `/model/rover/joint/wheel_*_joint/cmd_vel`, `.../steer_*_joint/cmd_pos` | `std_msgs/Float64` | rover_driver → Gazebo | wheel spin (rad/s), steering angle (rad) |
| `/model/helicopter/joint/rotor_*_joint/cmd_vel` | `std_msgs/Float64` | helicopter_pilot → Gazebo | rotor spin |

Frame `map` is the Gazebo world frame (x east, y north). RViz is flat: heights there only stack the layers.

## What RViz shows

- **Ground:** the belief's driving cost in grey: white = easy, darker = costlier (steeper or rougher), **red = hazard**. The values −128 and 0–100 are chosen to get exactly these colours from RViz's fixed "map" colour table.
- **Blue tint:** ground known from the orbital map only. It looks smooth and nearly hazard-free because the orbital map cannot see metre-scale detail. Where the rover's cameras or a helicopter scan have seen the ground, the tint is gone and the true detail shows.
- **Light blue band:** the strip the helicopter is scanning right now. **Green line:** planned route. **Grey line:** the planned route as it was before the latest scan. **Magenta line:** the rover's true track. Orange arrow: rover; cyan arrow: helicopter (in flight); blue and green discs: start and goal.

## What is simplified

- **Perfect localisation:** the nodes use Gazebo's true rover pose. An estimator comes later (EKF step).
- **Perfect sensing, as in the core library:** "seeing" copies the truth map into the belief around the rover and under a flight; no camera is simulated.
- **A flight is instant for the mission and takes time only in Gazebo:** the belief gets the whole scan when the flight is decided; the rover waits and RViz shows the scan when the helicopter has landed.
- **The helicopter starts 4 m east of the rover** instead of on the same cell, so the two models don't overlap. The mission knows it stands there: it is an obstacle for the rover from the start, as after every landing.
- **The window's camera follows a point, not the rover's body.** Gazebo's follow camera is fixed in its target's own frame, so following the rover made the view turn, pitch and roll with it: the rover seemed never to turn, and the picture lurched on bumps. The mission node spawns an invisible `view_point` model that a small plugin (`gazebo/systems/view_point.py`) keeps at the rover's position with the world's axes; the camera follows that.
- **Scoring on the true track.** Distance, route cost (metres × the true cost of the ground under the rover's centre) and hazard entries (a true hazard closer than the 1.35 m half-width, as in the benchmark) are measured on the rover's true position; the summary also gives its distance from the leg it was on (`off_line_m`).
- **The rover's body is a disc** of its half-width for hazards, as in the core library.
- **A rover that cannot hold its route** (it finds itself on ground it knew to be no-go) backs out, gives that passage up and plans another way; after five such strays the mission ends as failed.

## Checked

The two 60 m missions of step 20 (default start and goal, one per patch) were last run on 2026-11-27, before the planner and follower changes of the fix round; the runs that check the present code are the two under "Demo".

## Known issues (WSL2)

- Only one mission at a time: a second Gazebo on the same machine publishes on the same topics and the two missions mix. The launch file refuses to start while another Gazebo is running.
- RViz prints one error when it first draws a map ("indexed_8bit_image ... active samplers with a different type refer to the same texture image unit"), with the graphics card and with software drawing alike, every time. It comes from RViz's own shader for map displays; the maps are drawn correctly. Cause not looked for further.
- **Gazebo's window can crash while it starts.** Now and then the window process dies in the WSL NVIDIA graphics driver within seconds of starting (seen three times in a few dozen starts; the window started on its own did not crash in 20 starts). Started as plain `gz sim`, that took the simulation down with it. The launch file therefore runs the simulation and the window as two processes: a crashed window is opened again (up to four tries) and the mission goes on. Seen working once when the driver crash happened by itself, and once with the window killed on purpose.
- ROS does not accept Gazebo's default steering topic names (a name part that is just "0"); the rover model names them `.../steer_<wheel>_joint/cmd_pos`.
