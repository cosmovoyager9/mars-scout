# mars-scout

Active aerial scouting for a Mars helicopter + rover team, simulated on real Jezero crater terrain.
The question: if a helicopter scouts ahead of the rover, does the rover get to its goal by a cheaper route, and where should the helicopter look?

Design: [`docs/DESIGN.md`](docs/DESIGN.md). Results: [`docs/RESULTS.md`](docs/RESULTS.md). Data sources and licenses: [`docs/DATA.md`](docs/DATA.md). Gazebo world and robots: [`docs/GAZEBO.md`](docs/GAZEBO.md). ROS 2 nodes: [`docs/ROS.md`](docs/ROS.md).

Rover and helicopter 3D models in the Gazebo part: courtesy NASA/JPL-Caltech (downloaded by a script, not part of this repository). This project is not endorsed by NASA or JPL.

## What I found so far

Benchmark: 50 start/goal pairs on each of two 2 km patches (the gentle landing site and a rough patch), three strategies (no helicopter, fly a fixed 150 m ahead, fly where the route is most uncertain), 600 missions.

- **The benefit of scouting is small.** On the rough patch it made routes 0.6–0.7 % cheaper (of the best possible route's cost), and for one of the two strategies the 95 % confidence interval includes zero.
- **A benefit shows only if the planner is corrected for the orbital map's optimism.** The orbital map cannot see metre-scale roughness, so unseen ground looks cheaper than it is. With a planner that does not correct for this, scouting showed no benefit: as run, routes were 0.6–0.7 % *costlier* on both patches, but that extra cost disappears (−0.4 to +0.2 %, mostly indistinguishable from zero) in a check made after the results, so I claim "no benefit", not "harm".
- **The uncertainty-driven strategy did not beat the simple fixed look-ahead.** The data cannot tell them apart.
- **Nothing can be said about safety.** No mission failed or entered a hazard, with or without the helicopter, because the rover's own cameras always saw hazards in time.
- Twelve sensitivity runs (15 pairs each) mostly point the same way, with wide intervals.

**Experiment 2 (designed after seeing the results above): when does scouting pay off?** I shortened the rover's own sensing radius from 15 m to 10 m and 5 m, with everything else unchanged (1,200 more missions). With the corrected planner the benefit of scouting about doubles, from 0.6–0.7 % at 15 m to 1.4–1.5 % at 5 m on the rough patch. The test fixed in advance (5 m against 15 m, pair by pair) supports "more benefit with shorter sight" for the uncertainty-driven strategy; for the fixed look-ahead the estimate is the same size but its interval just includes zero. Still no mission failed or entered a hazard.

![Benefit of scouting against the rover's sensing radius](docs/figures/experiment2_radius.png)

The check made after the results: the simulated rover moves between neighbouring grid cells, so its routes are staircases, a few percent longer than smooth routes. I re-scored every route with the staircase straightened out. The small benefit with the corrected planner stays the same (−0.5 to −0.7 %), and the two strategies still cannot be told apart. This check was not part of the plan written before the benchmark.

Sensors are perfect in this simulation, and the rover was never blocked on these routes; both limit what scouting can show. Details and all tables are in `docs/RESULTS.md`.

## Status

Done: terrain, traversability, belief, A* and D* Lite planners, mission loop with replanning, helicopter, scouting strategies, benchmark and sensitivity runs, Gazebo world of both terrain patches, a driving rover and a kinematic helicopter in it, ROS 2 nodes that run a mission in Gazebo with RViz, a demo mission (`demo.launch.py`). Still to come: the recorded video, wheel slip with an EKF, path-following controllers.

## Setup

```bash
python -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
pytest
```

Terrain data (needs GDAL; ~170 MB per patch, see `docs/DATA.md`):

```bash
bash scripts/fetch_dem.sh
python scripts/prepare_dem.py data/raw/jezero_landing_2km.tif data/processed/jezero_landing.npz
bash scripts/fetch_ctx.sh              # CTX DEM, 90 MB
python scripts/prepare_ctx_prior.py    # the rover's prior for both patches (needs the rough patch too, see docs/DATA.md)
```

## Run

```bash
python scripts/run_mission.py --patch landing   # one mission, picture in results/
python scripts/run_mission.py --patch rough --strategy uncertainty_driven   # with helicopter scouting
python scripts/run_benchmark.py --name main     # all pairs x strategies x planners, one at a time (about 40 minutes)
python scripts/summarize_benchmark.py --name main   # paired differences with confidence intervals, all metrics
scripts/run_sensitivity.sh                          # 12 one-setting-changed variants, rough patch, 15 pairs each
python scripts/plot_benchmark.py                    # figures in docs/figures/benchmark_*.png
python scripts/patch_stats.py                   # slope and hazard statistics per patch, hazard maps
bash scripts/make_hillshades.sh                 # shaded-relief pictures of both patches (needs GDAL)
python scripts/prior_stats.py                   # how wrong the prior is (real CTX and simulated)
python scripts/ctx_error.py                     # how wrong the real CTX DEM is (needs fetch_ctx.sh)
```

Gazebo (needs ROS 2 Jazzy with Gazebo Harmonic, see `docs/GAZEBO.md`):

```bash
python scripts/make_gazebo_world.py --patch landing    # heightmap + world file in data/gazebo/
gz sim data/gazebo/jezero_landing.sdf                  # open it
python scripts/check_gazebo_world.py --patch landing   # compare Gazebo's ground with the DEM
bash scripts/fetch_models.sh                           # NASA/JPL's rover and helicopter models (47 MB)
python scripts/make_rover_model.py                     # rover with our physics, in data/models/rover/
python scripts/make_helicopter_model.py                # kinematic helicopter, in data/models/helicopter/
python scripts/check_rover.py                          # stand, flex and drive tests (--patch landing|rough for terrain)
python scripts/check_helicopter.py
python scripts/spawn_robots.py --patch landing         # put both into a running world
```

A mission in Gazebo with ROS 2 (see `docs/ROS.md`; run without `.venv` activated):

```bash
cd ros_ws && colcon build --symlink-install && cd ..
source ros_ws/install/setup.bash
ros2 launch marsscout_ros mission.launch.py speed:=0.5   # 60 m drive with one scouting flight; 0.5 m/s is 12x the real rover
ros2 launch marsscout_ros demo.launch.py                 # the demo: 171 m on the rough patch, route chosen to illustrate a case
                                                         # where scouting changes the route; rover at 10x real speed
```

## Layout

| Folder | Contents |
|---|---|
| `src/marsscout/` | Core library: pure Python, no ROS |
| `tests/` | pytest tests |
| `configs/` | YAML settings (limits, prior, mission, helicopter, benchmark, sensitivity variants, Gazebo robot physics) |
| `scripts/` | Data preparation, statistics, mission and benchmark runs, plots, Gazebo world |
| `gazebo/` | Template of the Gazebo world file; our Gazebo plugin (rover differential) |
| `ros_ws/src/marsscout_ros/` | ROS 2 package: mission, rover driver and helicopter pilot nodes, launch file, RViz layout |
| `docs/` | Design, results, data notes, figures |

## License

The code and documentation in this repository are under the MIT License (see [`LICENSE`](LICENSE)), © 2026 Nihareeka Kumar.

Not covered and not included: NASA/JPL-Caltech's rover and helicopter 3D models (downloaded by `scripts/fetch_models.sh` from NASA/JPL's own repository; credit and terms in [`docs/DATA.md`](docs/DATA.md)) and the terrain data (same file).
