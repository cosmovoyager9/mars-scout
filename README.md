# mars-scout

Active aerial scouting for a Mars helicopter + rover team, simulated on real Jezero crater terrain.
The question: if a helicopter scouts ahead of the rover, does the rover get to its goal by a cheaper route, and where should the helicopter look?

The terrain used is mostly benign for a rover: hazards cover 0.02 % of the landing-site patch and 0.9 % of the rough patch (1 m cells). So the experiments measure how much scouting shortens and cheapens routes on drivable ground, not whether it rescues a rover from dead ends. A harder third patch is planned for the re-run (`docs/ANALYSIS_PLAN.md`, section 7); it is prepared (`docs/DATA.md`) but has not been run yet.

Design: [`docs/DESIGN.md`](docs/DESIGN.md). Analysis plans, with their dates: [`docs/ANALYSIS_PLAN.md`](docs/ANALYSIS_PLAN.md). Results: [`docs/RESULTS.md`](docs/RESULTS.md). Data sources and licenses: [`docs/DATA.md`](docs/DATA.md). Gazebo world and robots: [`docs/GAZEBO.md`](docs/GAZEBO.md). ROS 2 nodes: [`docs/ROS.md`](docs/ROS.md).

Rover and helicopter 3D models in the Gazebo part: courtesy NASA/JPL-Caltech (downloaded by a script, not part of this repository). This project is not endorsed by NASA or JPL.

## Results: first run, with the model as it was then

**The numbers in this section and in `docs/RESULTS.md` come from the first run of both experiments (2026-11-24 and 2026-11-27). The model has been revised since (2026-11-27: the rover has a size, routes are straight legs, sensing has line of sight; full list in `docs/ANALYSIS_PLAN.md`, section 7). The re-run with the revised model has not been made yet; it will be exploratory, because the model was revised after these results were seen.**

Benchmark: 50 start/goal pairs on each of two 2 km patches (the gentle landing site and a rough patch), three strategies (no helicopter, fly a fixed 150 m ahead, fly where the route was most "uncertain"), 600 missions.

- **The benefit of scouting was small.** On the rough patch it made routes 0.6–0.7 % cheaper (of the reference route's cost), and for one of the two strategies the 95 % confidence interval included zero.
- **A benefit showed only with map correction.** The orbital map cannot see metre-scale roughness, so unseen ground looks cheaper than it is; map correction adds what the robots have learned about that to all unseen ground. Without it scouting showed no benefit.
- **The second strategy did not beat the simple fixed look-ahead.** Its uncertainty estimate did not track where the orbital map is wrong (rank correlation with the map's cost error −0.21), so it flew over the longest unseen stretch of the route instead; it is now named for that (`most_unseen`). A real error model for the orbital map is future work.
- **Nothing could be said about safety.** No mission failed or put the rover's centre on a hazard. The rover was a point in that run; scored with its real width, a route of that run had a hazard under the body 8 times.
- Twelve sensitivity runs (15 pairs each) mostly pointed the same way, with wide intervals.

**Experiment 2 (designed after seeing the results above): when does scouting pay off?** Shortening the rover's own sensing radius from 15 m to 10 m and 5 m about doubled the benefit with map correction, from 0.6–0.7 % to 1.4–1.5 % on the rough patch. The test fixed in advance supported "more benefit with shorter sight" for one of the two strategies.

![Benefit of scouting against the rover's sensing radius, first run](docs/figures/experiment2_radius.png)

Read the intervals with care: the 50 routes of a patch cross the same 2 km of ground and overlap, so they are not independent samples, and the confidence intervals are probably too narrow. Sensors are perfect in this simulation.

## Status

Done: terrain, traversability, belief with line-of-sight sensing, D* Lite planning with straight-leg routes, mission loop, helicopter, scouting strategies, benchmark, sensitivity runs and Experiment 2 (first run), Gazebo world of both terrain patches, a driving rover and a kinematic helicopter in it, ROS 2 nodes that run a mission in Gazebo with RViz, a demo mission (`demo.launch.py`). Still to come: the re-run with the revised model, the recorded video, wheel slip with an EKF, path-following controllers.

## Setup

```bash
python -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
pytest
```

Terrain data (needs GDAL; ~170 MB per patch, see `docs/DATA.md`):

```bash
bash scripts/fetch_dem.sh                                                                  # landing patch
python scripts/prepare_dem.py data/raw/jezero_landing_2km.tif data/processed/jezero_landing.npz
bash scripts/fetch_dem.sh data/raw/jezero_rough_2km.tif 4581325 1096525 4583325 1094525    # rough patch
python scripts/prepare_dem.py data/raw/jezero_rough_2km.tif data/processed/jezero_rough.npz
bash scripts/fetch_dem.sh data/raw/jezero_rugged_2km.tif 4579325 1097525 4581325 1095525   # rugged patch
python scripts/prepare_dem.py data/raw/jezero_rugged_2km.tif data/processed/jezero_rugged.npz
bash scripts/fetch_ctx.sh              # CTX DEM, 90 MB
python scripts/prepare_ctx_prior.py    # the orbital map of both patches, as the rover's prior
```

## Run

```bash
python scripts/run_mission.py --patch landing   # one mission, picture in results/
python scripts/run_mission.py --patch rough --strategy most_unseen --map-correction corrected
python scripts/run_benchmark.py --name main     # 50 pairs x 2 patches x 3 strategies, with and without map correction
python scripts/summarize_benchmark.py --name main   # paired differences with confidence intervals, all metrics
scripts/run_sensitivity.sh                          # one-setting-changed variants, rough patch, 15 pairs each
scripts/run_experiment2.sh                          # sensing radius 10 m and 5 m
python scripts/analyze_experiment2.py               # benefit against sensing radius
python scripts/plot_benchmark.py                    # figures in docs/figures/benchmark_*.png
python scripts/diagnose_strategies.py --name main   # why the two strategies fly much the same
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
python scripts/check_rover.py --tilt                   # at what tilt it slides or tips
python scripts/check_helicopter.py
python scripts/spawn_robots.py --patch landing         # put both into a running world
```

A mission in Gazebo with ROS 2 (see `docs/ROS.md`; run without `.venv` activated):

```bash
cd ros_ws && colcon build --symlink-install && cd ..
source ros_ws/install/setup.bash
ros2 launch marsscout_ros mission.launch.py speed:=0.5   # 60 m drive with one scouting flight; 0.5 m/s is 12x the real rover
ros2 launch marsscout_ros demo.launch.py                 # the demo: 173 m on the rough patch, route chosen to illustrate a case
                                                         # where scouting changes the route; rover at 10x real speed
python scripts/find_demo_route.py                        # how that route was found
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
