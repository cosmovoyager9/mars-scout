# mars-scout

Active aerial scouting for a Mars helicopter + rover team, simulated on real Jezero crater terrain.
The question: if a helicopter scouts ahead of the rover, does the rover get to its goal by a cheaper route, and where should the helicopter look?

The terrain is mostly drivable: hazards cover 0.008 % of the landing-site patch, 0.8 % of the rough patch and 1.3 % of the rugged patch (1 m cells). So the experiments measure how much scouting shortens and cheapens routes on drivable ground, not whether it rescues a rover from dead ends.

Design: [`docs/DESIGN.md`](docs/DESIGN.md). Analysis plans, with their dates: [`docs/ANALYSIS_PLAN.md`](docs/ANALYSIS_PLAN.md). Results: [`docs/RESULTS.md`](docs/RESULTS.md). Data sources and licenses: [`docs/DATA.md`](docs/DATA.md). Gazebo world and robots: [`docs/GAZEBO.md`](docs/GAZEBO.md). ROS 2 nodes: [`docs/ROS.md`](docs/ROS.md).

Rover and helicopter 3D models in the Gazebo part: courtesy NASA/JPL-Caltech (downloaded by a script, not part of this repository). This project is not endorsed by NASA or JPL.

## Results

**These numbers come from the re-run of both experiments with a revised model, and they are exploratory.** The experiments were first run on 2026-11-24 and 2026-11-27; the model was then revised with those results in view (the rover got a size, routes became straight legs, sensing got line of sight) and everything was run again. After the re-run, two faults it exposed were fixed, one condition was replaced, and the helicopter and the rover were made to keep clear of each other; then everything was run once more (2026-11-28). The full account, with the results of the earlier runs, is in [`docs/RESULTS.md`](docs/RESULTS.md) and [`docs/ANALYSIS_PLAN.md`](docs/ANALYSIS_PLAN.md).

Benchmark: 50 start/goal pairs on each of three 2 km patches (the gentle landing site, a rough patch and a harder, rugged patch), three strategies (no helicopter, fly a fixed 150 m ahead, fly over the most unseen part of the route), with and without map correction: 900 missions. Numbers are the change in route cost against no helicopter, in % of the cost of the route a rover knowing the true map would drive, with 95 % confidence intervals.

- **Scouting made routes a little cheaper.** On the rough patch with map correction (the question fixed in advance): −1.23 % [−1.81, −0.51] for the fixed look-ahead and −1.98 % [−2.72, −1.41] for most unseen. About 1 % on the other two patches.
- **The two strategies cannot be told apart.** The interval of their difference includes zero on every patch. They fly over much the same ground.
- **Harder terrain did not increase the benefit.** The rugged patch has 1.7 times the hazard cells of the rough patch and shows the same small effect (−1.44 % [−2.14, −0.90] and −1.33 % [−2.04, −0.69]).
- **Map correction helps.** The orbital map cannot see metre-scale roughness, so unseen ground looks cheaper than it is; map correction adds what the robots have learned about that to all unseen ground. Without it the benefit is smaller, and four of six intervals include zero.
- **Nothing can be said about safety.** No mission failed and none put a hazard under the rover's body.
- Thirteen sensitivity runs (15 pairs each) pointed the same way in 42 of 52 comparisons, with wide intervals. One of three simulated orbital maps showed no benefit.

**Experiment 2 (designed after seeing the first results): when does scouting pay off?** With a shorter sensing radius for the rover (15 m, 10 m, 6 m) the benefit grew on the rough patch with map correction, from 1.2–2.0 % to 2.7–2.9 %, and the planned test supported "more benefit with shorter sight" for both strategies there. The landing patch showed the same trend; the rugged patch showed none. The shortest radius was planned as 5 m; it became 6 m after the 5 m runs showed that a rover of this size cannot check the ground under its next step with less than 5.66 m.

![Benefit of scouting against the rover's sensing radius](docs/figures/experiment2_radius.png)

Read the intervals with care: the 50 routes of a patch cross the same 2 km of ground and overlap, so they are not independent samples, and the confidence intervals are probably too narrow. Sensors are perfect in this simulation.

## Status

Done: terrain, traversability, belief with line-of-sight sensing, D* Lite planning with straight-leg routes, mission loop, helicopter, scouting strategies, benchmark, sensitivity runs and Experiment 2 on three patches, Gazebo world of the landing and rough patches, a driving rover and a kinematic helicopter in it, ROS 2 nodes that run a mission in Gazebo with RViz, a demo mission (`demo.launch.py`). Still to come: a Docker image and the recorded video. Future work, not planned for this version: wheel slip, position estimation with an EKF, path-following controllers.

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
python scripts/prepare_ctx_prior.py    # the orbital map of the three patches, as the rover's prior
```

### With Docker instead

The core simulation and the benchmark (no ROS, no Gazebo) in a container, with GDAL included:

```bash
docker build -t mars-scout .
mkdir -p data results
RUN="docker run --rm --user $(id -u):$(id -g) -v $PWD/data:/app/data -v $PWD/results:/app/results mars-scout"
$RUN pytest                                                   # the tests; they need no terrain data
$RUN bash scripts/fetch_all.sh                                # all terrain data, once (about 600 MB of downloads)
$RUN python scripts/run_benchmark.py --name smoke --pairs 3   # quick check; any command from "Run" works the same way
```

## Run

```bash
python scripts/run_mission.py --patch landing   # one mission, picture in results/
python scripts/run_mission.py --patch rough --strategy most_unseen --map-correction corrected
python scripts/run_benchmark.py --name main     # 50 pairs x 3 patches x 3 strategies, with and without map correction
python scripts/summarize_benchmark.py --name main   # paired differences with confidence intervals, all metrics
scripts/run_sensitivity.sh                          # one-setting-changed variants, rough patch, 15 pairs each
scripts/run_experiment2.sh                          # sensing radius 10 m and 6 m
python scripts/analyze_experiment2.py               # benefit against sensing radius
python scripts/plot_benchmark.py                    # figures in docs/figures/benchmark_*.png
python scripts/diagnose_strategies.py --name main   # why the two strategies fly much the same
python scripts/patch_stats.py                   # slope and hazard statistics per patch, hazard maps
bash scripts/make_hillshades.sh                 # shaded-relief pictures of the patches (needs GDAL)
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
| `gazebo/` | Template of the Gazebo world file; our Gazebo plugins (rover differential, view point for the follow camera) |
| `ros_ws/src/marsscout_ros/` | ROS 2 package: mission, rover driver and helicopter pilot nodes, launch file, RViz layout |
| `docs/` | Design, results, data notes, figures |

## License

The code and documentation in this repository are under the MIT License (see [`LICENSE`](LICENSE)), © 2026 Nihareeka Kumar.

Not covered and not included: NASA/JPL-Caltech's rover and helicopter 3D models (downloaded by `scripts/fetch_models.sh` from NASA/JPL's own repository; credit and terms in [`docs/DATA.md`](docs/DATA.md)) and the terrain data (same file).
