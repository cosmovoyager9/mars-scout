# Design: Active Aerial Scouting for a Mars Helicopter–Rover Team

## Question
A helicopter with limited battery must land on safe ground after every flight. **Where should it scout so the rover reaches its goal faster and with fewer risky events?** What the benchmark actually showed, including where the answer is "it makes little difference", is in `RESULTS.md`.

## Scenario (simulation only)
A rover drives from a start to a goal on a 1.9 × 2.0 km patch of Jezero crater (real HiRISE DEM, 1 m cells; see `DATA.md`). A helicopter flies short scouting flights ahead of it, scans the ground, and lands on a safe cell each time. Scouting strategies are compared on the same 50 start/goal pairs per patch, on two patches: the gentle landing site and a rough patch.

## Truth vs. belief
- **Truth:** the DEM. Only the simulator sees it.
- **Belief:** what the team thinks the terrain is, and which cells it has checked up close. The rover always plans on the belief.
- **Sensing.** The rover's mast camera, 2 m above the ground (NASA: Mastcam-Z is mounted at 2 m), sees the heights of the cells within its radius (15 m, our assumption) that are in line of sight: ground behind a crest or at the foot of a drop stays unseen. A helicopter scan looks down and sees its whole strip, far ahead. A cell's cost and hazard become known once its own height and all heights within two cells of it have been seen, because slope, roughness and step are computed from those; they are then taken from the truth directly (recomputing them from stitched truth/prior heights would put a fake cliff at the seam). Scouting can only help because belief ≠ truth.
- **Ground the rover could not check.** Cells within the sensing radius whose cost stays unknown because something hid them keep the orbital estimate for planning, like ground out of range. But the rover never puts its body on ground whose cost and hazard are not known, whether it was hidden or part of its two-cell surroundings lies out of range: if its next step would, the cells are blocked until they are known, and it plans again. This is our assumption, and it can favour scouting, since a scan from above removes hidden ground. It also sets a least sensing radius: the cells under the body after a step lie up to 2.83 m away (two cells diagonally) and judging them needs heights two more cells out, so under 5.66 m the rover cannot check any diagonal step and does not get away from its start (Experiment 2 therefore stops at 6 m). On these patches little is hidden: from a 2 m mast 96–100 % of the cells within 15 m are visible on average. Two sensitivity variants show what the assumption does: line of sight switched off, and hidden ground priced at 3.0 for planning (Perseverance's navigation software is described as giving ground it has not imaged a finite cost above that of flat ground: Abcouwer et al. 2020, arXiv:2011.06022; they give no value).

### The prior (initial belief)
The prior is an orbital height map passed through the same traversability function as the truth.

- **Main prior: the real CTX DEM** of the patch (20 m cells), shifted by its mean offset to HiRISE (a uniform shift changes no slope) and interpolated to the 1 m grid. It is the map a real mission would have. It is not fully independent of the truth: the HiRISE mosaic was tied to the CTX one.
- **Robustness check: a simulated prior.** True heights averaged over 20 m blocks and smoothed over about 100 m (CTX's real resolution, Kirk et al. 2020), plus smooth, spatially correlated height error and a small independent error per 20 m block. All noise is at the prior's own resolution: noise per 1 m cell would be read as roughness that orbital data cannot see. The smooth error's size and width are measured per patch from real CTX minus smoothed HiRISE (`scripts/ctx_error.py`: 1.91 m over 73 m on the landing patch, 2.64 m over 74 m on the rough patch, 4.32 m over 75 m on the rugged patch); the per-block error (0.02 m) is our assumption. Unlike CTX it can be redrawn with a new seed.
- Either way the prior cannot see metre-scale roughness, so it believes the ground is cheaper to drive than it is.
- **No uncertainty estimate.** A cell is either checked up close or known from the orbital map only. An earlier version gave unseen cells an uncertainty that rose with the orbital map's slope; it did not track where the orbital map is wrong (`RESULTS.md`) and was dropped. A real error model for the orbital map is future work.

Fairness: the prior never depends on start, goal or routes, and every strategy gets the identical prior. Its error rates are measured, not assumed (`scripts/prior_stats.py`).

Truth against the CTX prior on the rough patch (the same picture for the other patches: [landing_prior_vs_truth.png](figures/landing_prior_vs_truth.png), [rugged_prior_vs_truth.png](figures/rugged_prior_vs_truth.png)). The prior keeps the large slopes and loses almost all the small hazards:

![Rough patch: truth and CTX prior](figures/rough_prior_vs_truth.png)

## Traversability
Per cell: slope, roughness (RMS deviation from the local 3 × 3 mean), and step (largest height jump to a neighbour that the slope just before and just after it doesn't explain, so a ledge or a rock reads at its full height and an even slope at 0). A cell is a hazard if any exceeds its limit: slope 30° and step 0.40 m (NASA's Perseverance rover page: drivers' tilt limit, climbable rock height); roughness 0.20 m. The roughness limit is our choice, set by what the height map can resolve: the HiRISE team gives its DTMs a "vertical precision in the tens of centimeters" (uahirise.org/dtm/about.php; no figure is published for this mosaic), so smaller bumps may be map noise. Sensitivity runs use 0.10 m (the first run's limit) and 0.05 m (below the map's stated precision). Cost = 1 + slope/30° + roughness/0.20 m, infinite on hazards.

Hazard cells on the rough patch (`scripts/patch_stats.py`; the landing patch, [landing_hazards.png](figures/landing_hazards.png), is almost empty; the rugged patch: [rugged_hazards.png](figures/rugged_hazards.png)):

![Rough patch: hazard cells](figures/rough_hazards.png)

**The rover is not a point.** The planner's cost map inflates the hazards in two zones, as is usual for robot cost maps: ground closer than 1.35 m to a hazard is no-go (half of the rover's 2.7 m width, NASA), and from there out to 1.9 m (the reach of its front corners when it turns, measured on NASA's 3D model) an extra cost falls evenly from 1 to 0 (the 1 is our assumption). Both zones are pushed out by a further 0.40 m safety margin, because a rover does not hold its line exactly: in recorded Gazebo runs at ten times real speed it was up to 0.37 m from the leg it was driving, and up to 0.87 m from a new leg right after a change of plan (`ROS.md`). The margin is a choice, not a bound on that error. Hazards the belief learns of later are inflated as they are found.

## Planning
**D\* Lite** (Koenig & Likhachev, 2002) on the belief's cost map, 8-connected; a move costs its length (1 or √2 cells) times the mean cost of the two cells. It keeps every cell's cost-to-goal between plans: it searches from the goal towards the rover, and when sensing changes some cells it repairs only the values those cells affect, so the rover can replan at every step. Its routes cost the same as those of a plain A* search (a test checks this); A* itself is used once per start/goal pair, for the reference route on the true map.

**Straight legs.** A grid route can only turn in steps of 45°, so it zigzags where a rover would drive straight. The rover therefore aims at the furthest cell of its route, up to 30 m ahead (our assumption), that it can reach in a straight line crossing no no-go cell and costing no more than the route up to there, drives 1 m towards it and plans again. Route cost is priced exactly along such lines: for every cell crossed, the length inside it times its cost.

**Map correction.** The orbital map cannot see metre-scale roughness, so it believes the ground is cheaper than it is, and a planner that takes it at its word prefers ground nobody has looked at over ground it knows. With map correction the mean of (true cost − orbital cost) over the drivable cells checked so far is added to every unseen cell. The estimate is renewed after every flight and every 50 m of driving (our assumption); the planner then starts afresh, because every unseen cell changed. The benchmark runs every mission with and without it. It was added after two hand-picked demo routes had shown scouting making things worse without it, before any benchmark run.

If no route is left on the belief, the rover stops instead of driving into a hazard it knows of. If a hazard turns up so close that the rover's own place becomes no-go, it backs out along its track.

## Helicopter
Kinematic: a flight is a chain of straight legs at constant speed plus a fixed take-off and landing time. The battery is counted in seconds of flight (90 s when full) and a flight may cover at most 300 m; both are NASA's design figures for Ingenuity. The battery refills while the rover drives, one full charge per 200 rover steps, standing in for "one flight per Martian day". Speed (5 m/s), take-off and landing time (20 s) and the recharge rate are our assumptions.

**Landing.** A pad is a cell where all ground within 2 m has slope ≤ 10° and step ≤ 0.13 m (Ingenuity's leg clearance; slope and radius are our assumptions) and is not a rover hazard. The helicopter may only land on pads already seen up close, by the rover or by its own scans on this or an earlier flight, never on ground known only from the orbital prior.

**The two robots keep clear of each other.** The helicopter does not land closer than 2.35 m to any cell of the rover's planned route, the rover's own place and the goal included: the rover's no-go distance (1.75 m) plus the helicopter's radius (0.6 m; NASA's Ingenuity press kit: "two 4-foot-long (1.2-meter-long) counter-rotating rotors"). Where it stands, its cell counts as a hazard for the rover, with the same inflation as any other, so a later route goes around it. Before its first flight it stands on the rover's start cell in the core library and is no obstacle there (in Gazebo it starts 4 m beside the rover and is one).

**Scanning.** In flight the downward camera reveals a strip of ground along the flight path, 10 m to each side (our assumption). Revealed cells take the truth's values and uncertainty 0, exactly as with the rover's cameras.

## Mission loop
```
until the rover reaches the goal or the step limit:
    rover senses nearby cells in line of sight   -> belief update
    (its own place found to be no-go: back out along its track)
    replan on the updated belief (D* Lite)
    if the helicopter's battery is full and a target is in reach:
        fly to the target, scan, land on a known pad   -> belief update
        (the scan shows its own place to be no-go: back out along its track)
        replan again
    unchecked ground under its next step: block it, replan
    rover drives 1 m straight towards the furthest reachable point of its route;
    a true hazard under its body is a risk event
```
One simulation step = 1 m of driving.

## Core library (`src/marsscout/`, pure Python, never imports ROS)
| Module | Responsibility |
|---|---|
| `terrain` | DEM loading and resampling; synthetic test terrain |
| `traversability` | Slope, roughness, step → cost and hazard maps |
| `belief` | Priors (real CTX, simulated), uncertainty, revealing true terrain, prior error rates |
| `planners` | A* and D* Lite on the cost map (compiled with numba); cost of a path |
| `sim` | `Mission` (sense, replan, scout: one step at a time) and the grid mission loop built on it; results |
| `plotting` | Top-down mission picture |
| `helicopter` | Battery, flight range and time, safe landing pads, scans along a flight |
| `scouting` | Flight targets for each strategy, landing choice, catch-up flights |
| `benchmark` | Start/goal pairs drawn by fixed rules; a fresh belief per mission |
| `metrics` | Per-mission metrics; paired bootstrap interval |
| `drive` | Wheel steering angles and speeds for a commanded forward speed and turn rate; pure-pursuit route follower |
| `heightmap` | Terrain as a 16-bit heightmap image and the east-north-up world frame of the Gazebo world (`GAZEBO.md`) |
| *planned:* `estimation`, `control` | EKF with wheel slip; pure pursuit vs. MPC |

The ROS 2 + Gazebo layer (`ROS.md`) imports this library and never re-implements it: its mission node calls the same `Mission` as the benchmark.

## Scouting strategies
- **none:** the rover relies on its own cameras.
- **fixed_lookahead:** fly to the point 150 m ahead of the rover on its plan (our assumption).
- **most_unseen:** fly to the plan point whose flight passes over the most unseen cells of the plan.

Rules shared by both, so that only the choice of target differs:
- The helicopter flies whenever its battery is full. A flight is a straight leg to the target, scanning underneath, then a leg to the nearest known pad.
- A target is accepted only if a pad known before take-off is within reach afterwards; pads found by the scan can only shorten the landing leg.
- A flight must pass over some unseen part of the plan. If no such target is in reach, the helicopter hops to a known pad nearer the unseen part of the plan, so the rover cannot leave it behind.
- After a flight the rover replans at once.

## Benchmark
Every strategy runs, with and without map correction, on the same 50 start/goal pairs per patch (15 for sensitivity runs), drawn once with a fixed seed by rules fixed in advance (both ends at least 5 m from any true hazard, 1–1.5 km apart, connected by a hazard-free route on the true map, and outside the possible artefact strip on the rough patch) and kept in `configs/pairs/`, so that every later run uses the same ones. `scripts/run_benchmark.py` runs the missions one at a time, writes one CSV row and the driven route per mission, and skips missions already done when restarted.

## Metrics
Scored on the truth for every mission (`metrics.py`), definitions fixed before any benchmark run:
- **Wasted cost** (leading metric): cost of the driven route divided by the cost of the reference route between the same two points, minus 1. Both are priced on the true terrain cost alone, without the planner's soft zone. The reference route is what a rover knowing the true map would drive, planned and straightened by the same rules. **Wasted length**: the same for metres.
- **Risk exposure:** metres driven on ground above two-thirds of a hazard limit (slope, roughness or step) that is not a hazard.
- **Hazard entries:** steps that end with a true hazard closer than 1.35 m to the rover's centre, i.e. under a disc of its half-width. The disc is smaller than the rover: its corners reach 1.9 m.
- **Mission failure:** the rover did not reach the goal. Reported separately.
- Also recorded: flights and metres flown, steps, replans, whether the route entered an excluded area.

Strategies are compared on the same start/goal pairs: the mean paired difference in route cost, as a percentage of the reference route's cost, with a 95 % bootstrap confidence interval (`scripts/summarize_benchmark.py`, figures by `scripts/plot_benchmark.py`).

**Sensitivity runs** change one setting at a time (`configs/sensitivity.yaml`: roughness limit, landing slope, pad radius, scan width, line of sight, the price of hidden ground, simulated prior with three seeds, its block noise) on the rough patch and the first 15 pairs (`scripts/run_sensitivity.sh`). The pairs are always drawn with the baseline settings. They are reported separately from the main benchmark.

## Simplifications

Deliberate, and to be kept in mind when reading the results:

- **Perfect sensing.** What the rover or a scan sees becomes exactly the truth. A real helicopter would build its terrain map from stereo images, with height errors.
- **Driving cost ignores direction.** A cell costs the same uphill, downhill and across the slope.
- **A flight takes no rover time and costs nothing.** The benefit of scouting is measured in route cost only; flight time and energy are limits on the helicopter, not part of the score.
- **Kinematic helicopter**, with its battery counted in seconds of flight and refilled per metre the rover drives (standing in for one flight per Martian day). It lands only on ground already seen up close, so every landing is safe by construction.
- **Mission time in simulation steps** (metres driven), not sols.
- **Assumed numbers:** roughness limit, sensing radius 15 m, helicopter speed, landing slope, pad radius and scan width, soft-zone cost, safety margin, shortcut reach, the 50 m between map corrections. Each is marked in `configs/default.yaml`; the roughness limit, the helicopter numbers and the sensing radius are varied in the sensitivity runs and in Experiment 2.
- **The statistics treat the 50 routes of a patch as independent.** They cross the same 2 km of ground and overlap, so the confidence intervals are probably too narrow.
- **Hazards come from slope, roughness and step limits on a 1 m map**, not from wheel–soil physics. Rocks smaller than a cell don't exist.
- **The rover's body is a disc** of its half-width (1.35 m) for hazards; its length, its heading and the 1.9 m reach of its corners are not modelled in the core library.
- **Data:** the truth (HiRISE) and the orbital map (CTX) are not fully independent; the CTX map was shifted by its mean offset to HiRISE per patch, and a small tilt or local offset may remain; a strip of possible DTM artefacts on the rough patch is excluded for starts and goals only.
