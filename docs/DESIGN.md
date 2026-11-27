# Design: Active Aerial Scouting for a Mars Helicopter–Rover Team

## Question
A helicopter with limited battery must land on safe ground after every flight. **Where should it scout so the rover reaches its goal faster and with fewer risky events?** What the benchmark actually showed, including where the answer is "it makes little difference", is in `RESULTS.md`.

## Scenario (simulation only)
A rover drives from a start to a goal on a 1.9 × 2.0 km patch of Jezero crater (real HiRISE DEM, 1 m cells; see `DATA.md`). A helicopter flies short scouting flights ahead of it, scans the ground, and lands on a safe cell each time. Scouting strategies are compared on the same 50 start/goal pairs per patch, on two patches: the gentle landing site and a rough patch.

## Truth vs. belief
- **Truth:** the DEM. Only the simulator sees it.
- **Belief:** what the team thinks the terrain is, with an uncertainty per cell (0 = seen up close, 1 = no information). The rover always plans on the belief.
- The rover's cameras replace belief with truth within a small radius; helicopter scans do the same over a wider footprint far ahead. Seen cells take the truth's cost and hazard directly (recomputing them from stitched truth/prior heights would put a fake cliff at the seam). Scouting can only help because belief ≠ truth.

### The prior (initial belief)
The prior is an orbital height map passed through the same traversability function as the truth.

- **Main prior: the real CTX DEM** of the patch (20 m cells), shifted by its mean offset to HiRISE (a uniform shift changes no slope) and interpolated to the 1 m grid. It is the map a real mission would have. It is not fully independent of the truth: the HiRISE mosaic was tied to the CTX one.
- **Robustness check: a simulated prior.** True heights averaged over 20 m blocks and smoothed over about 100 m (CTX's real resolution, Kirk et al. 2020), plus smooth, spatially correlated height error and a small independent error per 20 m block. All noise is at the prior's own resolution: noise per 1 m cell would be read as roughness that orbital data cannot see. The smooth error's size and width are measured per patch from real CTX minus smoothed HiRISE (`scripts/ctx_error.py`: 1.91 m over 73 m on the landing patch, 2.64 m over 74 m on the rough patch); the per-block error (0.02 m) is our assumption. Unlike CTX it can be redrawn with a new seed.
- Either way the prior cannot see metre-scale roughness, so it believes the ground is cheaper to drive than it is.
- **Uncertainty:** `terrain_aware` (default: 0.5 on flat prior ground, rising to 1 at the slope limit) or `uniform` (1 everywhere). `terrain_aware` gives the uncertainty-driven strategy a head start; both are compared.

Fairness: the prior never depends on start, goal or routes, and every strategy gets the identical prior. Its error rates are measured, not assumed (`scripts/prior_stats.py`).

Truth against the CTX prior on the rough patch (the same picture for the landing patch: [landing_prior_vs_truth.png](figures/landing_prior_vs_truth.png)). The prior keeps the large slopes and loses almost all the small hazards:

![Rough patch: truth and CTX prior](figures/rough_prior_vs_truth.png)

## Traversability
Per cell: slope, roughness (RMS deviation from the local 3 × 3 mean), and step (largest jump to a neighbour that the local 3 × 3 plane doesn't explain). A cell is a hazard if any exceeds its limit: slope 30° and step 0.40 m (NASA's Perseverance rover page: drivers' tilt limit, climbable rock height); roughness 0.10 m (our assumption, with 0.05 and 0.20 as sensitivity runs). Cost = 1 + slope/30° + roughness/0.10 m, infinite on hazards.

Hazard cells on the rough patch (`scripts/patch_stats.py`; the landing patch, [landing_hazards.png](figures/landing_hazards.png), is almost empty):

![Rough patch: hazard cells](figures/rough_hazards.png)

## Planning
A* on the belief's cost map, 8-connected; a move costs its length (1 or √2 cells) times the mean cost of the two cells. The octile-distance heuristic never overestimates because every cell costs at least 1, so A* finds the cheapest path on the belief. On the full 1 m grid one 1.4 km plan takes 1–2 s.

**D\* Lite** (Koenig & Likhachev, 2002; the default) gives the same cheapest paths but keeps every cell's cost-to-goal between plans. It searches from the goal towards the rover, and when sensing changes some cells it repairs only the values those cells affect. A replan then takes milliseconds instead of a new full search.

**Replanning.** By default the rover replans after every sensing update; with D* Lite that costs milliseconds. `replan_cost_rise` can instead make it replan only when its remaining route is blocked or has become costlier than believed at planning time by more than that amount (1 = one metre of flat, smooth ground); A* needs this to stay usable. If no route is left, the rover stops instead of driving into a hazard it knows about.

**Cost of unseen ground.** Two options, both reported in the benchmark. `prior`: unseen cells keep the prior's cost. `bias_corrected`: the mean of (true cost − prior cost) over the drivable cells seen so far is added to every unseen cell, so that seen and unseen ground are compared fairly; without it the optimistic prior makes unseen ground look cheaper than anything the robots have looked at. This option was added after two demo routes showed scouting making routes costlier with the plain prior, before the benchmark was run. The correction is re-applied whenever it drifts by more than 0.01, and uses only what the robots observed.

## Helicopter
Kinematic: a flight is a chain of straight legs at constant speed plus a fixed take-off and landing time. The battery is counted in seconds of flight (90 s when full) and a flight may cover at most 300 m; both are NASA's design figures for Ingenuity. The battery refills while the rover drives, one full charge per 200 rover steps, standing in for "one flight per Martian day". Speed (5 m/s), take-off and landing time (20 s) and the recharge rate are our assumptions.

**Landing.** A pad is a cell where all ground within 2 m has slope ≤ 10° and step ≤ 0.13 m (Ingenuity's leg clearance; slope and radius are our assumptions) and is not a rover hazard. The helicopter may only land on pads already seen up close, by the rover or by its own scans on this or an earlier flight, never on ground known only from the orbital prior.

**Scanning.** In flight the downward camera reveals a strip of ground along the flight path, 10 m to each side (our assumption). Revealed cells take the truth's values and uncertainty 0, exactly as with the rover's cameras.

## Mission loop
```
until the rover reaches the goal or the step limit:
    rover senses nearby cells            -> belief update
    replan on the updated belief (D* Lite or A*)
    if the helicopter's battery is full and a target is in reach:
        fly to the target, scan, land on a known pad   -> belief update
        replan again
    rover moves one cell; entering a true hazard is a risk event
```
One simulation step = one cell move.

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
- **uncertainty_driven:** fly to the plan point whose flight passes over the most uncertain part of the plan.

Rules shared by both, so that only the choice of target differs:
- The helicopter flies whenever its battery is full. A flight is a straight leg to the target, scanning underneath, then a leg to the nearest known pad.
- A target is accepted only if a pad known before take-off is within reach afterwards; pads found by the scan can only shorten the landing leg.
- A flight must pass over some unseen part of the plan. If no such target is in reach, the helicopter hops to a known pad nearer the unseen part of the plan, so the rover cannot leave it behind.
- After a flight the rover replans at once.

## Benchmark
Every strategy and both planning options run on the same 50 start/goal pairs per patch (15 for sensitivity runs), drawn with a fixed seed by rules fixed in advance: both ends at least 5 m from any true hazard, 1–1.5 km apart, connected by a hazard-free route on the true map, and outside the possible artefact strip on the rough patch. `scripts/run_benchmark.py` runs the missions one at a time, writes one CSV row and the driven route per mission, and skips missions already done when restarted.

## Metrics
Scored on the truth for every mission (`metrics.py`), definitions fixed before any benchmark run:
- **Wasted cost** (leading metric): cost of the driven route divided by the cost of the best route on the true map between the same two points, minus 1. **Wasted length**: the same for metres.
- **Risk exposure:** metres driven on ground above two-thirds of a hazard limit (slope, roughness or step) that is not a hazard; one-half and five-sixths as sensitivity.
- **Hazard entries:** moves into a true hazard. A safety check, expected to be 0 because the rover sees hazards before it reaches them.
- **Mission failure:** the rover did not reach the goal. Reported separately.
- Also recorded: flights and metres flown, steps, replans, whether the route entered an excluded area.

Strategies are compared on the same start/goal pairs: the mean paired difference in route cost, as a percentage of the best route's cost, with a 95 % bootstrap confidence interval (`scripts/summarize_benchmark.py`, figures by `scripts/plot_benchmark.py`).

**Sensitivity runs** change one setting at a time (`configs/sensitivity.yaml`: roughness limit, landing slope, pad radius, scan width, starting uncertainty, simulated prior with three seeds, its block noise) on the rough patch and the first 15 pairs (`scripts/run_sensitivity.sh`). The pairs are always drawn with the baseline settings. They are reported separately from the main benchmark.

## Simplifications
- Kinematic helicopter; energy is a simple function of flight time.
- Mission time in simulation steps, not sols.
- No route in the benchmark was blocked or led into a hazard, so it measures route cost only, not safety (see `RESULTS.md`).
- Sensors are simulated: what the rover or a helicopter scan sees becomes exactly the truth. A real helicopter would build its terrain map from stereo images, with some height error.
- Hazards come from slope/roughness/step limits on a 1 m map, not wheel–soil physics or the rover's real suspension. Rocks smaller than a 1 m cell don't exist in the simulation.
- The detrended step reads a sharp ledge at half its height (the local plane absorbs the rest), so ledges count as step hazards only above 0.80 m; slope and roughness still see them.
