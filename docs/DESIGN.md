# Design: Active Aerial Scouting for a Mars Helicopter–Rover Team

## Question
A helicopter with limited battery must land on safe ground after every flight. **Where should it scout so the rover reaches its goal faster and with fewer risky events?**

## Scenario (simulation only)
A rover drives from a start to a goal on a 1.9 × 2.0 km patch of Jezero crater (real HiRISE DEM, 1 m cells; see `DATA.md`). A helicopter flies short scouting flights ahead of it, scans the ground, and lands on a safe cell each time. Scouting strategies are compared over many seeded runs on two patches: the gentle landing site and a rough patch.

## Truth vs. belief
- **Truth:** the DEM. Only the simulator sees it.
- **Belief:** what the team thinks the terrain is, with an uncertainty per cell (0 = seen up close, 1 = no information). The rover always plans on the belief.
- The rover's cameras replace belief with truth within a small radius; helicopter scans do the same over a wider footprint far ahead. Seen cells take the truth's cost and hazard directly (recomputing them from stitched truth/prior heights would put a fake cliff at the seam). **Scouting only helps because belief ≠ truth.**

### The prior (initial belief)
1. **Lower resolution:** true heights averaged over 20 m blocks (the CTX orbital DEM's resolution), interpolated back to 1 m.
2. **Noise:** smooth, spatially correlated height error plus a small independent error per 20 m block. All noise is at the prior's own resolution: noise per 1 m cell would be read as roughness that orbital data cannot see. The smooth error's size and width are measured per patch from the real CTX DEM minus HiRISE (`scripts/ctx_error.py`: 2.14 m over 62 m on the landing patch, 2.97 m over 66 m on the rough patch); the per-block error (0.02 m) is our assumption. Because averaging removes metre-scale roughness, the prior believes the ground is cheaper to drive than it is.
3. The same traversability function turns these heights into the prior's cost and hazard maps.
4. **Uncertainty:** `terrain_aware` (default: 0.5 on flat prior ground, rising to 1 at the slope limit) or `uniform` (1 everywhere). `terrain_aware` gives the uncertainty-driven strategy a head start; both are compared.

Fairness: the prior depends only on the terrain and a seed, never on start, goal or routes, and every strategy gets the identical prior for a seed. Its error rates are measured, not assumed.

## Traversability
Per cell: slope, roughness (RMS deviation from the local 3 × 3 mean), and step (largest jump to a neighbour that the local 3 × 3 plane doesn't explain). A cell is a hazard if any exceeds its limit: slope 30° and step 0.40 m (NASA's Perseverance rover page: drivers' tilt limit, climbable rock height); roughness 0.10 m (our assumption, with 0.05 and 0.20 as sensitivity runs). Cost = 1 + slope/30° + roughness/0.10 m, infinite on hazards.

## Planning
A* on the belief's cost map, 8-connected; a move costs its length (1 or √2 cells) times the mean cost of the two cells. The octile-distance heuristic never overestimates because every cell costs at least 1, so A* finds the cheapest path on the belief. On the full 1 m grid one 1.4 km plan takes 1–2 s.

**D\* Lite** (Koenig & Likhachev, 2002; the default) gives the same cheapest paths but keeps every cell's cost-to-goal between plans. It searches from the goal towards the rover, and when sensing changes some cells it repairs only the values those cells affect. A replan then takes milliseconds instead of a new full search.

**Replanning.** By default the rover replans after every sensing update; with D* Lite that costs milliseconds. `replan_cost_rise` can instead make it replan only when its remaining route is blocked or has become costlier than believed at planning time by more than that amount (1 = one metre of flat, smooth ground); A* needs this to stay usable. If no route is left, the rover stops instead of driving into a hazard it knows about.

## Helicopter
Kinematic: a flight is a chain of straight legs at constant speed plus a fixed take-off and landing time. The battery is counted in seconds of flight (90 s when full) and a flight may cover at most 300 m; both are NASA's design figures for Ingenuity. The battery refills while the rover drives, one full charge per 200 rover steps, standing in for "one flight per Martian day". Speed (5 m/s), take-off and landing time (20 s) and the recharge rate are our assumptions.

**Landing.** A pad is a cell where all ground within 2 m has slope ≤ 10° and step ≤ 0.13 m (Ingenuity's leg clearance; slope and radius are our assumptions) and is not a rover hazard. The helicopter may only land on pads already seen up close, by the rover or by its own scans on this or an earlier flight, never on ground known only from the orbital prior.

**Scanning.** In flight the downward camera reveals a strip of ground along the flight path, 10 m to each side (our assumption). Revealed cells take the truth's values and uncertainty 0, exactly as with the rover's cameras.

## Mission loop
```
until the rover reaches the goal or the step limit:
    rover senses nearby cells            -> belief update
    if the helicopter can fly:
        target = strategy.choose(belief, rover plan, helicopter)
        fly, scan, land on a safe cell   -> belief update
    replan on the updated belief (D* Lite or A*)
    rover moves one cell; entering a true hazard is a risk event
```
One simulation step = one cell move.

## Core library (`src/marsscout/`, pure Python, never imports ROS)
| Module | Responsibility |
|---|---|
| `terrain` | DEM loading and resampling; synthetic test terrain |
| `traversability` | Slope, roughness, step → cost and hazard maps |
| `belief` | Prior, uncertainty, revealing true terrain, prior error rates |
| `planners` | A* and D* Lite on the cost map (compiled with numba); cost of a path |
| `sim` | Mission loop with replanning; results |
| `plotting` | Top-down mission picture |
| `helicopter` | Battery, flight range and time, safe landing pads, scans along a flight |
| *planned:* `scouting`, `metrics` | Scouting strategies; benchmark metrics |
| *planned:* `estimation`, `control` | EKF with wheel slip; pure pursuit vs. MPC |

The ROS2 + Gazebo layer will import this library, never re-implement it.

## Scouting strategies
- **none:** the rover relies on its own cameras.
- **fixed_lookahead:** scan a point a fixed distance ahead on the rover's plan.
- **uncertainty_driven:** scan where the plan crosses the most uncertain cells, within flight range and with a safe landing site.

## Metrics
Success, traverse time (steps), path length, risk events, helicopter flights, replans; aggregated over seeds with confidence intervals.

## Simplifications
- Kinematic helicopter; energy is a simple function of flight time.
- Mission time in simulation steps, not sols.
- The prior and sensors are simulated models, not real instrument data.
- Hazards come from slope/roughness/step limits on a 1 m map, not wheel–soil physics or the rover's real suspension. Rocks smaller than a 1 m cell don't exist in the simulation.
- The detrended step reads a sharp ledge at half its height (the local plane absorbs the rest), so ledges count as step hazards only above 0.80 m; slope and roughness still see them.
