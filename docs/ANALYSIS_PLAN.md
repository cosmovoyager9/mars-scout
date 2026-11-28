# Analysis plans

The plans for the two experiments, as they were written down before the runs they govern, with the dates they were written on. Sections 1 to 6 are copied from the project's working notes without changes of substance; "LOG" in them is the private working log. Section 7 lists what was changed after the first results and what that means for how the re-run must be read.

Names have changed since: what the plans call the "bias-corrected planner" and the "uncorrected" or "naive" planner is now called planning **with** and **without map correction**; the "best route" is now the **reference route**; the strategy `uncertainty_driven` is now `most_unseen` (section 7).

## 1. Metric definitions (confirmed 2026-11-24, before any strategy results existed)

Written down before the helicopter, strategies or benchmark were built; no scouting run had been made. Any later change must be reported as post hoc.
- **Hazard entries (safety check):** number of moves into a cell that is a hazard in the truth. Expected to be 0, because the rover sees hazards 15 m ahead and replans (0 in every replanning run so far, LOG steps 9–10). Kept as a check, not as a way to separate strategies. Sensing is **not** changed to create risk events (user decision).
- **Risk exposure:** metres driven on true ground that is near a limit but not a hazard. A cell is near-limit when its true slope, roughness or (detrended) step is above **two-thirds** of its limit (slope > 20°, roughness > 0.0667 m, step > 0.267 m). Metres = length of the moves into such cells (1 or √2 cells × cell size). Sensitivity: thresholds of **one-half** and **five-sixths** of each limit. The two-thirds value is our assumption.
- **Wasted distance:** (true cost of the driven route) / (cost of the best route on the true map, same start and goal, same cost rule) − 1. **Cost leads**; the same ratio for route length in metres is reported alongside (the cheapest route is not the shortest: e.g. 1,442 vs 1,413 steps on the landing demo route).
- **Mission failure:** the rover stops because no route is left on its belief, or hits the step limit. Reported separately, never folded into the other metrics.
- **Caveat to state:** the planner minimises believed cost (which rises with slope and roughness), not exposure itself, so exposure is an outcome of the strategies, not something they optimise.

## 2. Start/goal pairs (2026-11-24, written before any pair was drawn or any benchmark run)

- **Main benchmark:** 50 start/goal pairs per patch. **The same pairs for every strategy and both planners.** **Sensitivity runs:** 15 pairs, the first 15 of the rough patch's 50 (fixed in advance by their order).
- A pair is accepted when all of these hold on the **true** map:
  1. both ends are on safe ground: no true hazard within `clear_radius_m` = 5 m of the cell (our assumption for "safe": about the rover's own length around it);
  2. the straight-line distance between them is 1,000–1,500 m;
  3. a route exists: both ends lie in the same connected region of non-hazard cells (8-connected, the same moves the planners use);
  4. on the rough patch, neither end lies in the possible DTM artefact strip (rows 700–1100, columns 0–250). Routes may still cross the strip; how many do is reported.
- Drawing: candidate ends are drawn uniformly from all cells with a fixed seed (`benchmark.pairs_seed`); candidates failing a rule are redrawn; the first 50 accepted pairs are used, in order. The pairs are saved to `results/benchmark/pairs_<patch>.csv` with the cost and length of the best route on the true map (needed for "wasted distance").
- The rules use the truth, which the robots never see; this only decides where missions start and end, identically for every strategy.
- With the real CTX prior, a seed no longer changes the prior, so run-to-run variation comes from the 50 pairs.

## 3. Map correction (2026-11-24, written before any benchmark result and before its first demo run)

- **What:** a second planning option next to the current one (`mission.unseen_cost: prior | bias_corrected`). With `bias_corrected`, every unseen cell's cost is the prior's cost plus the mean of (true cost − prior cost) over the drivable cells the rover and helicopter have seen so far; seen cells keep their true cost. The estimate uses only what the robots have observed themselves. It is re-applied whenever it has drifted by more than 0.01 cost units from the value in use (then the planner starts afresh, because every unseen cell changed). Corrected costs are never below 1, the planners' floor.
- **Why (reason given before results):** planning on an unbiased estimate of unknown cost is the standard approach. The uncorrected prior is known to be optimistic (it cannot contain metre-scale roughness: median cost 1.072 vs 1.175 true on landing, 1.309 vs 1.509 on rough), so a cost-minimising planner systematically prefers ground it has not seen over ground it has. That bias, not the scouting itself, may be what made scouting look harmful on the two demo routes.
- **Honest record of the order of events:** the option was added *after* the two step-13 demo routes showed scouting 1.0–2.2 % worse than no helicopter. No benchmark run existed yet. **The benchmark reports both planners for every strategy**, so the reader can see the effect of the correction and of scouting separately.
- **Limits to state:** one global offset (no dependence on terrain type or on the prior's slope); additive form chosen because the missing part of the cost, roughness, is additive in the cost formula; hazards are not predicted (cells that are hazards in the truth or the prior are left out of the mean, and prior hazards stay blocked); early in a mission the estimate rests on the few hundred cells around the start.

## 4. Analysis plan of Experiment 1 (2026-11-24, fixed before any benchmark result existed)

**Status when this was written:** no benchmark had been run. What existed: demo runs on one hand-picked route per patch (LOG steps 9–13 and the bias-correction demo), and a 12-mission smoke test of the runner on pair 0 of each patch, of which only "reached the goal", step counts, flight counts and run times had been looked at; no route cost of any benchmark pair had been computed. The metrics code and the summary script were written after this plan and before the full run.

**Primary question.** Does scouting change the cost of the rover's route? For each scouting strategy (`fixed_lookahead`, `uncertainty_driven`): the difference in true route cost against `none`, on the **rough patch**, with the **bias-corrected planner**, **paired by start/goal pair** (the same pair, the same planner, with and without the helicopter).
- Per pair: d = (cost with the strategy − cost with `none`) / (cost of the best route on the true map for that pair) × 100, i.e. the difference in "wasted distance" in percentage points. Negative = scouting made the route cheaper. The mean difference in plain cost units is reported next to it.
- Reported: the mean of d over the 50 pairs with a **95 % bootstrap confidence interval** (pairs resampled with replacement, 10,000 resamples, percentile interval, fixed seed 2026).
- Two strategies means two comparisons; both are reported, with no correction for multiple comparisons, and no claim rests on one of them alone being just outside zero.
- **Missions that do not finish** (rover stopped with no route, or step limit) or that enter a true hazard have no meaningful route cost. A pair is left out of the cost difference if either of its two missions is such a case; the number left out is reported with the result, and failures are compared separately (below).

**Secondary (reported, labelled as secondary):**
- the same comparison on the landing patch;
- the same comparison with the uncorrected ("naive", `unseen_cost: prior`) planner on both patches, and bias-corrected vs naive for each strategy;
- other metrics per patch × planner × strategy: route length (wasted length), mission failures, hazard entries, risk exposure (metres on ground above 2/3 of a limit; 1/2 and 5/6 as re-scoring), number of flights and metres flown, replans, and how many routes enter the possible artefact strip.
- the difference between the two scouting strategies (paired, same bootstrap).

**Sensitivity runs** (plan above, rough patch, 15 pairs) are reported separately from the main benchmark and never pooled with it; their intervals will be wider.

**Not planned, so post hoc if done:** any subgroup analysis (e.g. by route length or by hazards near the route), any change of metric, strategy, planner, pair rules or exclusions after seeing results.

### What was seen before the full benchmark (2026-11-24)

- After the analysis plan above was written, the pipeline was checked on a smoke run of the first 2 pairs per patch (24 missions; LOG step 15). Those 2 pairs are part of the 50. Their route costs were therefore seen before the full run, with the plan, metrics, pair rules, strategies and both planners already fixed. Nothing was changed after seeing them.
- Metrics implemented exactly as defined above; one addition, made before the smoke run: `in_excluded_box` (the route enters the possible artefact strip), as announced in the pair rules.

## 5. Sensitivity plan (written 2026-11-24, before any benchmark result existed)

**Design:** one factor at a time from the baseline; everything else stays at its baseline value. **Rough patch only** (the landing patch is nearly hazard-free). Fewer runs than the main benchmark: a fixed subset of the benchmark's start/goal pairs, the same subset for every variant; its size is fixed at step 14 before running, and all three strategies run on each variant. Reported for each variant: the same metrics as the main benchmark, as differences between strategies, next to the baseline's.

| # | Factor | Baseline | Variants |
|---|---|---|---|
| 1 | Roughness limit (rover hazard) | 0.10 m | 0.05 m, 0.20 m |
| 2 | Independent block noise of the simulated prior (`block_sigma_m`) | 0.02 m | 0.5 m (user decision 2026-11-24, made before any sensitivity run but after the main benchmark's primary result was seen; measured upper bound 0.68 m on rough). Run with the simulated prior, since CTX has no such setting |
| 3 | Helicopter landing slope limit | 10° | 5°, 15° |
| 4 | Helicopter pad radius | 2 m | 1 m, 5 m |
| 5 | Scan half-width | 10 m | 20 m |
| 6 | Risk-exposure threshold | 2/3 of each limit | 1/2, 5/6 (re-scoring of the baseline runs, no new missions) |
| 7 | Starting uncertainty | terrain_aware | uniform |
| 8 | Prior | real CTX | simulated (smoothed), several seeds |

- 3 and 4 are varied separately, not jointly: rough-patch pad coverage runs from 0.8 % (5°, 5 m) to 61.9 % (15°, 1 m), 29.4 % at the baseline (LOG step 11).
- **Limits to state:** one-at-a-time runs cannot show interactions between factors; on one patch only; fewer runs means wider confidence intervals than the main benchmark.
- Any factor added or changed after results exist must be reported as post hoc.

## 6. Experiment 2 plan: "When does scouting pay off?" (written 2026-11-27, before any Experiment 2 mission was run; designed after seeing Experiment 1)

- **Status of Experiment 1:** stays exactly as reported (main benchmark + sensitivity + the post hoc staircase check). Experiment 2 is a separate, later experiment and is never pooled with it.
- **Designed after seeing Experiment 1.** Experiment 1 showed a small benefit (< 1 %) and no failures, and its limits section says why: the rover's own cameras (15 m) always saw trouble in time. Experiment 2 was chosen because of that result. It is a planned follow-up, not a confirmation of a hypothesis written in advance of all data.
- **Hypothesis (user, 2026-11-27):** the benefit of scouting grows as the rover's own sensing radius shrinks.
- **Factor:** `mission.sensor_radius_m` = 15 (baseline), 10, 5. Nothing else changes: strategies, flight rules, helicopter numbers (scan half-width stays 10 m), planners, metrics all frozen as in Experiment 1.
- **Runs:** both patches, the same 50 start/goal pairs per patch (drawn with the baseline settings, seed 2026), 3 strategies, bias-corrected planner and uncorrected planner: 600 missions per radius. Radius 15 m **is the main run of Experiment 1, reused, not rerun** (missions are deterministic; the step-20 refactor reproduced 12 of 12 rows). New: 1,200 missions (`results/benchmark/exp2_sensor_10/`, `exp2_sensor_5/`). One job at a time.
- **Primary measure:** as in Experiment 1, per radius: route cost with a strategy minus route cost with no helicopter on the same pair and planner, in % of the best route's cost, mean with a 95 % bootstrap interval (10,000 resamples, seed 2026). Primary: rough patch, bias-corrected planner, both strategies. Secondary: landing patch; uncorrected planner.
- **Reporting:** a curve of benefit against sensing radius (5, 10, 15 m) with 95 % intervals, one line per strategy, one panel per patch and planner.
- **Test of the hypothesis (fixed now):** per pair, (benefit at 5 m) − (benefit at 15 m), mean with a 95 % bootstrap interval, rough patch, bias-corrected, each strategy. "Supported" = the interval lies below 0 (more benefit at 5 m) for a strategy; 10 m is reported but is not the test. Two strategies = two tests, no correction for that; said so in the report.
- **Pairs left out:** rule as in Experiment 1 (a pair counts for a comparison only if both missions reached the goal without entering a hazard). The curve uses the pairs usable at that radius; the 5-vs-15 test uses the pairs usable at both. Numbers left out are reported per radius.
- **Failures and hazard entries are outcomes here**, reported per radius, strategy and planner as counts (with a smaller radius they may no longer be 0). No test is planned on them; if counts differ between strategies, that is described, not claimed as significant.
- **Also reported, labelled as checks:** every other Experiment 1 metric as means per radius; the primary measure with routes straightened over 20 moves (`scripts/check_staircase.py`), since Experiment 1's check showed the uncorrected-planner results depend on it.
- **Not decided by results:** if the curve is flat or goes the other way, it is reported as such. No radius, pair or strategy is added or dropped after seeing results; any later addition (e.g. a third patch) is a new, separately labelled experiment.
- **Known limits, stated in advance:** sensing stays perfect inside the radius; 5 m is 5 cells, about two rover lengths; the rover replans every step, so it can stop in front of any hazard it sees one cell ahead; the planner's view of unseen ground (prior or bias-corrected) is unchanged.
- **Run time estimate (from `results/benchmark/main/missions.csv`, column `wall_s`):** the 15 m run took 33.1 min of mission time (bias-corrected 25.2 min, uncorrected 7.8 min; `benchmark_main.log` total about 40 min). If missions take the same time at 10 m and 5 m: about 1 h 20 min for both new radii. Unknown: a smaller radius may mean longer routes, more bias re-estimates (each rebuilds the planner) or dead ends, so the honest range is 1.5–3 h. Refined after the first pair of each radius (12 missions).

## 7. Model revised after the first results (2026-11-27): the re-run is exploratory

Both experiments were run once as planned (2026-11-24 and 2026-11-27); those first results are kept in the appendix of `RESULTS.md`. A review of the model then found flaws in it, and it was revised. **Every change below was decided after the first results had been seen. The re-run of both experiments with the revised model is therefore exploratory, not a confirmation: the analysis is the planned one, but the model it is applied to was shaped with the first results in view.**

Unchanged: the primary question, the paired statistic and its bootstrap interval, the patches, the 50 start/goal pairs per patch (now kept in `configs/pairs/`, since drawing them again on the revised hazard map could give other pairs), the fixed look-ahead strategy and the flight rules, the test of Experiment 2 (benefit at 5 m minus benefit at 15 m, per pair).

Changed, with the reason for each:

| What | First run | Re-run | Why |
|---|---|---|---|
| Step hazard | a sharp ledge read at half its height | a ledge reads at its full height | the 0.40 m limit is a ledge or rock height |
| Rover's size | a point: no-go only on hazard cells | no-go within 1.35 m of a hazard (half of the 2.7 m width) plus a 0.40 m safety margin, soft cost out to 2.3 m | a point rover passed 1 m from hazards; in Gazebo the real-sized rover then stood on them |
| Hazard entry | the rover's centre on a hazard cell | a hazard within the 1.35 m half-width of its centre | so that the count means something for a vehicle |
| Route shape | steps between neighbouring cells, in 8 directions | straight legs: the rover aims at the furthest point of its route it can reach in a straight line at no more cost | grid routes are a few percent longer than a rover would drive; replaces the after-the-fact straightening check |
| Route cost | grid steps × mean cell cost | exact along the driven track, on the terrain's cost | follows from the straight legs |
| Reference route | cheapest grid route on the true map | planned and straightened on the true map by the same rules | same rules for the rover and its yardstick |
| Sensing | everything within 15 m, cost known up to the rim | line of sight from the 2 m mast; a cell's cost is known once the heights two cells around it are seen | the old rule let the rover see 2 cells past its radius and behind ridges |
| Unchecked ground | — | the rover does not put its body on ground hidden from its camera; such ground is blocked until seen | needed once sensing has line of sight; our assumption |
| Map correction | re-estimated whenever it drifted by 0.01 | re-estimated after every flight and every 50 m | simpler and faster; the old trigger rebuilt the planner dozens of times per mission |
| Strategy 2 | `uncertainty_driven`: fly over the part of the route with the largest summed uncertainty, where uncertainty rose with the orbital map's slope | `most_unseen`: fly over the most unseen cells of the route | that uncertainty did not track the orbital map's errors and hardly varied along a route (`RESULTS.md`), so the strategy already flew over the longest unseen part; the name now says so. A real error model for the orbital map is future work |
| Roughness limit | 0.10 m (our assumption); variants 0.05 and 0.20 m | 0.20 m; variants 0.10 m and 0.05 m (the latter labelled "below the map's stated precision") | decided 2026-11-27, before the re-run, from the data's precision and not from any result: the HiRISE team gives its DTMs a "vertical precision in the tens of centimeters" (uahirise.org/dtm/about.php; no figure is published for this mosaic), so a 0.10 m limit may flag map noise. Side effects: roughness is divided by the limit in the cost formula, so it now adds half as much to a cell's cost; the near-limit threshold for risk exposure moves from 0.067 to 0.133 m |
| Risk exposure | thresholds 2/3, 1/2, 5/6 | 2/3 only | the two re-scorings added nothing |
| Sensitivity variants | 12 | starting uncertainty (uniform) dropped with the estimate; added: hidden ground priced at 3.0 for planning, and line of sight switched off | to show what the two new sensing assumptions do |
| Experiment 2, 15 m | the main run of Experiment 1, reused | the re-run's main run, reused in the same way | — |
| Planner options | A* or D* Lite, replan at every step or on a cost rise | D* Lite, replan at every step | the other options were never used in an experiment |

**Added with the re-run (decided 2026-11-27, before the re-run): a third, harder patch.** It is the 2 km window closest to the 97.5th percentile of the roughness score that picked the rough patch, a rule written down on 2026-10-17 (centre 18.499° N, 77.273° E). It is called `rugged`. It gets its own 50 start/goal pairs, drawn by the same rules and seed as the other two, on the revised hazard map (the other two patches keep the pairs drawn on 2026-11-24). It is part of the main run and of Experiment 2, with the same missions and statistics; the sensitivity runs stay on the rough patch only. It is reported whatever it shows, as a separate, exploratory result; the primary question stays on the rough patch.

**Robustness check on the rugged patch (decided 2026-11-27, before the run; analysis only).** The patch's south-east corner (rows 1600 and up, columns 1330 and up, 6 % of the patch) is an evenly steep hillside whose slope hazards lie in east-west streaks; part of that could be a flaw in the height map. No start or goal was excluded for it. Instead the rugged patch's main result is reported twice: on all 50 pairs, and without the 4 pairs that have an end in that corner (pairs 26, 35, 45, 47 of `configs/pairs/rugged.csv`). The 50-pair result stays the one reported first.

Not planned in the re-run either: any subgroup analysis, and any change to the model after the re-run's results are seen.

**A limit of the statistics that the plans did not state.** The 50 routes of a patch cross the same 2 km of ground and overlap, so they are not 50 independent samples of terrain. The bootstrap over pairs treats them as if they were; its intervals are probably too narrow.

## 8. Two fixes and one changed condition after the re-run (2026-11-28)

Section 7 said that the model would not be changed after the re-run's results were seen. It was changed, in two places, and one condition of Experiment 2 was replaced. **All three were decided on 2026-11-28 with the re-run's results in view**, because the results exposed two faults in the model. What was run before the fixes is kept in the appendix of `RESULTS.md`.

**Fix 1: backing out after a helicopter scan.** One of the re-run's 3,858 missions failed (sensitivity variant `simulated_seed1`, rough patch, pair 2, most unseen, map corrected). Cause, found by replaying it: a helicopter scan showed a hazard 2.2 cells from the rover, which put the rover's own cell inside the no-go distance. When the rover's own cameras find such a hazard, it backs out along its track; after a scan the code gave up instead. Now it backs out in both cases. Only a mission that would otherwise have failed reaches the changed line (a planner cannot start from a no-go cell), and this was the only one. That variant was run again (90 missions): 89 rows are identical, and the failed mission reaches its goal.

**Fix 2: ground the rover cannot judge counts as unchecked.** With a 5 m sensing radius, 158 of 900 missions had a hazard under the rover's body (landing 1, rough 48, rugged 109); with 10 m and 15 m, none. Cause, found by replaying 19 of these contacts: whether a cell is a hazard is known only once the heights two cells around it have been seen. A hazard two cells away diagonally (2.83 m) therefore needs heights 5.66 m away, beyond a 5 m radius. The rover stepped towards the still-unjudged cell and had it under its body. The rule "the rover does not put its body on unchecked ground" covered only ground hidden from the camera. It now covers every cell whose cost and hazard are not known, whatever the reason.

**Evidence that the fixes change nothing else:** the first 3 pairs of every patch were run again with both fixes, at 15 m and at 10 m (54 missions each). All 108 rows are identical to the re-run's, in every column but run time. So the main run, the other sensitivity variants and the 10 m condition stand as they were run.

**Changed condition: 6 m replaces 5 m in Experiment 2.** The cells under the rover's body after a step lie up to 2.83 m from where it stands (two cells diagonally), and judging them needs heights two more cells out, 5.66 m away. **A rover of this size on this grid cannot check its next step with a sensing radius under 5.66 m.** With fix 2 the 5 m rover does not drive at all: on a test pair of the rough patch, the rover alone never left its start, and 4 of 6 missions failed. The 5 m missions of the re-run were driven by a rover that stepped onto ground it had not checked, so they are not a valid condition; they stay in the appendix, marked invalid. The shortest radius is now 6 m, the next whole metre above the minimum (on one test pair per patch, 18 of 18 missions reached the goal with no hazard under the body). Run on all three patches with the same pairs: 900 missions. The planned test keeps its form with the new radius: per pair, benefit at 6 m minus benefit at 15 m, rough patch, map corrected, each strategy. 6 m was not chosen in advance, so this test is exploratory like the rest of the re-run.

## 9. Third change after results: the helicopter and the rover keep clear of each other (2026-11-28)

**Decided on 2026-11-28, after the results of sections 7 and 8 had been seen**, because of something seen in the Gazebo demo: the rover drove past the parked helicopter at 0.6 m.

**The fault.** The helicopter landed on the nearest known safe pad to its scan target, and the target is a point on the rover's route. The rover's planner did not know where the helicopter stood. Counted in the runs of section 8:

- In the main run 3,586 of 6,495 landings were on the scan target itself, a point of the route.
- In 277 of the 572 main-run missions with flights, the rover's track passes within 2.25 m of the helicopter's last landing spot, where it stays to the end of the mission (10 m condition: 296 of 572; 6 m: 316 of 560). 2.25 m between centres is the rover's no-go distance to a hazard cell. These are lower bounds: earlier landing spots are not counted, because the saved routes do not say when the helicopter left them.
- 18 main-run missions were replayed with the time of every flight noted (3 pairs per patch, both strategies, map corrected). In 11 of them the rover passed within 2.25 m of the helicopter while it was parked, down to 0.0 m.

**The change.**

- The helicopter does not land closer than 2.35 m to any cell of the rover's planned route, the rover's own place and the goal included: the rover's no-go distance (1.35 m half-width + 0.40 m safety margin) plus the helicopter's radius (0.6 m; NASA's Ingenuity press kit: "two 4-foot-long (1.2-meter-long) counter-rotating rotors").
- Where the helicopter stands, its cell counts as a hazard for the rover, inflated like any other, until it takes off again.

With the change, the same 18 replayed missions have no pass within 2.25 m (closest 2.64 m), and all 18 tracks differ from the ones run before. Missions without a helicopter cannot change.

**The re-run.** Everything is run again once with this code: the main run (900 missions), the sensitivity runs (13 variants) and Experiment 2 (10 m and 6 m), with the same pairs and the same analysis. These become the results in `RESULTS.md`; the runs of section 8 are kept on disk and summarised in its appendix. Like everything since section 7, the results are exploratory.

**Done (2026-11-28).** 3,858 missions, none failed, none with a hazard under the body. Every mission without a helicopter gave the same row as in the runs of section 8. The rover's track still passes within 2.25 m of the helicopter's last landing spot in 26 of 572 main-run missions (10 m: 47 of 572; 6 m: 77 of 560); replayed with the time of every flight, all 150 are ground the rover drove before the helicopter landed there, and the closest pass while it was parked is 2.46 m. The conclusions did not change; the differences are listed in `RESULTS.md`, Appendix A.
