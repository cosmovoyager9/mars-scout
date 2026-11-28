# Results

**These are the results of the re-run of both experiments (2026-11-27 and 2026-11-28) with the revised model. They are exploratory, not a confirmation.** Both experiments were first run on 2026-11-24 and 2026-11-27. The model was then revised with those first results in view (the rover got a size, routes became straight legs, sensing got line of sight, and more: `ANALYSIS_PLAN.md`, section 7), and everything was run again once, with the planned analysis. The first run is in Appendix B.

Two more changes were made after the re-run's own results had been seen (`ANALYSIS_PLAN.md`, section 8; details in Appendix A):

- Two faults that the re-run exposed were fixed. A check on 108 missions gave rows identical to the re-run's, so only the results named in Appendix A changed.
- The shortest sensing radius of Experiment 2 is 6 m, not the planned 5 m. With 5 m the rover cannot check the ground under its next step, so 5 m is not a valid condition.

In short:

- **Scouting made routes a little cheaper:** by 1.0–1.7 % of the reference route's cost on the rough patch with map correction (the primary question), and by about 1 % on the other two patches.
- **The two strategies cannot be told apart.**
- **Harder terrain did not increase the benefit.** The rugged patch has more hazards than the rough one and shows the same small effect.
- **A rover that sees less far gains more from scouting** on the rough and landing patches (up to 2.5–2.8 % at 6 m). The rugged patch shows no such trend.
- **Nothing can be said about safety:** no mission of the final runs failed or put a hazard under the rover.

## How to read the numbers

For every start/goal pair, the route cost with a scouting strategy is compared with the route cost of the rover alone on the same pair, with the same map setting. The difference is given in % of the cost of the reference route for that pair (the route a rover knowing the true map would drive). **Negative = scouting made the route cheaper.** Brackets hold a 95 % bootstrap confidence interval (pairs resampled 10,000 times). If an interval includes 0, the data does not show an effect.

"Corrected" and "uncorrected" say whether the planner prices unseen ground with map correction (it adds what the robots have learned about the orbital map's optimism to all unseen ground) or straight from the orbital map (see `DESIGN.md`).

The two strategies: fixed look-ahead flies over the route 150 m ahead of the rover; most unseen flies over the stretch of the route with the most unseen cells.

Two limits to keep in mind:

- **The confidence intervals are probably too narrow.** The 50 routes of a patch cross the same 2 km of ground and overlap; the bootstrap treats them as independent.
- **The orbital map may carry a small offset.** The CTX height map was shifted by its mean offset to HiRISE on each patch (the product's authors report a median offset of about 0.4 m between the two mosaics); a tilt or a local offset within a patch is not removed. A uniform shift changes no slope, so it does not change the orbital map's cost.

The run folders (`results/`) are not in the repository. The runs are deterministic: the same code gives the same rows.

## The terrain

Three 2 km patches of Jezero crater at 1 m cells (`DATA.md`):

| Patch | Hazard cells | No-go for the rover (hazard within 1.75 m) | Median slope |
|---|---|---|---|
| landing | 0.008 % | 0.06 % | 3.2° |
| rough | 0.80 % | 2.5 % | 10.9° |
| rugged | 1.34 % | 4.6 % | 15.0° |

The rugged patch was added for the re-run by a rule written down on 2026-10-17, to have harder ground. It has its own 50 start/goal pairs. Its result is a separate, exploratory one; the primary question stays on the rough patch.

## Main run

50 start/goal pairs per patch, three strategies, two map settings: 900 missions. Every mission reached its goal and none had a hazard under the rover's body, so no pair was left out.

![Main run](figures/benchmark_main.png)

Route cost against no helicopter:

| Patch | Map | Fixed look-ahead | Most unseen | Most unseen against fixed look-ahead |
|---|---|---|---|---|
| rough | corrected (**primary**) | −1.05 % [−1.61, −0.34] | −1.71 % [−2.47, −1.12] | −0.66 % [−1.66, +0.07] |
| rough | uncorrected | −0.57 % [−1.54, +0.54] | −0.97 % [−1.71, −0.38] | −0.40 % [−1.41, +0.36] |
| rugged | corrected | −1.49 % [−2.21, −0.90] | −0.96 % [−1.99, +0.20] | +0.52 % [−0.35, +1.74] |
| rugged | uncorrected | −0.18 % [−0.77, +0.54] | −0.30 % [−1.05, +0.51] | −0.12 % [−0.66, +0.34] |
| landing | corrected | −0.91 % [−1.13, −0.69] | −1.02 % [−1.23, −0.81] | −0.11 % [−0.28, +0.07] |
| landing | uncorrected | −0.44 % [−0.76, −0.10] | −0.23 % [−0.51, +0.06] | +0.21 % [−0.06, +0.48] |

What this shows:

- **Primary question (rough patch, map corrected): a small benefit.** Both intervals lie below 0. In cost units the routes were 17.9 and 28.6 cheaper. Without a helicopter the rover wasted 6.5 % against the reference route, so there was not much to gain.
- **The two strategies cannot be told apart.** Every interval in the last column includes 0. Most unseen looks better on the rough patch and fixed look-ahead on the rugged one; neither difference is shown. The two fly over much the same ground: 79–82 % of what fixed look-ahead scanned, most unseen scanned too (`scripts/diagnose_strategies.py`).
- **Harder terrain did not increase the benefit.** The rugged patch has 1.7 times the hazard cells of the rough patch, yet with map correction its effect is the same size (−1.49 % and −0.96 %, the second interval including 0), and without map correction it shows none. On the rugged patch the helicopter also flew less often (about 8 flights per mission against 10–12 on the rough patch): only 14 % of its ground is a safe landing pad, against 28 % on the rough patch.
- **Map correction helps scouting.** With it, all six comparisons point to cheaper routes and five intervals exclude 0. Without it, all six means are below 0 but only two intervals exclude 0.
- **The first run's negative result did not come back.** The first run had scouting making routes costlier without map correction (Appendix B). Its own later check had already traced that to how route length was counted on the grid; with straight-leg routes it is gone.

Map corrected against uncorrected, same strategy:

| Patch | No helicopter | Fixed look-ahead | Most unseen |
|---|---|---|---|
| rough | −0.19 % [−0.35, −0.05] | −0.67 % [−1.62, +0.15] | −0.93 % [−1.27, −0.59] |
| rugged | −0.01 % [−0.81, +0.77] | −1.32 % [−2.06, −0.71] | −0.68 % [−1.67, +0.44] |
| landing | −0.08 % [−0.15, −0.00] | −0.55 % [−0.83, −0.29] | −0.87 % [−1.12, −0.62] |

Means of the other metrics (none / fixed look-ahead / most unseen). No intervals were computed for these, so no differences are claimed:

| Metric | Rough, corrected | Rough, uncorrected | Rugged, corrected | Rugged, uncorrected | Landing, corrected | Landing, uncorrected |
|---|---|---|---|---|---|---|
| Wasted cost (%) | 6.54 / 5.49 / 4.83 | 6.73 / 6.16 / 5.76 | 6.88 / 5.39 / 5.91 | 6.89 / 6.71 / 6.59 | 3.77 / 2.86 / 2.75 | 3.85 / 3.41 / 3.63 |
| Wasted length (%) | 1.66 / 1.32 / 1.14 | 1.81 / 1.41 / 1.24 | 2.54 / 1.81 / 2.21 | 2.75 / 2.68 / 2.43 | 0.28 / −0.13 / −0.05 | 0.41 / −0.02 / −0.01 |
| Risk exposure (m of route on ground above 2/3 of a limit) | 90.5 / 95.0 / 83.8 | 89.0 / 98.6 / 88.4 | 180.3 / 166.3 / 172.4 | 175.3 / 175.4 / 177.7 | 1.4 / 1.5 / 1.1 | 1.3 / 1.4 / 1.4 |
| Flights per mission | 0 / 12.0 / 9.8 | 0 / 12.3 / 10.2 | 0 / 8.5 / 7.8 | 0 / 8.3 / 7.7 | 0 / 14.9 / 11.2 | 0 / 15.3 / 12.0 |
| Metres flown | 0 / 1,423 / 1,581 | 0 / 1,415 / 1,626 | 0 / 1,453 / 1,521 | 0 / 1,413 / 1,468 | 0 / 1,297 / 1,640 | 0 / 1,303 / 1,705 |

- Wasted length can be slightly negative: the reference route is best in cost, not in metres.
- **Failures: 0. Hazards under the body: 0. The run therefore says nothing about whether scouting makes the rover safer**, only about route cost.
- The rover did meet trouble late now and then: in up to 22 of 50 missions of a group it backed out of a place at least once, or refused a step onto unchecked ground (fewest on the landing patch, most on the rugged one). It always found another way.
- On the rough patch one pair's routes crossed the area excluded as a possible flaw of the height map (6 of 300 missions).

### Rugged patch without its south-east corner

Planned before the run (`ANALYSIS_PLAN.md`, section 7): the corner of the rugged patch is an evenly steep hillside with streaked slope hazards, which could partly be a flaw in the height map. Without the 4 pairs that have an end there (46 pairs): corrected −1.57 % [−2.32, −0.96] and −0.97 % [−2.04, +0.32]; uncorrected −0.18 % [−0.82, +0.60] and −0.30 % [−1.12, +0.59] (fixed look-ahead, most unseen). The reading is the same as with all 50.

## Sensitivity runs

One setting changed at a time, rough patch only, the first 15 of the 50 pairs: 13 variants, 1,158 missions. They are reported separately from the main run and are not pooled with it. With 15 pairs the intervals are wide, and there are 52 comparisons with no correction for that, so single intervals that exclude 0 should not be over-read.

![Sensitivity runs](figures/benchmark_sensitivity.png)

| Variant | Corrected: fixed | Corrected: most unseen | Uncorrected: fixed | Uncorrected: most unseen |
|---|---|---|---|---|
| baseline (first 15 pairs of the main run) | −0.29 [−1.77, +1.75] | −1.48 [−2.40, −0.59] | −0.20 [−1.88, +2.01] | −0.79 [−1.60, −0.02] |
| roughness limit 0.10 m (baseline 0.20; the first run's limit) | −1.58 [−2.43, −0.79] | −0.23 [−1.91, +2.12] | −0.83 [−1.52, −0.16] | −0.53 [−1.24, +0.19] |
| roughness limit 0.05 m (below the map's stated precision; 13 pairs) | −1.91 [−2.82, −0.90] | −1.52 [−2.58, −0.43] | −0.17 [−0.86, +0.50] | +0.81 [−0.68, +3.03] |
| landing slope limit 5° (baseline 10°) | −0.14 [−1.59, +1.95] | −0.17 [−1.48, +1.84] | +0.20 [−1.14, +2.27] | +0.37 [−0.93, +2.40] |
| landing slope limit 15° | −1.85 [−2.67, −1.09] | −1.75 [−2.55, −0.92] | −1.33 [−2.23, −0.52] | −1.09 [−1.86, −0.36] |
| pad radius 1 m (baseline 2 m) | −2.04 [−2.92, −1.20] | −1.58 [−2.42, −0.74] | −1.09 [−2.03, −0.24] | −1.08 [−1.92, −0.32] |
| pad radius 5 m | −1.34 [−1.97, −0.75] | −0.65 [−1.32, −0.01] | −0.78 [−1.61, −0.07] | −0.89 [−1.82, −0.09] |
| scan half-width 20 m (baseline 10 m) | −1.81 [−3.15, −0.20] | −1.96 [−3.35, −0.30] | −0.49 [−1.61, +0.75] | −0.88 [−2.72, +1.13] |
| hidden ground priced at 3.0 for planning | −0.91 [−2.46, +1.12] | −2.35 [−3.38, −1.39] | +0.07 [−1.18, +1.74] | −0.46 [−1.35, +0.63] |
| line of sight switched off | −0.48 [−1.95, +1.55] | −1.20 [−2.02, −0.38] | +0.45 [−0.97, +2.58] | −0.53 [−1.02, −0.02] |
| simulated prior, seed 0 (baseline: real CTX) | −1.44 [−2.21, −0.64] | −1.21 [−2.07, −0.27] | +1.02 [−0.70, +3.78] | +1.23 [−0.42, +3.51] |
| simulated prior, seed 1 (run again after fix 1, Appendix A) | −2.43 [−4.77, −1.10] | −1.53 [−2.22, −0.94] | −0.61 [−2.67, +0.90] | +0.05 [−0.83, +0.79] |
| simulated prior, seed 2 | −1.28 [−1.89, −0.70] | −1.12 [−1.83, −0.47] | −0.23 [−0.68, +0.19] | −0.22 [−0.55, +0.11] |
| simulated prior, seed 0, block noise 0.5 m (baseline 0.02) | −3.39 [−6.68, −1.07] | −2.40 [−4.23, −1.11] | −2.06 [−5.72, +0.67] | −2.80 [−6.43, −0.25] |

What I read from this:

- Scouting is cheaper in 44 of the 52 comparisons of the 13 variants: in all 26 with map correction, and in 18 of 26 without.
- No variant is clearly different from the baseline: the intervals overlap.
- The simulated prior gives the same sign with map correction on all three seeds, so that result does not depend on using the real CTX map.
- Switching line of sight off, or pricing hidden ground higher, changes little. On these patches little ground is hidden from a 2 m mast.
- With the roughness limit at 0.05 m, two of the 15 pairs have no route on the true map and were left out. No mission of the final runs failed or had a hazard under the body.

## Experiment 2: when does scouting pay off?

**This experiment was designed after seeing the first main benchmark**, because of its result: a small benefit, and a rover that always saw trouble in time with its own cameras. Its plan was written before any of its missions was run (`ANALYSIS_PLAN.md`). It is reported separately and is not pooled with the main run.

**Hypothesis:** the benefit of scouting grows as the rover's own sensing radius shrinks.

**Design:** the rover's sensing radius is 15 m (the main run itself, reused), 10 m or 6 m. Everything else is as in the main run: three patches, the same pairs, three strategies, both map settings. 1,800 new missions; all reached the goal and none had a hazard under the body, so no pair was left out.

**Why 6 m and not the planned 5 m.** Whether a cell is a hazard is known only once the heights two cells around it have been seen. The ground under the rover after a step reaches two cells diagonally from where it stands (2.83 m), so checking it needs heights 5.66 m away. Under that radius the rover cannot check its next step. The 5 m missions of the re-run stepped onto unchecked ground and had a hazard under the body in 158 of 900 missions; they are not a valid condition (Appendix A). 6 m is the next whole metre above the minimum. It was chosen after the 5 m results were seen.

![Experiment 2](figures/experiment2_radius.png)

Route cost against no helicopter:

| Patch | Map | Strategy | 15 m | 10 m | 6 m |
|---|---|---|---|---|---|
| rough | corrected (**primary**) | fixed look-ahead | −1.05 % [−1.61, −0.34] | −2.26 % [−2.75, −1.80] | −2.75 % [−3.57, −1.94] |
| rough | corrected (**primary**) | most unseen | −1.71 % [−2.47, −1.12] | −2.38 % [−3.40, −1.53] | −2.54 % [−3.85, −1.38] |
| rugged | corrected | fixed look-ahead | −1.49 % [−2.21, −0.90] | −1.18 % [−1.58, −0.75] | −1.07 % [−1.72, −0.40] |
| rugged | corrected | most unseen | −0.96 % [−1.99, +0.20] | −0.58 % [−1.46, +0.54] | −0.90 % [−1.72, −0.04] |
| landing | corrected | fixed look-ahead | −0.91 % [−1.13, −0.69] | −1.40 % [−1.70, −1.11] | −1.82 % [−2.14, −1.49] |
| landing | corrected | most unseen | −1.02 % [−1.23, −0.81] | −1.43 % [−1.70, −1.16] | −1.80 % [−2.11, −1.49] |
| rough | uncorrected | fixed look-ahead | −0.57 % [−1.54, +0.54] | −0.90 % [−1.65, +0.07] | −0.55 % [−1.45, +0.61] |
| rough | uncorrected | most unseen | −0.97 % [−1.71, −0.38] | −1.10 % [−2.01, −0.43] | −1.03 % [−2.40, +0.05] |
| rugged | uncorrected | fixed look-ahead | −0.18 % [−0.77, +0.54] | −0.24 % [−0.93, +0.54] | −0.14 % [−0.95, +0.81] |
| rugged | uncorrected | most unseen | −0.30 % [−1.05, +0.51] | −0.00 % [−0.58, +0.74] | −0.16 % [−1.08, +0.88] |
| landing | uncorrected | fixed look-ahead | −0.44 % [−0.76, −0.10] | −0.77 % [−1.11, −0.42] | −1.04 % [−1.41, −0.68] |
| landing | uncorrected | most unseen | −0.23 % [−0.51, +0.06] | −0.46 % [−0.76, −0.15] | −0.72 % [−1.09, −0.34] |

**The planned test:** for each pair, the benefit at the shortest radius (6 m) minus the benefit at 15 m (below 0 = more benefit at 6 m). The hypothesis counts as supported for a strategy if the interval lies below 0. The test is the rough patch with map correction; two strategies are two tests, with no correction for that.

| Patch | Map | Fixed look-ahead | Most unseen |
|---|---|---|---|
| rough | corrected (**the test**) | −1.70 % [−2.71, −0.78] | −0.82 % [−1.58, −0.02] |
| rugged | corrected | +0.41 % [−0.39, +1.32] | +0.06 % [−0.96, +1.16] |
| landing | corrected | −0.91 % [−1.14, −0.68] | −0.78 % [−1.03, −0.54] |
| rough | uncorrected | +0.02 % [−0.95, +0.96] | −0.06 % [−0.96, +0.80] |
| rugged | uncorrected | +0.04 % [−0.69, +0.78] | +0.14 % [−0.81, +1.21] |
| landing | uncorrected | −0.60 % [−0.89, −0.32] | −0.50 % [−0.85, −0.15] |

What this shows:

- **The test supports the hypothesis for both strategies on the rough patch**, for most unseen only just (its interval ends at −0.02). Remember that the 6 m radius was chosen after results had been seen and that the intervals are probably too narrow.
- **On the rough patch with map correction the benefit grows from 1.0–1.7 % at 15 m to 2.5–2.8 % at 6 m.** Most of the rise comes between 15 m and 10 m.
- **The landing patch shows the same trend**, step by step, with and without map correction.
- **The rugged patch shows no trend.** Its benefit stays near 1 % at every radius with map correction and near 0 without. So here too, harder ground did not mean more benefit.
- **The two strategies cannot be told apart at any radius** with map correction (every interval of their difference includes 0). Without map correction, fixed look-ahead is slightly ahead on the landing patch at 10 m and 6 m (+0.31 % [+0.09, +0.53] and +0.32 % [+0.05, +0.59] for most unseen against it).
- **It is still a small effect:** under 3 % of route cost, at a sensing radius of about two rover lengths.
- **Still nothing on safety:** no failure and no hazard under the body at any radius.
- A shorter-sighted rover wastes more on its own: without a helicopter, cost above the reference route rises from 6.5 % (15 m) to 7.6 % (10 m) and 8.6 % (6 m) on the rough patch with map correction; rugged 6.9 / 6.9 / 8.0 %, landing 3.8 / 4.3 / 4.7 % (means, no intervals).

## Limits

- Scans and rover cameras measure the terrain perfectly where they see it. A real helicopter would build its map from stereo images with height errors.
- The effects are small and the rover was never stopped or endangered, so these runs cannot show the cases where scouting should matter most: dead ends and hazards the rover finds late.
- Three patches of one crater, 1–1.5 km routes, one helicopter model with several assumed numbers (speed, recharge rate, landing limits, scan width).
- The truth (HiRISE) and the prior (CTX) maps are not fully independent: the HiRISE mosaic was fitted to the CTX one.
- The rover is a disc of its half-width (1.35 m); its corners reach 1.9 m. "No hazard under the body" is counted with that disc.
- Sensitivity runs change one setting at a time and cannot show interactions.
- The model was revised after the first results, and fixed twice more after the re-run's. Everything here is exploratory.
- Wheel slip, position estimation and path-following controllers are not modelled in the benchmark; they are future work.

## Reproduce

```bash
python scripts/run_benchmark.py --name main            # 900 missions
python scripts/summarize_benchmark.py --name main
python scripts/summarize_benchmark.py --name main --patches rugged --without 26 35 45 47    # corner check
scripts/run_sensitivity.sh                             # 15 pairs on the rough patch per variant
python scripts/summarize_benchmark.py --name main --patches rough --pairs 15    # sensitivity baseline
python scripts/summarize_benchmark.py --name sens_scan_20                       # one variant
scripts/run_experiment2.sh                             # sensing radius 10 m and 6 m, 1,800 missions
python scripts/analyze_experiment2.py
python scripts/plot_benchmark.py
python scripts/diagnose_strategies.py --name main
```

The main run, twelve sensitivity variants and the 10 m condition were run before the two fixes of Appendix A; on the 108 missions run again with the fixes, the rows are identical.

## Appendix A: what the re-run gave before the two fixes (2026-11-27)

The re-run was first made in one go on 2026-11-27: 3,858 missions. Two things in it led to changes in the model on 2026-11-28, after its results had been seen.

**One failed mission; fix 1.** In the sensitivity variant "simulated prior, seed 1", one mission stopped 367 m from its goal (rough patch, pair 2, most unseen, map corrected). A helicopter scan had shown a hazard 2.2 cells from the rover, which put the rover's own place inside the no-go distance. When the rover's own cameras find such a hazard it backs out along its track; after a scan, the code gave up. Now it backs out in both cases. With that pair left out, the variant's result for most unseen with map correction was −1.66 % [−2.34, −1.09] on 14 pairs; run again after the fix it is −1.53 % [−2.22, −0.94] on 15 pairs. The other 89 missions of the variant came out identical.

**Hazards under the body at 5 m; fix 2.** With the planned 5 m sensing radius, 158 of 900 missions had a hazard under the rover's body at least once (landing 1, rough 48, rugged 109). With 10 m and 15 m there were none. Replaying 19 of these contacts gave the same picture each time: the hazard lay two cells away diagonally, its height had been seen, but not every height within two cells of it (those reach 5.66 m from the rover). So the cell was not yet known to be a hazard, the rover stepped towards it, saw it, and backed out on the next step. The rule "the rover does not put its body on unchecked ground" covered only ground hidden from the camera. It now covers every cell whose cost and hazard are not known. With that rule a 5 m rover does not drive: on a test pair of the rough patch, the rover alone never left its start.

**The 5 m results, not valid.** They came from a rover that stepped onto unchecked ground, and pairs with a contact were left out as planned, which left the easier pairs.

| Patch, map corrected | Fixed look-ahead at 5 m | Most unseen at 5 m | Test, 5 m minus 15 m (fixed / most unseen) | Pairs used |
|---|---|---|---|---|
| rough | −2.49 % [−3.43, −1.41] | −2.18 % [−3.10, −1.12] | −1.57 % [−2.79, −0.33] / −0.83 % [−1.68, +0.21] | 39 / 38 of 50 |
| rugged | −1.51 % [−2.19, −0.80] | −2.00 % [−2.90, −1.12] | +0.25 % [−0.86, +1.65] / −0.44 % [−1.65, +1.04] | 26 / 27 of 50 |
| landing | −1.95 % [−2.29, −1.60] | −1.86 % [−2.18, −1.52] | −1.04 % [−1.30, −0.78] / −0.84 % [−1.11, −0.57] | 50 / 50 of 50 |

**Check that the fixes changed nothing else.** The first 3 pairs of every patch were run again with both fixes at 15 m and at 10 m: 108 missions, every row identical to the re-run's (all columns but run time).

## Appendix B: the first run (2026-11-24 and 2026-11-27), with the model as it was then

These are the results as first reported, before the model was revised. It had two patches (landing and rough), a roughness limit of 0.10 m, and a second strategy called uncertainty-driven. The first run's figures are in the repository's history, not in the present `docs/figures/`.

What the first-run model did differently, as far as it matters for reading the numbers below:

- **The rover was a point.** "Hazard entries: 0" means its centre never stood on a hazard cell. Its body is 2.7 m wide; scored with a 1.35 m disc, one route of this run had a hazard under the body 8 times. Even that disc is the body's half-width, not its reach: the corners of the real rover are 1.9 m from its centre.
- **Routes were grid staircases**, 2.4–4.1 % longer than a smooth route; see "Check made after the results".
- **The second strategy was called uncertainty-driven** and chose its targets by an uncertainty that rose with the orbital map's slope. That estimate did not track the orbital map's errors: over drivable cells its rank correlation with the size of the map's cost error was −0.21 on both patches, and along a route it varied by 9 % (rough) and 2.5 % of its mean (landing). In effect the strategy flew over the longest unseen stretch of the route (scanning legs of 149 m on average, against 88–99 m for the fixed look-ahead), and 78–89 % of the ground the fixed look-ahead scanned, it scanned too (3 pairs per patch, `scripts/diagnose_strategies.py` on a later test run). It is now named `most_unseen`.

Two limits hold for the first run and the re-run alike (repeated in the main text):

- **The confidence intervals are probably too narrow.** The 50 routes of a patch cross the same 2 km of ground and overlap; the bootstrap treats them as independent.
- **The orbital map may carry a small offset.** The CTX height map was shifted by its mean offset to HiRISE on each patch (the product's authors report a median offset of about 0.4 m between the two mosaics); a tilt or a local offset within a patch is not removed. A uniform shift changes no slope, so it does not change the orbital map's cost.

Terms: the reference route is the route a rover knowing the true map would drive; "with map correction" means the planner adds what the robots have learned about the orbital map's optimism to all unseen ground (the plans call this the bias-corrected planner).

All numbers of the main benchmark and the sensitivity runs come from `scripts/summarize_benchmark.py` on runs made on 2026-11-24; later additions (Experiment 2, a check of the grid routes) are dated and name their own scripts. The run folders (`results/`) are not in the repository. The runs are deterministic, so a rerun with the code as it was then gives the same rows.

The questions, metrics, start/goal pair rules, strategies and both map settings were fixed in writing before the benchmark was run (`ANALYSIS_PLAN.md`). Two things happened in between and should be known:

- Map correction was added after two hand-picked demo routes showed scouting making things worse without it. That was before any benchmark result, but it means the primary question was shaped by a first look at the effect.
- A 2-pair test of the pipeline was looked at before the full run. Nothing was changed afterwards.

### How to read the numbers

For every start/goal pair, the route cost with a scouting strategy is compared with the route cost of the rover alone on the same pair, with the same map setting. The difference is given in % of the cost of the reference route for that pair (the route a rover knowing the true map would drive). **Negative = scouting made the route cheaper.** Brackets hold a 95 % bootstrap confidence interval (pairs resampled 10,000 times). If an interval includes 0, the data does not show an effect.

"Corrected" and "uncorrected" say whether the planner prices unseen ground with map correction or straight from the orbital map (see `DESIGN.md`).

### Main benchmark

50 start/goal pairs per patch, 600 missions. Every mission reached the goal and none entered a hazard, so no pair was left out.

#### Primary question: rough patch, map correction

| Strategy | Route cost against no helicopter | In cost units |
|---|---|---|
| fixed look-ahead | −0.71 % [−1.23, −0.14] | −12.9 |
| uncertainty-driven | −0.60 % [−1.19, +0.02] | −11.3 |

Scouting made routes slightly cheaper, by less than 1 % of the reference route's cost. One interval just excludes 0 and the other just includes it, so I do not claim more than "a small benefit, at the edge of what 50 pairs can show". Without a helicopter the rover wasted only 4.27 % against the reference route, so there was little to gain.

#### Secondary results

Route cost against no helicopter:

| Patch | Map correction | Fixed look-ahead | Uncertainty-driven |
|---|---|---|---|
| rough | corrected (primary) | −0.71 % [−1.23, −0.14] | −0.60 % [−1.19, +0.02] |
| landing | corrected | −0.41 % [−0.65, −0.16] | −0.54 % [−0.84, −0.23] |
| rough | uncorrected | +0.67 % [+0.05, +1.35] | +0.70 % [+0.18, +1.30] |
| landing | uncorrected | +0.61 % [+0.28, +0.96] | +0.71 % [+0.37, +1.05] |

**Negative result:** with no map correction, scouting made routes costlier on both patches as run. My explanation, which I have not tested directly: the orbital prior cannot see metre-scale roughness, so unseen ground looks cheaper than any ground that has been scanned, and the rover detours away from the scanned strip. **A check made after the results (section "Check made after the results: grid routes") shows this extra cost depends on how route length is counted on the grid; what holds is that scouting showed no benefit with this planner.**

Uncertainty-driven against fixed look-ahead (corrected): rough +0.11 % [−0.17, +0.41], landing −0.13 % [−0.29, +0.02]. **The two strategies cannot be told apart.** Choosing targets by uncertainty did not beat simply looking 150 m ahead.

Bias-corrected against no map correction, same strategy:

| Patch | No helicopter | Fixed look-ahead | Uncertainty-driven |
|---|---|---|---|
| rough | −0.05 % [−0.39, +0.37] | −1.43 % [−1.94, −0.96] | −1.35 % [−1.95, −0.82] |
| landing | −0.06 % [−0.19, +0.07] | −1.07 % [−1.42, −0.73] | −1.30 % [−1.67, −0.96] |

The correction only matters when there is a helicopter. In the check made after the results the direction of this difference holds but its size does not (see that section).

Means of the other metrics (none / fixed look-ahead / uncertainty-driven). No intervals were computed for these, so no differences are claimed:

| Metric | Rough, corrected | Rough, uncorrected | Landing, corrected | Landing, uncorrected |
|---|---|---|---|---|
| Wasted cost (%) | 4.27 / 3.56 / 3.66 | 4.32 / 4.99 / 5.01 | 2.92 / 2.52 / 2.38 | 2.98 / 3.59 / 3.69 |
| Wasted length (%) | 0.44 / 0.74 / 0.96 | 0.72 / 1.65 / 1.64 | −0.05 / 0.34 / 0.32 | −0.01 / 1.11 / 1.18 |
| Risk exposure at 2/3 of a limit (m) | 70.3 / 63.8 / 66.1 | 67.1 / 74.1 / 74.5 | 0.33 / 0.42 / 0.22 | 0.39 / 0.24 / 0.48 |
| Risk exposure at 1/2 (m) | 219.6 / 205.8 / 204.8 | 216.1 / 212.1 / 215.5 | 3.4 / 3.6 / 3.3 | 3.5 / 4.3 / 3.3 |
| Risk exposure at 5/6 (m) | 13.8 / 13.0 / 13.6 | 12.6 / 15.8 / 16.1 | 0.05 / 0.07 / 0 | 0.07 / 0 / 0.06 |
| Flights per mission | 0 / 10.6 / 9.1 | 0 / 10.6 / 9.5 | 0 / 12.2 / 10.2 | 0 / 12.5 / 10.9 |
| Metres flown | 0 / 1,324 / 1,406 | 0 / 1,358 / 1,500 | 0 / 1,295 / 1,424 | 0 / 1,300 / 1,518 |

- Wasted length can be slightly negative: the reference route is best in cost, not in metres.
- Failures: 0. Hazard entries: 0. **The benchmark therefore says nothing about whether scouting makes the rover safer**, only about route cost. The rover always saw hazards with its own cameras before reaching them.
- On the rough patch one pair's routes crossed the area excluded as a possible DEM artefact (6 of 300 missions).

### Sensitivity runs

One setting changed at a time, rough patch only, the first 15 of the 50 pairs, 1,080 missions. All reached the goal with no hazard entries. These are reported separately from the main benchmark and are not pooled with it. With 15 pairs the intervals are wide, and there are 48 comparisons with no correction, so single intervals that exclude 0 should not be over-read.

| Variant | Bias-corrected: fixed | Bias-corrected: uncertainty | Uncorrected: fixed | Uncorrected: uncertainty |
|---|---|---|---|---|
| baseline (first 15 pairs of the main run) | −0.80 [−2.01, +0.79] | −0.31 [−1.63, +1.32] | +0.74 [−0.25, +1.99] | +1.19 [+0.17, +2.55] |
| roughness limit 0.05 m (baseline 0.10) | −1.36 [−2.55, −0.15] | −1.17 [−2.52, +0.25] | +0.70 [−0.36, +1.84] | +1.14 [−0.28, +2.57] |
| roughness limit 0.20 m | −0.44 [−1.36, +0.56] | −0.40 [−1.24, +0.50] | +0.18 [−0.28, +0.60] | +0.46 [+0.01, +0.92] |
| landing slope limit 5° (baseline 10°) | +0.66 [−0.94, +2.68] | −0.17 [−1.12, +1.05] | +0.27 [−0.73, +1.49] | +0.80 [−0.09, +1.90] |
| landing slope limit 15° | −0.65 [−1.87, +0.79] | −0.77 [−2.07, +0.92] | +0.58 [−0.38, +1.66] | +0.66 [−0.32, +1.93] |
| pad radius 1 m (baseline 2 m) | −0.49 [−1.77, +1.11] | −0.52 [−1.73, +1.02] | +0.70 [−0.25, +1.75] | +0.78 [−0.19, +1.97] |
| pad radius 5 m | +0.18 [−0.94, +1.55] | −0.31 [−1.33, +1.02] | +1.71 [+0.23, +3.70] | +0.49 [−0.41, +1.65] |
| scan half-width 20 m (baseline 10 m) | −1.75 [−2.83, −0.41] | −1.12 [−2.57, +0.65] | +1.10 [−0.07, +2.47] | +0.73 [−0.15, +1.60] |
| uniform starting uncertainty | −0.80 [−2.01, +0.79] | −0.31 [−1.63, +1.32] | +0.74 [−0.25, +1.99] | +1.34 [+0.28, +2.70] |
| simulated prior, seed 0 (baseline: real CTX) | −1.44 [−2.25, −0.70] | −0.75 [−1.46, −0.09] | +1.13 [+0.28, +2.02] | +1.43 [+0.72, +2.19] |
| simulated prior, seed 1 | −1.00 [−1.67, −0.37] | −1.12 [−1.72, −0.57] | +0.46 [+0.01, +0.90] | +0.58 [+0.07, +1.15] |
| simulated prior, seed 2 | −1.78 [−2.58, −1.02] | −1.32 [−1.85, −0.82] | +0.83 [+0.21, +1.39] | +0.66 [+0.10, +1.21] |
| simulated prior, seed 0, block noise 0.5 m (baseline 0.02) | −1.54 [−2.58, −0.53] | −1.01 [−1.94, −0.01] | +0.90 [−0.11, +1.91] | +0.88 [−0.35, +2.10] |

What I read from this:

- The direction of the main result holds in 46 of 48 comparisons: scouting is costlier with no map correction in all 24, and cheaper with map correction in 22 of 24.
- The two exceptions are fixed look-ahead with stricter landing rules (slope 5°, pad radius 5 m). There the helicopter found fewer places to land and flew about 7 times per mission instead of about 11. Both intervals include 0.
- No variant is clearly different from the baseline: every interval overlaps the baseline's.
- The simulated prior gives the same signs on all three seeds, so the result does not depend on using the real CTX map.
- Uniform starting uncertainty changes almost nothing. Fixed look-ahead and the rover alone do not use uncertainty at all, so their rows equal the baseline.
- The risk-exposure threshold (1/2, 2/3, 5/6 of a limit) is a re-scoring of the main run; see the table above.

Choices made after the main result was seen but before any sensitivity run: block noise 0.5 m, three seeds for the simulated prior, both map settings on every variant.

### Experiment 2: when does scouting pay off? (run 2026-11-27)

**This experiment was designed after seeing the main benchmark above**, because of its result: a small benefit, and a rover that always saw trouble in time with its own cameras. The plan (hypothesis, measure, test, reporting) was written into the project notes before any of its missions was run. It is reported separately and is not pooled with the main benchmark.

**Hypothesis:** the benefit of scouting grows as the rover's own sensing radius shrinks.

**Design:** the rover's sensing radius is 15 m (the main benchmark itself, reused, not rerun), 10 m or 5 m. Everything else is as in the main benchmark: both patches, the same 50 start/goal pairs, three strategies, both map settings, the same measure. 1,200 new missions; all reached the goal and none entered a hazard, so no pair was left out.

Route cost against no helicopter (negative = scouting made the route cheaper):

| Patch | Map correction | Strategy | 15 m | 10 m | 5 m |
|---|---|---|---|---|---|
| rough | corrected (primary) | fixed look-ahead | −0.71 % [−1.23, −0.14] | −0.92 % [−1.72, −0.03] | −1.52 % [−2.56, −0.50] |
| rough | corrected (primary) | uncertainty-driven | −0.60 % [−1.19, +0.02] | −0.99 % [−1.65, −0.35] | −1.35 % [−2.20, −0.52] |
| landing | corrected | fixed look-ahead | −0.41 % [−0.65, −0.16] | −0.69 % [−0.97, −0.39] | −1.11 % [−1.38, −0.82] |
| landing | corrected | uncertainty-driven | −0.54 % [−0.84, −0.23] | −0.73 % [−1.09, −0.37] | −1.28 % [−1.61, −0.95] |
| rough | uncorrected | fixed look-ahead | +0.67 % [+0.05, +1.35] | +0.54 % [+0.03, +1.08] | +0.21 % [−0.66, +1.07] |
| rough | uncorrected | uncertainty-driven | +0.70 % [+0.18, +1.30] | +0.62 % [+0.06, +1.22] | +0.57 % [−0.48, +1.59] |
| landing | uncorrected | fixed look-ahead | +0.61 % [+0.28, +0.96] | +0.60 % [+0.20, +1.00] | +0.41 % [−0.01, +0.86] |
| landing | uncorrected | uncertainty-driven | +0.71 % [+0.37, +1.05] | +0.57 % [+0.20, +0.95] | +0.54 % [+0.14, +0.95] |

**The planned test:** for each pair, the benefit at 5 m minus the benefit at 15 m (below 0 = more benefit at 5 m). The hypothesis counts as supported for a strategy if the interval lies below 0. The test is the rough patch with map correction; two strategies are two tests, with no correction for that.

| Patch | Map correction | Fixed look-ahead | Uncertainty-driven |
|---|---|---|---|
| rough | corrected (**the test**) | −0.81 % [−1.73, +0.10] | −0.75 % [−1.35, −0.24] |
| landing | corrected | −0.70 % [−1.02, −0.40] | −0.75 % [−1.12, −0.36] |
| rough | uncorrected | −0.46 % [−1.16, +0.16] | −0.13 % [−0.96, +0.60] |
| landing | uncorrected | −0.20 % [−0.53, +0.13] | −0.17 % [−0.52, +0.19] |

What this shows:

- **With map correction the benefit about doubles from 15 m to 5 m**, step by step, on both patches: from 0.6–0.7 % to 1.4–1.5 % on the rough patch and from 0.4–0.5 % to 1.1–1.3 % on the landing patch.
- **The planned test supports the hypothesis for one of the two strategies.** Uncertainty-driven: supported. Fixed look-ahead: the estimate is the same size, but its interval just includes 0, so by the rule fixed in advance it is not supported. On the landing patch (secondary) both intervals lie below 0.
- **It is still a small effect:** 1.5 % of route cost at most, at a sensing radius of two rover lengths.
- **With no map correction scouting shows no benefit at any radius**, and no clear change with radius.
- **The two strategies still cannot be told apart** at any radius.
- **Still nothing on safety:** no failure and no hazard entry at any radius. A rover that replans at every step stops in front of any hazard it sees, even 5 m away.
- A shorter-sighted rover wastes more on its own: without a helicopter, cost above the reference route rises from 4.3 % (15 m) to 5.0 % (10 m) and 6.4 % (5 m) on the rough patch with map correction (means, no intervals).

**Check with straightened routes** (20 moves; see the next section for what that means and its cautions), map correction: rough fixed −0.68 / −1.00 / −1.86 %, rough uncertainty −0.53 / −1.05 / −1.84 %, landing fixed −0.47 / −0.74 / −1.46 %, landing uncertainty −0.49 / −0.69 / −1.43 % at 15 / 10 / 5 m. Same picture, slightly larger at 5 m. Uncorrected planner, straightened: between −0.60 and +0.04 %; 10 of 12 intervals include 0.

`scripts/run_experiment2.sh`, then `python scripts/analyze_experiment2.py` → `results/benchmark/experiment2.txt`; per-radius summaries and checks in `results/benchmark/exp2_sensor_*/summary.txt` and `staircase.txt`.

### Check made after the results: grid routes (2026-11-27)

**This check was not in the analysis plan. It was made after all results above were known**, when a display fault in the Gazebo demo raised the question. The tables above are the benchmark as planned and run; nothing in them was changed.

The simulated rover moves between neighbouring cells, so every route is made of stretches in 8 directions: a staircase, up to 8.2 % longer than the straight line it stands for. Driven routes and reference routes share this, but not necessarily by the same amount. To see whether the results depend on it, every route was cut into stretches of 10, 20 or 40 moves and each stretch was counted at its straight-line length (same mean cost per metre); then the same paired analysis was repeated. Grid length exceeds straightened length by 2.4–4.1 % for the reference routes.

Two cautions. Straightened routes are estimates: they were not driven or checked for hazards. And straightening removes real small detours along with the staircase, more so with longer stretches; it cannot tell the two apart.

Route cost against no helicopter, straightened over 10 / 20 / 40 moves:

| Patch | Map correction | Strategy | As run | 10 moves | 20 moves | 40 moves |
|---|---|---|---|---|---|---|
| rough | corrected (primary) | fixed look-ahead | −0.71 % [−1.23, −0.14] | −0.63 % [−1.22, −0.02] | −0.68 % [−1.28, −0.06] | −0.71 % [−1.31, −0.09] |
| rough | corrected (primary) | uncertainty-driven | −0.60 % [−1.19, +0.02] | −0.53 % [−1.17, +0.13] | −0.53 % [−1.17, +0.14] | −0.56 % [−1.21, +0.11] |
| landing | corrected | fixed look-ahead | −0.41 % [−0.65, −0.16] | −0.55 % [−0.87, −0.21] | −0.47 % [−0.82, −0.08] | −0.48 % [−0.85, −0.08] |
| landing | corrected | uncertainty-driven | −0.54 % [−0.84, −0.23] | −0.56 % [−0.97, −0.14] | −0.49 % [−0.93, −0.03] | −0.49 % [−0.95, −0.00] |
| rough | uncorrected | fixed look-ahead | +0.67 % [+0.05, +1.35] | +0.18 % [−0.41, +0.81] | −0.04 % [−0.57, +0.54] | −0.26 % [−0.75, +0.27] |
| rough | uncorrected | uncertainty-driven | +0.70 % [+0.18, +1.30] | +0.16 % [−0.36, +0.72] | −0.12 % [−0.60, +0.39] | −0.31 % [−0.76, +0.17] |
| landing | uncorrected | fixed look-ahead | +0.61 % [+0.28, +0.96] | −0.12 % [−0.45, +0.24] | −0.26 % [−0.60, +0.09] | −0.38 % [−0.72, −0.03] |
| landing | uncorrected | uncertainty-driven | +0.71 % [+0.37, +1.05] | +0.09 % [−0.27, +0.46] | −0.06 % [−0.43, +0.31] | −0.22 % [−0.61, +0.16] |

Bias-corrected against no map correction, same strategy:

| Patch | Strategy | As run | 10 moves | 20 moves | 40 moves |
|---|---|---|---|---|---|
| rough | no helicopter | −0.05 % [−0.39, +0.37] | −0.06 % [−0.42, +0.33] | −0.04 % [−0.37, +0.31] | −0.00 % [−0.32, +0.34] |
| rough | fixed look-ahead | −1.43 % [−1.94, −0.96] | −0.87 % [−1.38, −0.39] | −0.69 % [−1.19, −0.21] | −0.45 % [−0.95, +0.03] |
| rough | uncertainty-driven | −1.35 % [−1.95, −0.82] | −0.75 % [−1.34, −0.19] | −0.45 % [−1.02, +0.10] | −0.25 % [−0.82, +0.28] |
| landing | no helicopter | −0.06 % [−0.19, +0.07] | −0.20 % [−0.36, −0.04] | −0.16 % [−0.35, +0.01] | −0.13 % [−0.33, +0.06] |
| landing | fixed look-ahead | −1.07 % [−1.42, −0.73] | −0.63 % [−1.00, −0.24] | −0.37 % [−0.75, +0.02] | −0.23 % [−0.59, +0.16] |
| landing | uncertainty-driven | −1.30 % [−1.67, −0.96] | −0.85 % [−1.24, −0.46] | −0.60 % [−0.99, −0.20] | −0.40 % [−0.78, +0.01] |

What holds and what does not:

- **Holds: the small benefit of scouting with map correction.** Same sign and nearly the same size on both patches at every stretch length.
- **Holds: the two strategies cannot be told apart** (uncertainty-driven against fixed look-ahead, corrected: rough +0.10 to +0.16 %, landing −0.01 to −0.03 %, every interval includes 0).
- **Does not hold: "scouting makes routes costlier with no map correction".** Straightened, the differences lie between −0.38 and +0.18 % and 11 of 12 intervals include 0. With this planner the scouted routes are about 1 % longer on the grid than the unscouted ones; whether that is staircase or real small detours, this check cannot say. What can be said: with no map correction scouting showed no benefit.
- **Holds in direction, not in size: with a helicopter, map correction gives cheaper routes than the uncorrected one.** The sign is the same in all 12 comparisons, but the difference shrinks from 1.1–1.4 % as run to 0.2–0.9 %, and 6 of the 12 intervals include 0 (all four at 40 moves). Without a helicopter the two map settings stay about equal.

Made with `scripts/check_staircase.py`, a script of that time; the revised model drives straight legs itself, so the script is gone from the present code.

### Limits

- Scans and rover cameras see the terrain perfectly. A real helicopter would build its map from stereo images with height errors.
- The effects are small (under 1 % of route cost in the main run) and the rover was never blocked or endangered in these missions, so the benchmark cannot show the cases where scouting should matter most: dead ends and hazards the rover finds late.
- Two patches of one crater, 1–1.5 km routes, one helicopter model with several assumed numbers (speed, recharge rate, landing limits, scan width).
- The truth (HiRISE) and the prior (CTX) maps are not fully independent: the HiRISE mosaic was fitted to the CTX one.
- Sensitivity runs change one setting at a time and cannot show interactions.
- Routes follow the grid's 8 directions; see "Check made after the results: grid routes".

The first run was made with the code as it stood on 2026-11-24 and 2026-11-27 (see the repository's history); the present code gives the numbers of the main text.
