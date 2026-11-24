# mars-scout

Active aerial scouting for a Mars helicopter + rover team, simulated on real Jezero crater terrain.
A helicopter scouts ahead so the rover reaches its goal faster and with fewer risky events.
Design: [`docs/DESIGN.md`](docs/DESIGN.md). Data sources and licenses: [`docs/DATA.md`](docs/DATA.md).

Work in progress: terrain, traversability, belief, A* and D* Lite planners, a mission loop with replanning, the helicopter, three scouting strategies and the benchmark runner with its metrics are done; the full benchmark run and its plots come next.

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
python scripts/run_benchmark.py --name main     # all pairs x strategies x planners, one at a time (about 2 hours)
python scripts/summarize_benchmark.py --name main   # paired differences with confidence intervals, all metrics
python scripts/patch_stats.py                   # slope and hazard statistics per patch
python scripts/prior_stats.py                   # how wrong the prior is (real CTX and simulated)
python scripts/ctx_error.py                     # how wrong the real CTX DEM is (needs fetch_ctx.sh)
```

## Layout

| Folder | Contents |
|---|---|
| `src/marsscout/` | Core library: pure Python, no ROS |
| `tests/` | pytest tests |
| `configs/` | YAML settings (seed, limits, prior, mission) |
| `scripts/` | Data preparation, statistics, mission runs |
| `docs/` | Design, data notes, figures |
