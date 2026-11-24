# mars-scout

Active aerial scouting for a Mars helicopter + rover team, simulated on real Jezero crater terrain.
A helicopter scouts ahead so the rover reaches its goal faster and with fewer risky events.
Design: [`docs/DESIGN.md`](docs/DESIGN.md). Data sources and licenses: [`docs/DATA.md`](docs/DATA.md).

Work in progress: terrain, traversability, belief, A* and D* Lite planners, a mission loop with replanning, the helicopter model and aerial scans are done; scouting strategies and the benchmark come next.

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
```

## Run

```bash
python scripts/run_mission.py --patch landing   # one mission, picture in results/
python scripts/patch_stats.py                   # slope and hazard statistics per patch
python scripts/prior_stats.py                   # how wrong the prior is
python scripts/ctx_error.py                     # how wrong the real CTX DEM is (needs fetch_ctx.sh)
python scripts/ctx_as_prior.py                  # the real CTX DEM as the rover's prior vs. the simulated prior
```

## Layout

| Folder | Contents |
|---|---|
| `src/marsscout/` | Core library: pure Python, no ROS |
| `tests/` | pytest tests |
| `configs/` | YAML settings (seed, limits, prior, mission) |
| `scripts/` | Data preparation, statistics, mission runs |
| `docs/` | Design, data notes, figures |
