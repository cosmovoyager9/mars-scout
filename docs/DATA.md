# Terrain data

Nothing under `data/` is committed. Every file can be rebuilt with the scripts below.

## Truth terrain: HiRISE DTM mosaic, Jezero crater

- **Product:** Mars 2020 Terrain Relative Navigation HiRISE DTM Mosaic (USGS Astrogeology, 2020), https://astrogeology.usgs.gov/search/map/mars_2020_terrain_relative_navigation_hirise_dtm_mosaic
- **File:** `JEZ_hirise_soc_006_DTM_MOLAtopography_DeltaGeoid_1m_Eqc_latTs0_lon0_blend40.tif` (GeoTIFF, 32-bit, 1 m/pixel, 21400 × 21488 pixels, 1.8 GB).
- **Use terms:** no access constraints; "please cite authors"; provided without warranty.
- **Cite:** Fergason, R. L., et al. (2020), Mars 2020 Terrain Relative Navigation Flight Product Generation, 51st LPSC. McEwen, A. S., et al. (2007), JGR 112, E05S04, doi:10.1029/2005JE002605. Dataset doi:10.5066/P9REJ9JN.
- **Projection:** equirectangular, true scale at the equator (`lat_ts=0`), Mars sphere 3,396,190 m. At Jezero a 1 m map pixel is cos(18.4°) ≈ 0.949 m wide on the ground, so a 2000 × 2000 pixel crop covers 1.90 km × 2.00 km.

We use two 2000 × 2000 pixel crops, cut straight from the online file with GDAL:

| Patch | Window (`-projwin ulx uly lrx lry`, map m) | Centre | Command |
|---|---|---|---|
| landing | `4589825 1094025 4591825 1092025` | 18.4400° N, 77.4500° E | `bash scripts/fetch_dem.sh` |
| rough | `4581325 1096525 4583325 1094525` | 18.4822° N, 77.3066° E | `bash scripts/fetch_dem.sh data/raw/jezero_rough_2km.tif 4581325 1096525 4583325 1094525` |

The online file stores whole 21400-pixel rows without overviews, so each 2 km crop transfers ~170 MB.

Then convert each crop for the core library (heights + true pixel size; `marsscout.terrain.load_dem` resamples to square cells):

    python scripts/prepare_dem.py data/raw/jezero_landing_2km.tif data/processed/jezero_landing.npz
    python scripts/prepare_dem.py data/raw/jezero_rough_2km.tif data/processed/jezero_rough.npz

## How the patches were chosen

- **Landing:** by location only: centred near the Perseverance landing site (ground the real rover drove on).
- **Rough:** by a fixed rule on the CTX DEM (below), so the choice doesn't depend on looking at images or on simulation results. Every 2 km window on a 500 m step (aligned with the landing patch, fully inside the HiRISE mosaic, fully valid, not overlapping the landing patch) is scored by the 95th-percentile slope after removing the window's best-fit plane. The pick is the window closest to the 90th percentile of all scores: clearly rough, but not the extreme windows dominated by one huge feature. The first version of the rule scored plain p95 slope; it was revised once, before rescoring, because its pick sat on one large regional slope. `python scripts/pick_rough_patch.py` reproduces the scores (`results/rough_patch_windows.csv`) and the map below.

![Candidate windows on the CTX DEM](figures/rough_patch_candidates.png)

The grey box is the first rule's pick, which was rejected.

The two patches as shaded relief (HiRISE, 1 m; `bash scripts/make_hillshades.sh`). Landing patch first, then the rough patch:

![Landing patch, shaded relief](figures/landing_hillshade.png)

![Rough patch, shaded relief](figures/rough_hillshade.png)

## Overview data for the rule and the prior: CTX DEM mosaic

- **Product:** Mars 2020 Science Investigation CTX DEM Mosaic (USGS Astrogeology / PDS, 2021), 20 m/pixel, public domain, cite authors. https://astrogeology.usgs.gov/search/map/mars_2020_science_investigation_ctx_dem_mosaic
- **File:** `M20_JezeroCrater_CTXDEM_20m.tif` (90,345,300 bytes), fetched and reprojected onto the HiRISE grid by `bash scripts/fetch_ctx.sh`. Its projection is true scale at 18.4663° N (from `gdalinfo`).
- **Cite:** Mangold et al. (2021) Science, doi:10.1126/science.abl4051; Fergason et al. (2020) LPSC; Malin et al. (2007) JGR 112, E05S04, doi:10.1029/2006JE002808.
- **Use:** it is the rover's prior map (`python scripts/prepare_ctx_prior.py` cuts each patch, removes its mean offset to HiRISE and writes `data/processed/jezero_<patch>_ctx.npz`), the basis for the simulated prior's noise (`scripts/ctx_error.py`), and the overview for the rough-patch rule.
- **Not independent of the truth:** the HiRISE mosaic was aligned to the CTX base (Kirk et al. 2020, Sec. 3), so the two share their overall position and tilt.

## Fallback

`marsscout.terrain.synthetic()` makes Mars-like test terrain (rolling relief, craters, rocks) from a seed. Used by the tests; headline results use the DEM.
