#!/usr/bin/env bash
# Fetch and prepare all terrain data: the three HiRISE patches and the CTX DEM.
# Downloads about 600 MB (docs/DATA.md). Requires GDAL.
set -euo pipefail

patch() {
    bash scripts/fetch_dem.sh "data/raw/jezero_$1_2km.tif" "${@:2}"
    python scripts/prepare_dem.py "data/raw/jezero_$1_2km.tif" "data/processed/jezero_$1.npz"
}

mkdir -p data/processed
patch landing 4589825 1094025 4591825 1092025
patch rough 4581325 1096525 4583325 1094525
patch rugged 4579325 1097525 4581325 1095525
bash scripts/fetch_ctx.sh
python scripts/prepare_ctx_prior.py
