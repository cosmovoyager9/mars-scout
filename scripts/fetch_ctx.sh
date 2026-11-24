#!/usr/bin/env bash
# Download the Mars 2020 CTX DEM mosaic (20 m/pixel, 90,345,300 bytes, public domain)
# and reproject it onto the HiRISE mosaic's map grid at 20 m, aligned with the landing patch.
# Source, license, citation: docs/DATA.md. Used by scripts/pick_rough_patch.py.
set -euo pipefail

URL="https://planetarymaps.usgs.gov/mosaic/mars2020_trn/CTX/ScienceInvestigationMaps_JPL/M20_JezeroCrater_CTXDEM_20m.tif"
RAW="data/raw/ctx/M20_JezeroCrater_CTXDEM_20m.tif"
OUT="data/raw/ctx/ctx_on_hirise_grid_20m.tif"
# HiRISE mosaic projection (equirectangular, true scale at the equator)
SRS="+proj=eqc +lat_ts=0 +lat_0=0 +lon_0=0 +x_0=0 +y_0=0 +R=3396190 +units=m +no_defs"
# HiRISE mosaic extent, shrunk inward to whole 20 m cells counted from the landing-patch corner
EXTENT=(4577385 1085145 4598765 1106605)  # xmin ymin xmax ymax

mkdir -p "$(dirname "$RAW")"
if [ -f "$RAW" ]; then
    echo "$RAW already exists; delete it to download again."
else
    curl -sSL --fail -o "$RAW" "$URL"
fi
gdalwarp -q -overwrite -t_srs "$SRS" -te "${EXTENT[@]}" -tr 20 20 -r bilinear "$RAW" "$OUT"
gdalinfo -stats "$OUT" | grep -E "Size is|STATISTICS_M|VALID_PERCENT"
