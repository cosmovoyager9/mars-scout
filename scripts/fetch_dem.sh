#!/usr/bin/env bash
# Cut a 2 km x 2 km piece of the USGS HiRISE DTM mosaic (Jezero, 1 m/pixel)
# around the Perseverance landing site, reading only that part of the online file.
# Optional arguments pick another window: OUT ULX ULY LRX LRY (map metres).
# Cost: the file stores whole 21400-pixel rows, so a 2 km crop downloads ~170 MB.
# Source, license, citation: docs/DATA.md. Requires GDAL (sudo apt install gdal-bin).
set -euo pipefail

URL="https://asc-pds-services.s3.us-west-2.amazonaws.com/mosaic/mars2020_trn/HiRISE/JEZ_hirise_soc_006_DTM_MOLAtopography_DeltaGeoid_1m_Eqc_latTs0_lon0_blend40.tif"
# Default: landing patch. Map metres: upper-left x, upper-left y, lower-right x, lower-right y
OUT="${1:-data/raw/jezero_landing_2km.tif}"
if [ $# -eq 5 ]; then
    WINDOW=("$2" "$3" "$4" "$5")
else
    WINDOW=(4589825 1094025 4591825 1092025)
fi

mkdir -p "$(dirname "$OUT")"
if [ -f "$OUT" ]; then
    echo "$OUT already exists; delete it to download again."
else
    gdal_translate -projwin "${WINDOW[@]}" "/vsicurl/$URL" "$OUT"
fi

ls -lh "$OUT"
gdalinfo -stats "$OUT" | grep -E "Size is|Pixel Size|STATISTICS_M|VALID_PERCENT"
