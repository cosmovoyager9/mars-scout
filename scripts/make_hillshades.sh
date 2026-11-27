#!/usr/bin/env bash
# Shaded-relief pictures of the HiRISE patches (light from the north-west, GDAL's default),
# shrunk to 1000 x 1000 pixels. Needs the crops from fetch_dem.sh.
set -euo pipefail

for patch in landing rough rugged; do
    shade="$(mktemp --suffix=.tif)"
    gdaldem hillshade -q "data/raw/jezero_${patch}_2km.tif" "$shade"
    gdal_translate -q -of PNG -outsize 1000 1000 "$shade" "docs/figures/${patch}_hillshade.png"
    rm -f "$shade" "docs/figures/${patch}_hillshade.png.aux.xml"
    echo "wrote docs/figures/${patch}_hillshade.png"
done
