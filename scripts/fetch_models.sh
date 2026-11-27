#!/usr/bin/env bash
# Download NASA/JPL's Perseverance and Ingenuity 3D models (URDF + meshes, 67 MB unpacked)
# into data/models/m2020-urdf-models. They are not committed: NASA/JPL's repository has no
# license file. Credit and terms: docs/DATA.md.
set -euo pipefail

COMMIT="c422fc6d96f2684521fb64049448d611e670f140"  # github.com/nasa-jpl/m2020-urdf-models, main on 2022-09-20
OUT="data/models/m2020-urdf-models"

if [ -d "$OUT" ]; then
    echo "$OUT already exists; delete it to download again."
else
    mkdir -p "$OUT"
    curl -L --fail "https://github.com/nasa-jpl/m2020-urdf-models/archive/$COMMIT.tar.gz" | tar -xz --strip-components=1 -C "$OUT"
fi

du -sh "$OUT"
ls "$OUT"
