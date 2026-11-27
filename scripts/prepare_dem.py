"""Convert a HiRISE GeoTIFF crop into the .npz file that marsscout.terrain.load_dem reads.

    python scripts/prepare_dem.py data/raw/jezero_landing_2km.tif data/processed/jezero_landing.npz

Heights are stored unchanged, with the true ground size of a pixel: the mosaic is
true-scale at the equator, so at Jezero a 1 m map pixel is only cos(latitude) m wide.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from dem_io import gdal_info, map_m_to_deg, read_dem

NODATA_BELOW = -1e30  # GDAL's NoData marker is about -3.4e38


def main(tif_path: str, npz_path: str) -> None:
    tif, out = Path(tif_path), Path(npz_path)
    height = read_dem(tif)
    if (height < NODATA_BELOW).any():
        sys.exit(f"{tif} has NoData pixels; pick a fully valid crop")

    origin_x, _, _, origin_y, _, _ = gdal_info(tif)["geoTransform"]
    rows, cols = height.shape
    lat = map_m_to_deg(origin_y - rows / 2)
    lon = map_m_to_deg(origin_x + cols / 2)
    cell_x_m = float(np.cos(np.radians(lat)))

    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out,
        height=height.astype(np.float32),
        cell_x_m=cell_x_m,
        cell_y_m=1.0,
        centre_lat=lat,
        centre_lon=lon,
        source=str(tif),
    )
    print(
        f"{out}: {rows} x {cols} pixels of {cell_x_m:.4f} x 1.0 m, centre {lat:.4f} N {lon:.4f} E, "
        f"heights {height.min():.1f} to {height.max():.1f} m"
    )


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
