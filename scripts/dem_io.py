"""Read GeoTIFF DEMs through the GDAL command-line tools (keeps GDAL out of the core library)."""

from __future__ import annotations

import json
import subprocess
import tempfile
from pathlib import Path

import numpy as np

MARS_R_M = 3396190.0  # sphere radius used by both mosaics' projections


def gdal_info(path: Path) -> dict:
    out = subprocess.run(["gdalinfo", "-json", str(path)], check=True, capture_output=True, text=True).stdout
    return json.loads(out)


def read_dem(path: Path) -> np.ndarray:
    """Heights as float64, row 0 = north. NoData stays as GDAL's huge negative marker."""
    cols, rows = gdal_info(path)["size"]
    with tempfile.TemporaryDirectory() as tmp:
        raw = Path(tmp) / "dem.bin"
        subprocess.run(
            ["gdal_translate", "-q", "-of", "ENVI", "-ot", "Float32", str(path), str(raw)], check=True
        )
        return np.fromfile(raw, dtype="<f4").reshape(rows, cols).astype(np.float64)


def map_m_to_deg(map_m: float) -> float:
    """Map metres to degrees of latitude or longitude (equirectangular, true scale at the equator)."""
    return float(np.degrees(map_m / MARS_R_M))


def slope_deg(height: np.ndarray, cell_x_m: float, cell_y_m: float) -> np.ndarray:
    """Slope on non-square cells (the core library's version assumes square cells)."""
    d_rows, d_cols = np.gradient(height, cell_y_m, cell_x_m)
    return np.degrees(np.arctan(np.hypot(d_rows, d_cols)))
