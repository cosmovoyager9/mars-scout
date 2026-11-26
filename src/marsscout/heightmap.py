"""Terrain as a simulator heightmap: a 16-bit image and the east-north-up frame it sits in.

World frame: x east, y north, z up, in metres. The origin is the middle pixel of the heightmap
(Gazebo anchors a heightmap there), and z = 0 is the terrain's lowest point.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from marsscout.terrain import Terrain

PIXEL_MAX = 65535


@dataclass(frozen=True)
class Heightmap:
    """pixels[row, col], row 0 north; one pixel per terrain cell, padded south and east to a square."""

    pixels: np.ndarray  # uint16, side 2^n + 1 (what Gazebo's terrain renderer needs)
    cell_m: float
    z0_m: float  # DEM height that became z = 0
    relief_m: float  # DEM height range, spread over pixel values 0..65535

    @property
    def side_m(self) -> float:
        """Distance between the first and last pixel of a row."""
        return (len(self.pixels) - 1) * self.cell_m

    def to_world(self, row: float, col: float) -> tuple[float, float]:
        middle = (len(self.pixels) - 1) / 2
        return (col - middle) * self.cell_m, (middle - row) * self.cell_m

    def to_grid(self, x: float, y: float) -> tuple[float, float]:
        middle = (len(self.pixels) - 1) / 2
        return middle - y / self.cell_m, middle + x / self.cell_m

    def z(self) -> np.ndarray:
        """World heights the pixels stand for."""
        return self.pixels * (self.relief_m / PIXEL_MAX)


def from_terrain(terrain: Terrain) -> Heightmap:
    rows, cols = terrain.shape
    side = 2 ** int(np.ceil(np.log2(max(rows, cols) - 1))) + 1
    # Repeating the edge keeps the padding from adding a cliff next to the real terrain.
    padded = np.pad(terrain.height, ((0, side - rows), (0, side - cols)), mode="edge")
    z0, relief = float(padded.min()), float(np.ptp(padded))
    pixels = np.round((padded - z0) / relief * PIXEL_MAX).astype(np.uint16)
    return Heightmap(pixels=pixels, cell_m=terrain.cell_m, z0_m=z0, relief_m=relief)

