"""Turn the real CTX DEM into the rover's prior height map for each patch.

The patch's CTX cells (20 m) are shifted by their mean offset to HiRISE (a uniform shift
changes no slope) and interpolated onto the HiRISE pixel grid, then saved in the same .npz
format as the truth, so marsscout.terrain.load_dem puts both on the same 1 m grid.
Needs the files from fetch_dem.sh, fetch_ctx.sh and prepare_dem.py.

    python scripts/prepare_ctx_prior.py
"""

from __future__ import annotations

import numpy as np
from ctx_error import BLOCK, WINDOWS, ctx_and_hirise_blocks

from marsscout.belief import upsample


def main() -> None:
    for name in WINDOWS:
        ctx, blocks = ctx_and_hirise_blocks(name)
        offset = float((ctx - blocks).mean())
        shape = (ctx.shape[0] * BLOCK, ctx.shape[1] * BLOCK)
        truth = np.load(f"data/processed/jezero_{name}.npz")
        out = f"data/processed/jezero_{name}_ctx.npz"
        np.savez_compressed(
            out,
            height=upsample(ctx - offset, BLOCK, shape).astype(np.float32),
            cell_x_m=truth["cell_x_m"],
            cell_y_m=truth["cell_y_m"],
            offset_removed_m=offset,
        )
        print(f"{out}: {shape[0]} x {shape[1]} pixels, offset removed {offset:+.2f} m")


if __name__ == "__main__":
    main()
