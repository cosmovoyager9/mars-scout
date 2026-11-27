"""Check the Gazebo helicopter: does it stay exactly where it is put, also with its rotors turning?

    python scripts/check_helicopter.py

Runs Gazebo without a window. Needs the model from scripts/make_helicopter_model.py.
"""

from __future__ import annotations

import tempfile
from pathlib import Path

import gz_tools
import numpy as np
import yaml

MODEL = Path("data/models/helicopter").resolve()
HOVER_S = 20.0
TARGET = (12.0, -7.0, 5.0)  # x, y, z in metres
YAW = 0.6

WORLD = f"""<?xml version="1.0"?>
<sdf version="1.11"><world name="hover">
  <gravity>0 0 -3.71</gravity>
  {gz_tools.FAST}
  <include><uri>file://{MODEL}</uri><pose>0 0 0 0 0 0</pose></include>
</world></sdf>"""


def offset(found: dict, target: tuple[float, float, float]) -> float:
    position = found["helicopter"]["position"]
    return float(np.linalg.norm([position.get(k, 0.0) - t for k, t in zip("xyz", target)]))


def main() -> None:
    cfg = yaml.safe_load(Path("configs/gazebo_helicopter.yaml").read_text(encoding="utf-8"))
    with tempfile.NamedTemporaryFile("w", suffix=".sdf") as world:
        world.write(WORLD)
        world.flush()
        with gz_tools.server(world.name):
            now, found = gz_tools.wait_until("hover", HOVER_S)
            print(
                f"left alone for {now:.1f} s with gravity on in the world: "
                f"{1000 * offset(found, (0, 0, 0)):.2f} mm from where it started"
            )

            gz_tools.set_pose("hover", "helicopter", *TARGET, YAW)
            for rotor, spin in (
                ("rotor_top", cfg["rotor_spin_rad_s"]),
                ("rotor_bottom", -cfg["rotor_spin_rad_s"]),
            ):
                gz_tools.publish(
                    f"/model/helicopter/joint/{rotor}_joint/cmd_vel", "gz.msgs.Double", f"data: {spin}"
                )
            start, _ = gz_tools.poses("hover")
            now, found = gz_tools.wait_until("hover", start + HOVER_S)
            q = found["helicopter"]["orientation"]
            yaw = 2 * np.arctan2(q.get("z", 0.0), q.get("w", 1.0))
            print(
                f"put at {TARGET} m facing {YAW} rad, rotors turning at +-{cfg['rotor_spin_rad_s']} rad/s "
                f"for {now - start:.1f} s: "
                f"{1000 * offset(found, TARGET):.2f} mm from the target, facing {yaw:.4f} rad"
            )


if __name__ == "__main__":
    main()
