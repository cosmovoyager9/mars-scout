"""Build the Gazebo helicopter: NASA/JPL's Ingenuity shapes, moved kinematically.

    bash scripts/fetch_models.sh                # NASA's model, once
    python scripts/make_helicopter_model.py     # writes data/models/helicopter/model.sdf

The helicopter does not fly by physics (an approved simplification): gravity is off for it, it
has no collision shapes, and it stays wherever it is put (Gazebo's set_pose service). Only the
two rotors move, for looks. The model's origin is at the feet, so pose z = ground height when landed.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import nasa_urdf
import numpy as np
import yaml

NASA = Path("data/models/m2020-urdf-models/mhs/MHS.urdf")
MOVING = {"MHS_TopBlades_v16": "rotor_top", "MHS_BottomBlades_v16": "rotor_bottom"}
# Moment of inertia (kg m2) given to the body so that spinning the rotors up cannot turn it:
# with its real inertia it slowly spun the other way (measured), which a placed body must not do.
UNTURNABLE = 1e6


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/gazebo_helicopter.yaml")
    parser.add_argument("--out", default="data/models/helicopter")
    args = parser.parse_args()
    cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    out = Path(args.out)

    parts, joints = nasa_urdf.read(NASA, "Body_MHS_MainBody_v16", "body", MOVING, {})
    feet = parts["body"].low[2]  # the legs' lowest point, below NASA's origin
    body = ""
    for part in parts.values():
        part.origin[2, 3] -= feet
        if part.name == "body":
            mass, inertia = cfg["total_mass_kg"] - 2 * cfg["rotor_mass_kg"], np.full(3, UNTURNABLE)
        else:
            mass = cfg["rotor_mass_kg"]
            inertia = nasa_urdf.box_inertia(mass, part.high - part.low)
        body += nasa_urdf.link_sdf(
            part, out, mass, (part.low + part.high) / 2, inertia, "\n      <gravity>false</gravity>"
        )
    for joint in joints:
        body += (
            nasa_urdf.joint_sdf(joint)
            + f"""
    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>{joint["child"]}_joint</joint_name>
    </plugin>"""
        )
    model = nasa_urdf.write_model(out, "helicopter", body)
    span = parts["rotor_top"].high - parts["rotor_top"].low
    print(
        f"{model}: {len(parts)} parts, {sum(len(p.visuals) for p in parts.values())} meshes; "
        f"{parts['body'].high[2] - feet:.2f} m from feet to body top, rotor span {max(span[:2]):.2f} m"
    )


if __name__ == "__main__":
    main()
