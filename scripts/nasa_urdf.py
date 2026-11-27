"""Read NASA/JPL's rover and helicopter models (URDF files with meshes) and write Gazebo model parts.

The NASA models are for looking at: shapes and joint positions, no masses, no collision shapes.
The make_*_model.py scripts keep the shapes, group the links into the few bodies we let move,
and add the physics. Shared here: reading the link tree and writing links and joints.

Frames: NASA's are x forward, y right, z down. Ours are x forward, y left, z up (NASA's turned
half a turn about x).
"""

from __future__ import annotations

import json
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

FLIP = np.diag([1.0, -1.0, -1.0, 1.0])  # NASA's frame -> ours


def rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (
        np.cos(roll),
        np.sin(roll),
        np.cos(pitch),
        np.sin(pitch),
        np.cos(yaw),
        np.sin(yaw),
    )
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def about_axis(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rotation by angle about a unit axis (Rodrigues' formula)."""
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * cross + (1 - np.cos(angle)) * cross @ cross


def numbers(text: str) -> list[float]:
    return [float(v) for v in text.split()]


def transform(origin: ET.Element | None) -> np.ndarray:
    """4 x 4 matrix of a URDF <origin xyz rpy>."""
    m = np.eye(4)
    if origin is not None:
        m[:3, :3] = rotation(*numbers(origin.get("rpy", "0 0 0")))
        m[:3, 3] = numbers(origin.get("xyz", "0 0 0"))
    return m


def pose_text(m: np.ndarray) -> str:
    """A 4 x 4 matrix as SDF's "x y z roll pitch yaw"."""
    roll = np.arctan2(m[2, 1], m[2, 2])
    pitch = -np.arcsin(np.clip(m[2, 0], -1, 1))
    yaw = np.arctan2(m[1, 0], m[0, 0])
    return " ".join(f"{v:.6g}" for v in (*m[:3, 3], roll, pitch, yaw))


def mesh_box(mesh: Path) -> tuple[np.ndarray, np.ndarray]:
    """Lowest and highest corner of a glTF mesh (.gltf or .glb), in its own coordinates."""
    if mesh.suffix == ".glb":  # binary container: 12-byte header, then a length-prefixed JSON chunk
        data = mesh.read_bytes()
        gltf = json.loads(data[20 : 20 + struct.unpack("<I", data[12:16])[0]])
    else:
        gltf = json.loads(mesh.read_text(encoding="utf-8"))
    points = [gltf["accessors"][p["attributes"]["POSITION"]] for m in gltf["meshes"] for p in m["primitives"]]
    return np.min([a["min"] for a in points], axis=0), np.max([a["max"] for a in points], axis=0)


class Part:
    """One rigid body of our model: a NASA link plus everything frozen onto it."""

    def __init__(self, name: str, origin: np.ndarray) -> None:
        self.name = name
        self.origin = origin  # where its frame sits in the model frame; axes parallel to the model's
        self.visuals: list[tuple[str, np.ndarray, Path]] = []  # name, pose in the part's frame, mesh file
        self.low = np.full(3, np.inf)  # box around its meshes, in the part's frame
        self.high = np.full(3, -np.inf)

    def add_visual(self, name: str, in_model: np.ndarray, mesh: Path) -> None:
        in_part = np.linalg.inv(self.origin) @ in_model
        self.visuals.append((name, in_part, mesh))
        low, high = box_in(in_part, *mesh_box(mesh))
        self.low, self.high = np.minimum(self.low, low), np.maximum(self.high, high)


def box_in(pose: np.ndarray, low: np.ndarray, high: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The axis-aligned box around a box after moving it by `pose`."""
    corners = np.array(
        [[x, y, z, 1.0] for x in (low[0], high[0]) for y in (low[1], high[1]) for z in (low[2], high[2])]
    )
    corners = (pose @ corners.T).T[:, :3]
    return corners.min(axis=0), corners.max(axis=0)


def read(
    urdf: Path, root_link: str, root_name: str, moving: dict[str, str], pose_rad: dict[str, float]
) -> tuple[dict[str, Part], list[dict]]:
    """Walk NASA's link tree from `root_link` and group it into our parts and joints.

    `moving` maps the NASA joints we keep movable to our name for the part each carries. Every
    other joint is frozen, at the angle given in `pose_rad` or at zero.
    """
    robot = ET.parse(urdf).getroot()
    links = {link.get("name"): link for link in robot.findall("link")}
    children: dict[str, list[ET.Element]] = {}
    for joint in robot.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)

    parts = {root_name: Part(root_name, np.eye(4))}
    joints: list[dict] = []

    def walk(link: str, in_nasa: np.ndarray, part: Part) -> None:
        for visual in links[link].findall("visual"):
            mesh = urdf.parent / visual.find("geometry/mesh").get("filename")
            part.add_visual(visual.get("name"), FLIP @ in_nasa @ transform(visual.find("origin")), mesh)
        for joint in children.get(link, []):
            name = joint.get("name")
            at_joint = in_nasa @ transform(joint.find("origin"))
            axis = numbers(joint.find("axis").get("xyz")) if joint.find("axis") is not None else None
            child_part = part
            if name in moving:
                origin = np.eye(4)
                origin[:3, 3] = (FLIP @ at_joint)[:3, 3]
                child_part = parts[moving[name]] = Part(moving[name], origin)
                turn_axis = (FLIP @ at_joint)[:3, :3] @ axis
                # Same sense for every joint: positive is left or up about a vertical axis, forward for
                # wheels.
                joints.append(
                    {
                        "parent": part.name,
                        "child": child_part.name,
                        "axis": turn_axis * np.sign(turn_axis.sum()),
                    }
                )
            elif name in pose_rad:
                at_joint[:3, :3] = at_joint[:3, :3] @ about_axis(np.array(axis), pose_rad[name])
            walk(joint.find("child").get("link"), at_joint, child_part)

    walk(root_link, np.eye(4), parts[root_name])
    return parts, joints


def box_inertia(mass: float, size: np.ndarray) -> np.ndarray:
    """Moments of inertia of a box with its mass spread evenly."""
    return (
        mass
        / 12
        * np.array([size[1] ** 2 + size[2] ** 2, size[0] ** 2 + size[2] ** 2, size[0] ** 2 + size[1] ** 2])
    )


def link_sdf(
    part: Part, model_dir: Path, mass: float, centre: np.ndarray, inertia: np.ndarray, extra: str = ""
) -> str:
    """One SDF link: mass, NASA's meshes (paths relative to the model's folder), plus `extra` (collision,
    gravity)."""
    visuals = "".join(
        f"""
      <visual name="{name}">
        <pose>{pose_text(pose)}</pose>
        <geometry><mesh>
          <uri>{Path("..") / mesh.resolve().relative_to(model_dir.resolve().parent)}</uri>
        </mesh></geometry>
      </visual>"""
        for name, pose, mesh in part.visuals
    )
    return f"""
    <link name="{part.name}">
      <pose>{pose_text(part.origin)}</pose>
      <inertial>
        <pose>{" ".join(f"{v:.4f}" for v in centre)} 0 0 0</pose>
        <mass>{mass}</mass>
        <inertia>
          <ixx>{inertia[0]:.6g}</ixx><iyy>{inertia[1]:.6g}</iyy><izz>{inertia[2]:.6g}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>{extra}{visuals}
    </link>"""


def joint_sdf(joint: dict, limit: str = "", damping: float = 0.0) -> str:
    return f"""
    <joint name="{joint["child"]}_joint" type="revolute">
      <parent>{joint["parent"]}</parent>
      <child>{joint["child"]}</child>
      <axis>
        <xyz>{" ".join(f"{v:.6g}" for v in joint["axis"])}</xyz>
        <limit>{limit}</limit>
        <dynamics><damping>{damping}</damping></dynamics>
      </axis>
    </joint>"""


def write_model(folder: Path, name: str, body: str) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "model.config").write_text(
        f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version>'
        '<sdf version="1.11">model.sdf</sdf></model>\n',
        encoding="utf-8",
    )
    (folder / "model.sdf").write_text(
        f"""<?xml version="1.0"?>
<!-- Made by scripts/make_{folder.name}_model.py. Shapes: courtesy NASA/JPL-Caltech.
     Physics: ours, see configs/gazebo_{folder.name}.yaml. -->
<sdf version="1.11">
  <model name="{name}">{body}
  </model>
</sdf>
""",
        encoding="utf-8",
    )
    return folder / "model.sdf"
