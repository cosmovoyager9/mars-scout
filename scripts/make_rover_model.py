"""Build the Gazebo rover: NASA/JPL's Perseverance shapes plus our own physics.

    bash scripts/fetch_models.sh           # NASA's model, once
    python scripts/make_rover_model.py     # writes data/models/rover/model.sdf

Kept movable: the rocker-bogie suspension, the four steering joints and the six wheels. The arm,
mast and antenna are frozen onto the chassis. Masses, collision shapes, joint limits and motors
come from configs/gazebo_rover.yaml. The model's origin is on the ground under the rover's centre.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import nasa_urdf
import numpy as np
import yaml

NASA = Path("data/models/m2020-urdf-models/rover/m2020.urdf")
MOVING = {
    "LEFT_DIFFERENTIAL": "rocker_left",
    "RIGHT_DIFFERENTIAL": "rocker_right",
    "LEFT_BOGIE": "bogie_left",
    "RIGHT_BOGIE": "bogie_right",
    "LF_STEER": "steer_lf",
    "RF_STEER": "steer_rf",
    "LR_STEER": "steer_lr",
    "RR_STEER": "steer_rr",
    "LF_DRIVE": "wheel_lf",
    "RF_DRIVE": "wheel_rf",
    "LM_DRIVE": "wheel_lm",
    "RM_DRIVE": "wheel_rm",
    "LR_DRIVE": "wheel_lr",
    "RR_DRIVE": "wheel_rr",
}
WHEELS = ["lf", "rf", "lm", "rm", "lr", "rr"]  # the order of wheels_xy_m in the config
POSE_HZ = 20


def kind(name: str) -> str:
    return name.split("_")[0]


def wheel_sdf(part: nasa_urdf.Part, out: Path, cfg: dict) -> str:
    """A solid cylinder on the axle; its axis is turned from z (SDF's default) to y."""
    mass, radius, width, friction = (
        cfg["mass_kg"]["wheel"],
        cfg["wheel"]["radius_m"],
        cfg["wheel"]["width_m"],
        cfg["wheel"]["friction"],
    )
    spin, tilt = mass * radius**2 / 2, mass * (3 * radius**2 + width**2) / 12
    collision = f"""
      <collision name="collision">
        <pose>0 0 0 1.5707963 0 0</pose>
        <geometry><cylinder><radius>{radius}</radius><length>{width}</length></cylinder></geometry>
        <surface><friction><ode><mu>{friction}</mu><mu2>{friction}</mu2></ode></friction></surface>
      </collision>"""
    return nasa_urdf.link_sdf(part, out, mass, np.zeros(3), np.array([tilt, spin, tilt]), collision)


def chassis_sdf(
    part: nasa_urdf.Part, out: Path, mass: float, mass_height_m: float
) -> tuple[str, np.ndarray, np.ndarray]:
    """Mass and collision are a box around the body itself, without the arm, mast and antenna around it.
    The mass sits at the box's centre in plan, at `mass_height_m` above the ground (a calibration, see the
    config)."""
    body = next(v for v in part.visuals if v[2].name == "CHASSIS.gltf")
    low, high = nasa_urdf.box_in(body[1], *nasa_urdf.mesh_box(body[2]))
    centre, size = (low + high) / 2, high - low
    mass_centre = np.array([centre[0], centre[1], mass_height_m])
    collision = f"""
      <collision name="collision">
        <pose>{" ".join(f"{v:.4f}" for v in centre)} 0 0 0</pose>
        <geometry><box><size>{" ".join(f"{v:.4f}" for v in size)}</size></box></geometry>
      </collision>"""
    return (
        nasa_urdf.link_sdf(part, out, mass, mass_centre, nasa_urdf.box_inertia(mass, size), collision),
        low,
        high,
    )


def arm_sdf(part: nasa_urdf.Part, out: Path, cfg: dict) -> str:
    """Suspension arms and steering housings: a box around the meshes for the mass, no collision."""
    mass = cfg["mass_kg"][kind(part.name)]
    return nasa_urdf.link_sdf(
        part, out, mass, (part.low + part.high) / 2, nasa_urdf.box_inertia(mass, part.high - part.low)
    )


def joint_sdf(joint: dict, cfg: dict) -> str:
    limit = ""
    if kind(joint["child"]) in cfg["limits_rad"]:
        reach = cfg["limits_rad"][kind(joint["child"])]
        limit += f"<lower>{-reach}</lower><upper>{reach}</upper>"
    if kind(joint["child"]) in cfg["max_torque_n_m"]:
        limit += f"<effort>{cfg['max_torque_n_m'][kind(joint['child'])]}</effort>"
    return nasa_urdf.joint_sdf(joint, limit, cfg["joint_damping"])


def motors_sdf(joints: list[dict], cfg: dict) -> str:
    """Our differential plugin, Gazebo's own controllers (a speed command per wheel, an angle command
    per steering joint) and a publisher of the rover's true pose on /model/rover/pose.

    The steering topics are named here because Gazebo's default name has a part that is just "0",
    which ROS does not accept in a topic name.
    """
    out = f"""
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_nested_model_pose>true</publish_nested_model_pose>
      <publish_link_pose>false</publish_link_pose>
      <update_frequency>{POSE_HZ}</update_frequency>
    </plugin>
    <plugin filename="gz-sim-python-system-loader-system" name="gz::sim::systems::PythonSystemLoader">
      <module_name>rocker_differential</module_name>
      <stiffness>{cfg["differential"]["stiffness_n_m_rad"]}</stiffness>
      <damping>{cfg["differential"]["damping_n_m_s_rad"]}</damping>
    </plugin>"""
    for joint in joints:
        name = joint["child"] + "_joint"
        if kind(joint["child"]) == "wheel":
            out += f"""
    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>{name}</joint_name>
    </plugin>"""
        elif kind(joint["child"]) == "steer":
            out += f"""
    <plugin filename="gz-sim-joint-position-controller-system"
            name="gz::sim::systems::JointPositionController">
      <joint_name>{name}</joint_name>
      <topic>/model/rover/joint/{name}/cmd_pos</topic>
      <use_velocity_commands>true</use_velocity_commands>
    </plugin>"""
    return out


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/gazebo_rover.yaml")
    parser.add_argument("--out", default="data/models/rover")
    args = parser.parse_args()
    cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    out = Path(args.out)

    parts, joints = nasa_urdf.read(NASA, "Body_Chassis", "chassis", MOVING, cfg["pose_rad"])
    axles = np.array([parts[f"wheel_{name}"].origin[:2, 3] for name in WHEELS])
    if np.abs(axles - np.array(cfg["wheels_xy_m"])).max() > 0.002:
        sys.exit(f"wheels_xy_m in {args.config} does not match NASA's model:\n{axles.round(4)}")

    chassis_mass = cfg["total_mass_kg"] - sum(
        cfg["mass_kg"][kind(name)] for name in parts if name != "chassis"
    )
    chassis, low, high = chassis_sdf(parts["chassis"], out, chassis_mass, cfg["chassis_mass_height_m"])
    links = chassis + "".join(
        wheel_sdf(p, out, cfg) if kind(p.name) == "wheel" else arm_sdf(p, out, cfg)
        for p in parts.values()
        if p.name != "chassis"
    )
    model = nasa_urdf.write_model(
        out, "rover", links + "".join(joint_sdf(j, cfg) for j in joints) + motors_sdf(joints, cfg)
    )
    print(
        f"{model}: {len(parts)} parts, {len(joints)} joints, {sum(len(p.visuals) for p in parts.values())} "
        "meshes; "
        f"chassis {chassis_mass:.0f} kg of {cfg['total_mass_kg']:.0f} kg; body box "
        f"{' x '.join(f'{v:.2f}' for v in high - low)} m, "
        f"its underside {low[2]:.2f} m above the ground"
    )


if __name__ == "__main__":
    main()
