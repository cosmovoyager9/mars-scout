"""Gazebo plugin: the differential that links the rover's two rockers.

On the real rover a bar across the body ties the rockers together: when one swings up, the other
swings down by the same angle, and the body pitches by the mean of the two. Gazebo's physics
engine (DART, in Gazebo Harmonic) cannot express that link directly, so this plugin does it with
a stiff spring and damper on the sum of the two rocker angles. Swinging in opposite directions
stays free; swinging together is held back.

Loaded by the rover model (scripts/make_rover_model.py); needs this folder on PYTHONPATH.
"""

from gz.sim8 import Joint, Model


class RockerDifferential:
    def configure(self, entity, sdf, ecm, event_mgr) -> None:
        model = Model(entity)
        self.rockers = [Joint(model.joint_by_name(ecm, f"rocker_{side}_joint")) for side in ("left", "right")]
        for rocker in self.rockers:
            rocker.enable_position_check(ecm)
            rocker.enable_velocity_check(ecm)
        self.stiffness = sdf.get_double("stiffness")  # N m per rad
        self.damping = sdf.get_double("damping")  # N m s per rad

    def pre_update(self, info, ecm) -> None:
        angles = [rocker.position(ecm) for rocker in self.rockers]
        speeds = [rocker.velocity(ecm) for rocker in self.rockers]
        if info.paused or not all(angles) or not all(speeds):  # nothing measured before the first step
            return
        torque = -self.stiffness * (angles[0][0] + angles[1][0]) - self.damping * (
            speeds[0][0] + speeds[1][0]
        )
        for rocker in self.rockers:
            rocker.set_force(ecm, [torque])


def get_system() -> RockerDifferential:
    return RockerDifferential()
