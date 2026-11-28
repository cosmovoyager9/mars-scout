"""Gazebo plugin: a point that stays at the rover's position without turning or tilting with it.

Gazebo's window can follow a model, but only with the camera fixed to that model's own frame: it
then swings round whenever the rover turns, pitches or rolls, so the rover seems never to turn and
the picture lurches on bumps. The window follows this point instead; its axes stay the world's.

Loaded by the `view_point` model the mission node spawns; needs this folder on PYTHONPATH.
"""

from gz.math7 import Pose3d, Quaterniond
from gz.sim8 import K_NULL_ENTITY, Link, Model, World, world_entity


class ViewPoint:
    def configure(self, entity, sdf, ecm, event_mgr) -> None:
        self.point, self.world = Model(entity), World(world_entity(ecm))

    def pre_update(self, info, ecm) -> None:
        rover = self.world.model_by_name(ecm, "rover")
        if info.paused or rover == K_NULL_ENTITY:
            return
        pose = Link(Model(rover).canonical_link(ecm)).world_pose(ecm)
        if pose is not None:
            self.point.set_world_pose_cmd(ecm, Pose3d(pose.pos(), Quaterniond(1, 0, 0, 0)))


def get_system() -> ViewPoint:
    return ViewPoint()
