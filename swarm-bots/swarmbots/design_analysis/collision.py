from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from .kinematics import RootPose
from .model import RobotModel

PENETRATION_TOLERANCE_M = 1e-7
FOLDED_POSE_DEG = (71.01, -114.96, -4.18, 93.47, 92.67, -93.78, -11.34, -113.12)


@dataclass(frozen=True)
class Clearance:
    bodies: tuple[str, str]
    geoms: tuple[int, int]
    distance_m: float
    adjacent: bool

    @property
    def penetrating(self) -> bool:
        return self.distance_m < -PENETRATION_TOLERANCE_M


class CollisionModel:
    """Static signed distances between URDF collision primitives, including adjacent pairs."""

    def __init__(self, robot: RobotModel, units: int = 1) -> None:
        if units not in (1, 2):
            raise ValueError("Expected one or two robots")
        adapter, model = robot.compile()
        self.prefixes = ("",) if units == 1 else ("A/", "B/")
        if units == 2:
            scene = mujoco.MjSpec()
            for prefix in self.prefixes:
                scene.attach(adapter.build_unit_spec(), prefix, frame=scene.worldbody.add_frame())
            model = scene.compile()
        self.model = model
        self.bounds = np.array([joint.limits or (-np.inf, np.inf) for joint in robot.active])
        self.data = mujoco.MjData(model)
        self.free = [model.joint(prefix + "-free").qposadr[0] for prefix in self.prefixes]
        self.hinges = [
            [model.joint(prefix + joint.name).qposadr[0] for joint in robot.active]
            for prefix in self.prefixes
        ]
        # Only joints joining modeled pieces are intentional assembly interfaces.
        body_names = adapter.get_settings()["body_name_mapping"]
        adjacent_bodies = {
            frozenset(prefix + body_names.get(name, name) for name in (joint.parent, joint.child))
            for prefix in self.prefixes for joint in robot.active
        }
        geoms = np.flatnonzero((model.geom_contype != 0) | (model.geom_conaffinity != 0))
        self.pairs = []
        for index, first in enumerate(geoms):
            for second in geoms[index + 1:]:
                body_ids = model.geom_bodyid[[first, second]]
                if body_ids[0] == body_ids[1]:
                    continue
                names = tuple(model.body(body_id).name for body_id in body_ids)
                adjacent = frozenset(names) in adjacent_bodies
                self.pairs.append((names, (int(first), int(second)), adjacent))

    def distances(self, angles: np.ndarray, roots: tuple[RootPose, ...] | None = None) -> list[Clearance]:
        """Evaluate every collision pair at the given state, without stepping dynamics."""
        angles = np.asarray(angles, dtype=float)
        if angles.shape == (8,):
            angles = angles[None, :]
        roots = (RootPose(),) if roots is None else roots
        if angles.shape != (len(self.prefixes), 8) or len(roots) != len(self.prefixes):
            raise ValueError("Expected joint angles and a root pose for every robot")
        if not np.isfinite(angles).all() or np.any((angles < self.bounds[:, 0]) | (angles > self.bounds[:, 1])):
            raise ValueError("Collision angles must be finite and within the URDF limits")
        for start, indices, pose, configuration in zip(self.free, self.hinges, roots, angles, strict=True):
            self.data.qpos[start:start + 7] = (*pose.position, *pose.quaternion)
            self.data.qpos[indices] = configuration
        mujoco.mj_kinematics(self.model, self.data)
        result = []
        for bodies, geoms, adjacent in self.pairs:
            first, second = geoms
            # A separating upper bound prevents mj_geomDistance from clipping positive clearances.
            upper = (np.linalg.norm(self.data.geom_xpos[first] - self.data.geom_xpos[second])
                     + self.model.geom_rbound[first] + self.model.geom_rbound[second] + 1.0)
            distance = mujoco.mj_geomDistance(self.model, self.data, first, second, upper, None)
            if distance >= upper or not np.isfinite(distance):
                raise RuntimeError(f"MuJoCo did not return a signed distance for {bodies}")
            result.append(Clearance(bodies, geoms, float(distance), adjacent))
        return result
