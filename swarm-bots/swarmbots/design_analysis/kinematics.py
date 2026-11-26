from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from .model import RobotModel, vector


@dataclass(frozen=True)
class RootPose:
    """Position in meters and world-from-root unit quaternion in wxyz order."""

    position: tuple[float, ...] = (0.0, 0.0, 0.0)
    quaternion: tuple[float, ...] = (1.0, 0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        vector(self.position, 3)
        if not np.isclose(np.linalg.norm(vector(self.quaternion, 4)), 1.0, atol=1e-8, rtol=0):
            raise ValueError("Root quaternion must have unit norm")

    def rotation(self) -> np.ndarray:
        matrix = np.empty(9)
        mujoco.mju_quat2Mat(matrix, np.asarray(self.quaternion, dtype=float))
        return matrix.reshape(3, 3)


@dataclass(frozen=True)
class Poses:
    position: np.ndarray
    rotation: np.ndarray


@dataclass(frozen=True)
class ForwardResult:
    links: dict[str, Poses]
    joints: dict[str, Poses]
    connectors: Poses
    linear_jacobian: np.ndarray
    angular_jacobian: np.ndarray


def _axis_rotation(axis: np.ndarray, angle: np.ndarray) -> np.ndarray:
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    sine = np.sin(angle)[..., None, None]
    cosine = np.cos(angle)[..., None, None]
    return np.eye(3) + sine * cross + (1 - cosine) * (cross @ cross)


def forward(robot: RobotModel, angles: np.ndarray, root: RootPose = RootPose()) -> ForwardResult:
    """Return world poses and per-leg Jacobians with the same leading dimensions as angles."""
    angles = np.asarray(angles, dtype=float)
    if angles.ndim == 0 or angles.shape[-1] != len(robot.active) or not np.isfinite(angles).all():
        raise ValueError("Expected finite joint positions with shape (..., 8)")
    for index, joint in enumerate(robot.active):
        if joint.limits is not None and np.any(
            (angles[..., index] < joint.limits[0]) | (angles[..., index] > joint.limits[1])
        ):
            raise ValueError(f"{joint.name}: angle outside URDF limits")
    batch = angles.shape[:-1]
    links = {robot.root: Poses(
        np.broadcast_to(root.position, (*batch, 3)),
        np.broadcast_to(root.rotation(), (*batch, 3, 3)),
    )}
    joints = {}
    axes = {}
    for joint in robot.joints:
        parent = links[joint.parent]
        position = parent.position + parent.rotation @ joint.origin
        rotation = parent.rotation @ joint.rotation
        joints[joint.name] = Poses(position, rotation)
        if joint.kind != "fixed":
            axes[joint.name] = rotation @ joint.axis
            rotation = rotation @ _axis_rotation(joint.axis, angles[..., robot.joint_indices[joint.name]])
        links[joint.child] = Poses(position, rotation)

    connectors = Poses(
        np.stack([links[dock.child].position for dock in robot.docks], axis=-2),
        np.stack([links[dock.child].rotation for dock in robot.docks], axis=-3),
    )
    linear, angular = [], []
    for leg, (yaw, pitch) in enumerate(zip(robot.active[::2], robot.active[1::2], strict=True)):
        columns = [axes[joint.name] for joint in (yaw, pitch)]
        linear.append(np.stack([
            np.cross(axis, connectors.position[..., leg, :] - joints[joint.name].position)
            for axis, joint in zip(columns, (yaw, pitch), strict=True)
        ], axis=-1))
        angular.append(np.stack(columns, axis=-1))
    return ForwardResult(links, joints, connectors, np.stack(linear, axis=-3), np.stack(angular, axis=-3))


def sample_angles(robot: RobotModel, count: int, seed: int) -> tuple[np.ndarray, np.ndarray]:
    """Return eight-joint samples and bounds; sample one period for continuous joints."""
    if count < 1:
        raise ValueError("Sample count must be positive")
    bounds = np.array([joint.limits or (-np.pi, np.pi) for joint in robot.active])
    return np.random.default_rng(seed).uniform(*bounds.T, size=(count, len(bounds))), bounds
