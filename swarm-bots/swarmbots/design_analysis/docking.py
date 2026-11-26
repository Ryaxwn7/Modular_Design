from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .collision import CollisionModel
from .kinematics import RootPose, forward
from .model import RobotModel


@dataclass(frozen=True)
class DockTolerance:
    distance_m: float = 0.00206
    normal_deg: float = 15.0
    twist_count: int = 8
    twist_deg: float | None = None

    def __post_init__(self) -> None:
        if (not np.isfinite(self.distance_m) or self.distance_m <= 0
            or not 0 < self.normal_deg <= 90 or not isinstance(self.twist_count, int) or self.twist_count < 1
            or (self.twist_deg is not None and not 0 <= self.twist_deg <= 180)):
            raise ValueError("Invalid docking tolerances")

    @property
    def twist_limit_deg(self) -> float:
        return 180 / self.twist_count if self.twist_deg is None else self.twist_deg


def docking_residuals(
    first_position: np.ndarray, first_rotation: np.ndarray,
    second_position: np.ndarray, second_rotation: np.ndarray, twist_count: int,
) -> tuple[np.ndarray, np.ndarray]:
    """Return distance, opposing-normal error and nearest twist error, plus twist index."""
    distance = np.linalg.norm(second_position - first_position, axis=-1)
    dot = np.sum(first_rotation[..., :, 2] * second_rotation[..., :, 2], axis=-1)
    normal_error = np.rad2deg(np.arccos(np.clip(-dot, -1, 1)))
    second_x = second_rotation[..., :, 0]
    # This is the same signed twist and rounding convention as the Warp connector kernel.
    twist = np.rad2deg(np.arctan2(
        np.sum(second_x * first_rotation[..., :, 1], axis=-1),
        np.sum(second_x * first_rotation[..., :, 0], axis=-1),
    )) % 360
    step = 360 / twist_count
    twist_index = (np.floor(twist / step + 0.5) % twist_count).astype(int)
    twist_error = np.abs((twist - twist_index * step + 180) % 360 - 180)
    return np.stack((distance, normal_error, twist_error), axis=-1), twist_index


class DockingSearch:
    """Finite pose search with the other three legs of each robot held fixed."""

    def __init__(
        self, robot: RobotModel, ports: tuple[int, int], tolerance: DockTolerance,
        grid: int = 7, refine_rounds: int = 6,
    ) -> None:
        if len(ports) != 2 or any(port not in range(1, 5) for port in ports):
            raise ValueError("Expected two port numbers in 1 through 4")
        if grid < 3 or refine_rounds < 0:
            raise ValueError("Expected at least three grid samples and nonnegative refinement rounds")
        self.robot = robot
        self.ports = tuple(port - 1 for port in ports)
        self.tolerance = tolerance
        self.refine_rounds = refine_rounds
        self.indices = [np.arange(2 * port, 2 * port + 2) for port in self.ports]
        self.bounds = np.array([
            robot.active[index].limits or (-np.pi, np.pi)
            for indices in self.indices for index in indices
        ])
        self.axes = [
            np.linspace(*limits, grid, endpoint=bool(index % 2))
            for index, limits in enumerate(self.bounds)
        ]
        self.coarse = np.stack(np.meshgrid(*self.axes, indexing="ij"), axis=-1).reshape(-1, 4)
        self.collision = CollisionModel(robot, units=2)

    def search(self, roots: tuple[RootPose, RootPose], angles: np.ndarray | None = None) -> dict:
        """Return a candidate, or the search budget and best pose found within it."""
        bounds = np.array([joint.limits or (-np.inf, np.inf) for joint in self.robot.active])
        if angles is None:
            angles = np.broadcast_to(np.clip(np.zeros(8), *bounds.T), (2, 8))
        baseline = np.asarray(angles, dtype=float)
        if baseline.shape != (2, 8):
            raise ValueError("Expected initial angles with shape (2, 8)")
        if not np.isfinite(baseline).all() or np.any((baseline < bounds[:, 0]) | (baseline > bounds[:, 1])):
            raise ValueError("Initial docking angles must be finite and within the URDF limits")
        initial = np.concatenate([baseline[unit, indices] for unit, indices in enumerate(self.indices)])
        thresholds = np.array([self.tolerance.distance_m, self.tolerance.normal_deg,
                               max(self.tolerance.twist_limit_deg, 1e-9)])
        evaluated = set()
        feasible: list[tuple[float, float, dict]] = []
        best: tuple[float, dict] | None = None
        collision_blocked = 0
        geometrically_aligned = 0

        def evaluate(candidates: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
            nonlocal best, collision_blocked, geometrically_aligned
            candidates = candidates.copy()
            candidates[:, ::2] = initial[::2] + (candidates[:, ::2] - initial[::2] + np.pi) % (2 * np.pi) - np.pi
            candidates[:, 1::2] = np.clip(candidates[:, 1::2], *self.bounds[1::2].T)
            samples = np.broadcast_to(baseline, (len(candidates), 2, 8)).copy()
            connector = []
            for unit, indices in enumerate(self.indices):
                samples[:, unit, indices] = candidates[:, 2 * unit:2 * unit + 2]
                pose = forward(self.robot, samples[:, unit], roots[unit]).connectors
                connector.extend((pose.position[:, self.ports[unit]], pose.rotation[:, self.ports[unit]]))
            residuals, twists = docking_residuals(*connector, self.tolerance.twist_count)
            scores = np.linalg.norm(residuals / thresholds, axis=1)
            for idx in np.argsort(scores, kind="stable"):
                key = tuple(np.round(candidates[idx], 12))
                if key in evaluated:
                    continue
                evaluated.add(key)
                distance, normal, twist = residuals[idx]
                motion = float(np.linalg.norm(candidates[idx] - initial))
                record = {
                    "angles_rad": samples[idx].tolist(), "joint_motion_rad": motion,
                    "position_error_m": float(distance), "normal_error_deg": float(normal),
                    "twist_error_deg": float(twist), "twist_index": int(twists[idx]),
                }
                if best is None or scores[idx] < best[0]:
                    best = (scores[idx], record)
                if (distance >= self.tolerance.distance_m or normal > self.tolerance.normal_deg
                    or twist > self.tolerance.twist_limit_deg + 1e-9):
                    continue
                geometrically_aligned += 1
                clearances = self.collision.distances(samples[idx], roots)
                closest = min((pair for pair in clearances if not pair.adjacent), key=lambda pair: pair.distance_m)
                record.update(minimum_clearance_m=closest.distance_m, minimum_clearance_pair=closest.bodies,
                              collision_free=not closest.penetrating)
                if closest.penetrating:
                    collision_blocked += 1
                else:
                    feasible.append((motion, float(scores[idx]), record))
            return candidates, scores

        coarse, scores = evaluate(np.vstack((initial, self.coarse)))
        # Retain several independent seeds so one colliding local optimum cannot end the search.
        seeds = coarse[np.argsort(scores, kind="stable")[:12]]
        steps = np.array([axis[1] - axis[0] for axis in self.axes])
        directions = np.vstack((np.zeros(4), np.eye(4), -np.eye(4)))
        for _ in range(self.refine_rounds):
            steps *= 0.5
            neighbors = seeds[:, None, :] + directions * steps
            candidates, scores = evaluate(neighbors.reshape(-1, 4))
            winners = np.argmin(scores.reshape(len(seeds), -1), axis=1)
            seeds = candidates.reshape(len(seeds), len(directions), 4)[np.arange(len(seeds)), winners]

        candidate = min(feasible, key=lambda item: item[:2])[2] if feasible else None
        return {
            "status": "candidate_found" if candidate is not None else "not_found_within_budget",
            "candidate": candidate, "best_pose_residual": best[1],
            "samples_evaluated": len(evaluated), "geometrically_aligned": geometrically_aligned,
            "collision_blocked": collision_blocked,
            "collision_free_solution_ratio": len(feasible) / geometrically_aligned if geometrically_aligned else None,
        }
