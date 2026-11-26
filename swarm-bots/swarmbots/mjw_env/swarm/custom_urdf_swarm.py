from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Literal

import mujoco
import numpy as np

from swarmbots.mjw_env.swarm.mjw_homogeneous_swarm import (
    MJWHomogeneousSwarm,
    MJWPreConnectedUnitLocationsConfig,
)
from swarmbots.mjw_env.swarm.unit_config import LimbConfig, LimbType
from swarmbots.mjw_env.swarm.urdf_robot import DEFAULT_MOTOR_MASS_FRACTION, URDFJointControl, URDFRobotModel

DEFAULT_TETRA_MASS_KG = 0.7

Initialization = Literal["single", "separate", "connected", "partial_connected"]
Topology = Literal["chain", "tree", "star", "random_tree"]


@dataclass(frozen=True, slots=True)
class URDFConnectorConfig:
    distance_threshold: float = 0.02
    normal_angle_tolerance_deg: float = 15.0
    twist_count: int = 8
    twist_tolerance_deg: float | None = None
    connection_torquescale: float = 1.0
    require_mutual_request: bool = True
    type: str = "weld"

    def __post_init__(self) -> None:
        if self.type != "weld" or not self.require_mutual_request:
            raise ValueError("URDF connectors currently require a mutual request and a weld")
        if not (math.isfinite(self.distance_threshold) and self.distance_threshold > 0
                and math.isfinite(self.connection_torquescale) and self.connection_torquescale > 0
                and 0 < self.normal_angle_tolerance_deg <= 90 and self.twist_count > 0):
            raise ValueError("Invalid URDF connector configuration")
        if self.twist_tolerance_deg is not None and not 0 <= self.twist_tolerance_deg <= 180:
            raise ValueError("twist_tolerance_deg must be in [0, 180]")

    @property
    def twist_tolerance_rad(self) -> float:
        if self.twist_tolerance_deg is None:
            return math.pi / self.twist_count
        return math.radians(self.twist_tolerance_deg)


def _rotation(axis: np.ndarray | tuple[float, float, float], angle: float) -> np.ndarray:
    quat = np.empty(4)
    matrix = np.empty(9)
    mujoco.mju_axisAngle2Quat(quat, np.asarray(axis, dtype=float), angle)
    mujoco.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


class URDFTetraSwarm(MJWHomogeneousSwarm):
    def __init__(
        self,
        urdf_path: str | Path,
        unit_start_locations: MJWPreConnectedUnitLocationsConfig,
        *,
        length_scale: float = 1.0,
        leg_diameter_m: float | None = None,
        mass_kg: float | None = DEFAULT_TETRA_MASS_KG,
        motor_mass_fraction: float = DEFAULT_MOTOR_MASS_FRACTION,
        initialization: Initialization = "separate",
        topology: Topology = "chain",
        connected_units: int = 2,
        spawn_spacing: float = 2.4,
        random_yaw: bool = True,
        attitude_noise_deg: float = 0.0,
        connector: URDFConnectorConfig = URDFConnectorConfig(),
        yaw: URDFJointControl = URDFJointControl(),
        pitch: URDFJointControl = URDFJointControl(),
        dock_spawn_gap: float | None = None,
        dock_spawn_pair: tuple[int, int] = (0, 0),
    ) -> None:
        self.robot = URDFRobotModel(
            urdf_path, yaw=yaw, pitch=pitch, length_scale=length_scale, leg_diameter_m=leg_diameter_m,
            mass_kg=mass_kg, motor_mass_fraction=motor_mass_fraction,
        )
        limbs = tuple(
            LimbConfig(name, rotation[:, 2].copy(), LimbType.zx, (1, 1, 1, 1))
            for name, rotation in zip(self.robot.dock_links, self.robot.dock_rotations, strict=True)
        )
        super().__init__(
            unit_start_locations, unit_config=limbs, body_radius=self.robot.body_radius,
            connection_torquescale=connector.connection_torquescale,
            quantize_connection_twist=connector.twist_count,
        )
        self.connector_distance = self.robot.connector_distance
        self.max_unit_extent = self.robot.extent
        if initialization not in ("single", "separate", "connected", "partial_connected"):
            raise ValueError(f"Unknown swarm initialization {initialization!r}")
        if topology not in ("chain", "tree", "star", "random_tree"):
            raise ValueError(f"Unknown topology {topology!r}")
        if initialization == "single" and self.num_units != 1:
            raise ValueError("Single initialization requires one slot")
        if initialization == "partial_connected" and not 2 <= connected_units < self.num_units:
            raise ValueError("Partial initialization needs at least two connected units and a free slot")
        if not math.isfinite(spawn_spacing) or spawn_spacing <= 2 * self.robot.collision_extent:
            raise ValueError("spawn_spacing must exceed the rest collision diameter")
        if not math.isfinite(attitude_noise_deg) or not 0 <= attitude_noise_deg <= 180:
            raise ValueError("attitude_noise_deg must be in [0, 180]")
        if unit_start_locations.unconnected_prob:
            raise ValueError("Use separate or partial_connected initialization for an unconnected URDF swarm")
        if dock_spawn_gap is not None and (
            not math.isfinite(dock_spawn_gap) or dock_spawn_gap < 0 or self.num_units != 2
            or self.can_have_inactive_units or initialization != "separate"
            or len(dock_spawn_pair) != 2 or any(not 0 <= index < 4 for index in dock_spawn_pair)
        ):
            raise ValueError("An aligned docking spawn requires two active separate slots and a valid gap and pair")
        largest_component = self.num_units if initialization == "connected" else connected_units
        if initialization in ("connected", "partial_connected") and topology == "star" and largest_component > 5:
            raise ValueError("A four-dock star can contain at most five robots")
        self.initialization = initialization
        self.topology = topology
        self.connected_units = connected_units
        self.spawn_spacing = spawn_spacing
        self.random_yaw = random_yaw
        self.attitude_noise_deg = attitude_noise_deg
        self.connector = connector
        self.yaw = yaw
        self.pitch = pitch
        self.dock_spawn_gap = dock_spawn_gap
        self.dock_spawn_pair = dock_spawn_pair

    def create_swarm_spec(self, *, seed: int | None = None) -> mujoco.MjSpec:
        spec = mujoco.MjSpec()
        spec.compiler.degree = False
        for index, prefix in enumerate(self.config.unit_prefixes):
            frame = spec.worldbody.add_frame(pos=[
                (index - (self.num_units - 1) / 2) * 3 * self.max_unit_extent, 0, self.max_unit_extent,
            ])
            spec.attach(self.robot.build_unit_spec(), prefix, frame=frame)
        self._add_eq_constraints(spec)
        return spec

    def get_settings(self) -> dict[str, object]:
        return {
            "robot_model": "custom_urdf",
            **self.robot.get_settings(),
            "config": self.config.get_settings(),
            "unit_start_locations": self.unit_start_locations,
            "connector_distance": self.connector_distance,
            "initialization": self.initialization,
            "topology": self.topology,
            "connected_units": self.connected_units,
            "spawn_spacing": self.spawn_spacing,
            "random_yaw": self.random_yaw,
            "attitude_noise_deg": self.attitude_noise_deg,
            "connector": asdict(self.connector),
            "yaw": asdict(self.yaw),
            "pitch": asdict(self.pitch),
            "dock_spawn_gap": self.dock_spawn_gap,
            "dock_spawn_pair": self.dock_spawn_pair,
        }

    def _random_rotation(self, rng: np.random.Generator) -> np.ndarray:
        yaw = rng.uniform(0, 2 * np.pi) if self.random_yaw else 0.0
        rotation = _rotation((0, 0, 1), yaw)
        if self.attitude_noise_deg:
            direction = rng.uniform(0, 2 * np.pi)
            angle = rng.uniform(0, math.radians(self.attitude_noise_deg))
            rotation = rotation @ _rotation((math.cos(direction), math.sin(direction), 0.0), angle)
        return rotation

    def _mate(
        self, position: np.ndarray, rotation: np.ndarray, first: int, second: int, twist_idx: int, gap: float = 0.0,
    ) -> tuple[np.ndarray, np.ndarray]:
        dock_rotation = rotation @ self.robot.dock_rotations[first]
        dock_position = position + rotation @ self.robot.dock_positions[first]
        mate_rotation = np.empty(9)
        mujoco.mju_quat2Mat(mate_rotation, self.config.get_connection_quat(twist_idx))
        child_rotation = dock_rotation @ mate_rotation.reshape(3, 3) @ self.robot.dock_rotations[second].T
        child_position = dock_position + gap * dock_rotation[:, 2] - child_rotation @ self.robot.dock_positions[second]
        return child_position, child_rotation

    def _parents(self, child: int, partners: np.ndarray) -> list[int]:
        if self.topology == "chain":
            return [child - 1]
        if self.topology == "star":
            return [0]
        if self.topology == "tree":
            return [(child - 1) // 2]
        return [index for index in range(child) if np.any(partners[index] == -1)]

    def _place_assembly(
        self, rng: np.random.Generator, count: int, positions: np.ndarray, rotations: np.ndarray,
        partners: np.ndarray, connectors: np.ndarray, twists: np.ndarray,
    ) -> None:
        # Bounding spheres enclose all zero-angle collision geoms, independently of root orientation.
        diameter = 2 * self.robot.collision_extent
        for _ in range(128):
            partners[:count] = connectors[:count] = twists[:count] = -1
            for child in range(1, count):
                candidates = [
                    (parent, first, second, twist)
                    for parent in self._parents(child, partners)
                    for first in np.flatnonzero(partners[parent] == -1)
                    for second in range(self.config.limbs_per_unit)
                    for twist in range(self.config.quantize_connection_twist)
                ]
                for index in rng.permutation(len(candidates)):
                    parent, first, second, twist = candidates[index]
                    position, rotation = self._mate(positions[parent], rotations[parent], first, second, twist)
                    if (np.linalg.norm(position) > self.unit_start_locations.max_radius
                        or np.any(np.linalg.norm(positions[:child] - position, axis=1) < diameter)):
                        continue
                    positions[child], rotations[child] = position, rotation
                    partners[parent, first], partners[child, second] = child, parent
                    connectors[parent, first], connectors[child, second] = second, first
                    twists[parent, first] = twists[child, second] = twist
                    break
                else:
                    break
            else:
                return
        raise ValueError("Could not place the requested connected topology within max_radius")

    def _ground(self, positions: np.ndarray, rotations: np.ndarray) -> None:
        config = self.unit_start_locations
        if config.z_pos is not None:
            positions[:, 2] += config.z_pos
            return
        low = min(position[2] + self.robot.rest_min_z(rotation)
                  for position, rotation in zip(positions, rotations, strict=True))
        positions[:, 2] += config.ground_clearance - low

    def _generate_preconnected_sample(
        self, *, rng: np.random.Generator,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        config = self.unit_start_locations
        probabilities = config.num_unit_probs
        active = self.num_units if probabilities is None else int(rng.choice(list(probabilities), p=list(probabilities.values())))
        positions = np.zeros((self.num_units, 3))
        rotations = np.repeat(np.eye(3)[None], self.num_units, axis=0)
        quats = np.zeros((self.num_units, 4))
        partners = np.full((self.num_units, self.config.limbs_per_unit), -2, dtype=np.int64)
        connectors = partners.copy()
        twists = np.full_like(partners, -1)
        partners[:active] = connectors[:active] = -1
        rotations[0] = self._random_rotation(rng)

        assembled = 1
        if self.dock_spawn_gap is not None:
            first, second = self.dock_spawn_pair
            # Lay the approach axis horizontally while preserving the selected dock frame's roll.
            rotations[0] = rotations[0] @ _rotation((0, 1, 0), np.pi / 2) @ self.robot.dock_rotations[first].T
            positions[1], rotations[1] = self._mate(
                positions[0], rotations[0], first, second, 0, self.dock_spawn_gap,
            )
            assembled = 2
        elif self.initialization in ("connected", "partial_connected"):
            assembled = active if self.initialization == "connected" else min(active, self.connected_units)
            self._place_assembly(rng, assembled, positions, rotations, partners, connectors, twists)

        self._ground(positions[:assembled], rotations[:assembled])
        right_edge = float(positions[:assembled, 0].max())
        width = math.ceil(math.sqrt(active)) if assembled == 1 else 1
        for unit in range(assembled, active):
            col, row = unit % width, unit // width
            positions[unit, :2] = (
                (col + (assembled > 1)) * self.spawn_spacing + right_edge, row * self.spawn_spacing,
            )
            rotations[unit] = self._random_rotation(rng)
            self._ground(positions[unit:unit + 1], rotations[unit:unit + 1])
        if config.center:
            positions[:active, :2] -= positions[:active, :2].mean(axis=0)
        for index, rotation in enumerate(rotations):
            mujoco.mju_mat2Quat(quats[index], rotation.reshape(9))
        return positions, quats, partners, connectors, twists
