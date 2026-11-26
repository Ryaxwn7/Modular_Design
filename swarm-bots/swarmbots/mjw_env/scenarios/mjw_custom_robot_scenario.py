from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Literal

import torch
import warp as wp
from gymnasium import spaces

from swarmbots.mjw_env.mjw_kernels import max_robot_contact_penetration
from swarmbots.mjw_env.mujoco_utils import geom_unit_indices
from swarmbots.mjw_env.scenarios.base_mjw_scenario import MJWRuntimeBindings, MJWStepResult
from swarmbots.mjw_env.scenarios.mjw_move_to_goal_runtime import MoveToGoalMJWScenarioRuntime
from swarmbots.mjw_env.scenarios.mjw_move_to_goal_scenario import MJWMoveToGoalRuntimeMetadata, MJWMoveToGoalScenario
from swarmbots.mjw_env.scenarios.mjw_scenario_presets import MOVE_TO_GOAL_SCENARIO_KWARGS, _preset_kwargs
from swarmbots.mjw_env.scenarios.scenario_spaces import make_observation_space
from swarmbots.mjw_env.swarm.custom_urdf_swarm import URDFTetraSwarm
from swarmbots.scenario_presets.move_to_goal_config import RelativePolarGoalConfig

CustomRobotTask = Literal["single_locomotion", "pair_docking", "connected_locomotion"]


@dataclass
class MJWCustomRobotScenario(MJWMoveToGoalScenario):
    task: CustomRobotTask = "single_locomotion"
    allow_reconfiguration: bool = True
    docking_pair: tuple[int, int] | None = None
    stable_connection_steps: int = 10
    stable_connection_distance: float = 0.025
    stable_connection_normal_cos: float = 0.95
    docking_alignment_weight: float = 0.05
    docking_connection_reward: float = 0.5
    docking_hold_reward: float = 0.02
    success_reward: float = 5.0
    energy_penalty: float = 0.001
    joint_limit_penalty: float = 0.01
    collision_penalty: float = 2.0
    max_docking_penetration: float = 0.02

    def __post_init__(self) -> None:
        super().__post_init__()
        if not isinstance(self.swarm, URDFTetraSwarm):
            raise ValueError("Custom robot tasks require a URDFTetraSwarm")
        counts = self.swarm.unit_start_locations.num_unit_probs
        active = {self.swarm.num_units} if counts is None else {n for n, weight in counts.items() if weight > 0}
        if self.task == "single_locomotion" and active != {1}:
            raise ValueError("SingleLocomotion requires one active robot")
        if self.task == "connected_locomotion" and (min(active) < 2 or self.swarm.initialization != "connected"):
            raise ValueError("ConnectedLocomotion requires at least two pre-connected robots")
        if self.task == "pair_docking" and (active != {2} or self.swarm.initialization != "separate"):
            raise ValueError("PairDocking requires two separately initialized robots")
        if self.docking_pair is not None and (
                len(self.docking_pair) != 2 or any(not 0 <= index < self.swarm.config.limbs_per_unit
                                                    for index in self.docking_pair)):
            raise ValueError("docking_pair must index one connector on each robot")
        if (self.stable_connection_steps < 1 or self.stable_connection_distance <= 0
                or not 0 < self.stable_connection_normal_cos <= 1 or self.max_docking_penetration < 0):
            raise ValueError("Invalid docking stability thresholds")

    def get_settings(self) -> dict[str, Any]:
        settings = super().get_settings()
        settings.update(
            scenario_type=self.task,
            allow_reconfiguration=self.allow_reconfiguration,
            docking_pair=self.docking_pair,
            stable_connection_steps=self.stable_connection_steps,
            stable_connection_distance=self.stable_connection_distance,
            stable_connection_normal_cos=self.stable_connection_normal_cos,
            max_docking_penetration=self.max_docking_penetration,
        )
        for name in (
            "docking_alignment_weight", "docking_connection_reward", "docking_hold_reward",
            "success_reward", "energy_penalty", "joint_limit_penalty", "collision_penalty",
        ):
            settings["reward_weights"][name] = getattr(self, name)
        return settings

    def get_single_observation_space(self) -> spaces.Dict:
        if self.task == "pair_docking":
            return make_observation_space(self, global_obs_dim=2 * self.swarm.config.limbs_per_unit)
        return super().get_single_observation_space()

    def create_runtime(self, *, bindings: MJWRuntimeBindings, runtime_metadata: MJWMoveToGoalRuntimeMetadata) -> Any:
        return CustomRobotRuntime(scenario=self, bindings=bindings, runtime_metadata=runtime_metadata)


class CustomRobotRuntime(MoveToGoalMJWScenarioRuntime):
    def __init__(
        self, *, scenario: MJWCustomRobotScenario, bindings: MJWRuntimeBindings, runtime_metadata: MJWMoveToGoalRuntimeMetadata,
    ) -> None:
        super().__init__(scenario=scenario, bindings=bindings, runtime_metadata=runtime_metadata)
        self.scenario = scenario
        count = scenario.swarm.config.limbs_per_unit
        self._hold_steps = torch.zeros((bindings.num_envs, count, count), device=bindings.device, dtype=torch.long)
        self._docking_potential = torch.zeros_like(self.progress)
        self._connected = torch.zeros_like(bindings.current_step, dtype=torch.bool)
        self._energy = torch.zeros_like(self.progress)
        self._qpos_indices = torch.as_tensor(bindings.metadata.qpos_indices[:, 7:], device=bindings.device)
        self._qvel_indices = torch.as_tensor(bindings.metadata.qvel_indices, device=bindings.device)
        self._ctrl_indices = torch.as_tensor(bindings.metadata.ctrl_indices, device=bindings.device)
        self._body_indices = torch.as_tensor(bindings.metadata.connector_body_indices[:2], device=bindings.device)
        model = bindings.host_model
        geom_agents = geom_unit_indices(model, scenario.swarm.config.unit_prefixes)
        self._geom_agent = wp.array(geom_agents, dtype=int, device=bindings.wp_device)
        self._active_wp = wp.from_torch(bindings.units_active_mask)
        self._penetration = torch.zeros_like(self.progress)
        self._penetration_wp = wp.from_torch(self._penetration)
        hinge_ids = bindings.metadata.joint_ids
        self._limited = torch.as_tensor(model.jnt_limited[hinge_ids], device=bindings.device)
        self._ranges = torch.as_tensor(model.jnt_range[hinge_ids], device=bindings.device, dtype=torch.float32)
        self._gears = torch.as_tensor(model.actuator_gear[bindings.metadata.ctrl_indices, 0],
                                      device=bindings.device, dtype=torch.float32)
        self._torque_limits = torch.as_tensor(model.jnt_actfrcrange[hinge_ids, 1],
                                              device=bindings.device, dtype=torch.float32)
        self._dock_target = torch.zeros((bindings.num_envs, 2 * count), device=bindings.device)
        self._connector_ids = torch.arange(count, device=bindings.device)
        if scenario.docking_pair is not None:
            first, second = scenario.docking_pair
            self._dock_target[:, [first, count + second]] = 1

    @property
    def global_obs(self) -> torch.Tensor:
        if self.scenario.task == "pair_docking":
            return self._dock_target
        return super().global_obs

    def apply_reset_batch(self, *, world_idx: torch.Tensor, reset_batch: Any) -> None:
        super().apply_reset_batch(world_idx=world_idx, reset_batch=reset_batch)
        self._reset_task_state(world_idx)

    def apply_settled_reset_batch(self, *, world_idx: torch.Tensor, snapshots: list[Any]) -> None:
        super().apply_settled_reset_batch(world_idx=world_idx, snapshots=snapshots)
        self._reset_task_state(world_idx)

    def _reset_task_state(self, world_idx: torch.Tensor) -> None:
        self._hold_steps[world_idx] = 0
        self._energy[world_idx] = 0
        self._connected[world_idx] = False
        if self.scenario.task == "pair_docking":
            self._docking_potential[world_idx] = self._docking_features(world_idx)[0]

    def _docking_features(self, world_idx: slice | torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        positions = self.bindings.xpos[world_idx][:, self._body_indices]
        normals = self.bindings.xmat[world_idx][:, self._body_indices, :, 2]
        distance = torch.linalg.vector_norm(positions[:, 0, :, None] - positions[:, 1, None, :], dim=-1)
        facing = (normals[:, 0, :, None] * normals[:, 1, None, :]).sum(dim=-1)
        connected = (
            (self.bindings.partner_unit[world_idx, 0, :, None] == 1)
            & (self.bindings.partner_connector[world_idx, 0, :, None] == self._connector_ids)
        )
        quality = (
            (distance <= self.scenario.stable_connection_distance)
            & (facing <= -self.scenario.stable_connection_normal_cos)
        )
        potential = -distance - self.scenario.docking_alignment_weight * (1.0 + facing)
        if self.scenario.docking_pair is not None:
            first, second = self.scenario.docking_pair
            target = (self._connector_ids[:, None] == first) & (self._connector_ids[None, :] == second)
            connected = connected & target
            return potential[:, first, second], connected.any(dim=(1, 2)), connected & quality
        return potential.amax(dim=(1, 2)), connected.any(dim=(1, 2)), connected & quality

    def _docking_step(self, stable_mask: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, dict[str, torch.Tensor]]:
        potential, connected, good_connection = self._docking_features(slice(None))
        progress = (potential - self._docking_potential) * self.scenario.progress_reward_weight
        self._docking_potential.copy_(torch.where(stable_mask, potential, self._docking_potential))
        new_connection = stable_mask & connected & ~self._connected
        self._connected.copy_(stable_mask & connected)
        good_connection &= (self._penetration <= self.scenario.max_docking_penetration)[:, None, None]
        self._hold_steps.copy_(torch.where(stable_mask[:, None, None] & good_connection, self._hold_steps + 1, 0))
        success = (self._hold_steps >= self.scenario.stable_connection_steps).any(dim=(1, 2))
        connection_reward = new_connection.float() * self.scenario.docking_connection_reward
        connection_reward += good_connection.any(dim=(1, 2)).float() * self.scenario.docking_hold_reward
        return progress + connection_reward, success, {
            "docking_progress": progress, "connection_reward": connection_reward,
        }

    def compute_step_rewards(self, *, stable_mask: torch.Tensor) -> MJWStepResult:
        bindings = self.bindings
        scenario = self.scenario
        active = bindings.units_active_mask
        active_count = active.sum(dim=1).clamp_min(1)
        contact = bindings.data.contact
        self._penetration.zero_()
        wp.launch(
            max_robot_contact_penetration, dim=contact.dist.shape[0],
            inputs=[bindings.data.nacon, contact.geom, contact.worldid, contact.dist, self._geom_agent, self._active_wp],
            outputs=[self._penetration_wp], device=bindings.wp_device,
        )
        if scenario.task == "pair_docking":
            reward, success, terms = self._docking_step(stable_mask)
        else:
            progress = super().compute_step_rewards(stable_mask=stable_mask)
            distance = torch.linalg.vector_norm(self._get_unit_xy() - self.goal_position[:, None], dim=-1)
            success = ((distance <= scenario.goal_radius) | ~active).all(dim=1) & stable_mask
            reward, terms = progress.reward, progress.info["reward_terms"]

        dt = scenario.timestep * scenario.action_repeat
        velocity = bindings.qvel[:, self._qvel_indices]
        torque = (bindings.ctrl[:, self._ctrl_indices] * self._gears).clamp(-self._torque_limits, self._torque_limits)
        work = (torque * velocity[..., 6:]).abs().sum(dim=-1) * dt
        work = torch.where(active & stable_mask[:, None], work, 0.0).sum(dim=-1)
        self._energy.add_(work)
        joint_position = bindings.qpos[:, self._qpos_indices]
        half_range = (self._ranges[..., 1] - self._ranges[..., 0]) * 0.5
        near_limit = self._limited & (
            (joint_position - self._ranges.mean(dim=-1)).abs() > 0.95 * half_range
        )
        limit_cost = (near_limit.sum(dim=-1) * active).sum(dim=1) / active_count
        speed = torch.linalg.vector_norm(velocity[..., :2], dim=-1)
        speed = torch.where(active & stable_mask[:, None], speed, 0.0).sum(dim=1) / active_count
        bonus = success.float() * scenario.success_reward
        energy_cost = -scenario.energy_penalty * work
        joint_cost = -scenario.joint_limit_penalty * limit_cost
        collision_cost = -scenario.collision_penalty * self._penetration
        terms.update(success=bonus, energy=energy_cost, joint_limit=joint_cost, collision=collision_cost)
        return MJWStepResult(
            reward=reward + bonus + energy_cost + joint_cost + collision_cost,
            terminations=success,
            info={
                "success": success, "mean_planar_speed": speed,
                "episode_mechanical_work": self._energy.clone(),
                "robot_contact_penetration": self._penetration.clone(),
                "time_to_success": torch.where(success, bindings.current_step * dt, 0.0),
                "reward_terms": terms,
            },
        )


def _custom_scenario(
    task: CustomRobotTask, *, seed: int | None = None, swarm: URDFTetraSwarm, **kwargs: object,
) -> MJWCustomRobotScenario:
    defaults: dict[str, object] = {
        "goal": RelativePolarGoalConfig(distance=3.0, angle=0.0),
        "goal_radius": 0.45,
        "visualize_goal": task != "pair_docking",
        "allow_reconfiguration": task != "connected_locomotion",
        "connection_dist_threshold": swarm.connector.distance_threshold,
        "connection_angle_threshold": -math.cos(
            math.radians(swarm.connector.normal_angle_tolerance_deg)
        ),
    }
    if swarm.dock_spawn_gap is not None and task == "pair_docking":
        defaults["reset_settle_time"] = 0.0
    return MJWCustomRobotScenario(
        task=task, swarm=swarm, seed=seed, **_preset_kwargs(MOVE_TO_GOAL_SCENARIO_KWARGS, defaults, overrides=kwargs),
    )


def single_locomotion(**kwargs: object) -> MJWCustomRobotScenario:
    return _custom_scenario("single_locomotion", **kwargs)


def pair_docking(**kwargs: object) -> MJWCustomRobotScenario:
    return _custom_scenario("pair_docking", **kwargs)


def connected_locomotion(**kwargs: object) -> MJWCustomRobotScenario:
    return _custom_scenario("connected_locomotion", **kwargs)
