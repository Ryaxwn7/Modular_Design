from __future__ import annotations

import argparse
import json
import time
import tomllib
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import torch

from swarmbots import evaluate_policy, make_env, make_scenario
from swarmbots.benchmark import record_policy
from swarmbots.learn.benchmark_policy import BenchmarkPolicy
from swarmbots.learn.checkpoint_recording import record_checkpoint
from swarmbots.learn.training import make_training, train
from swarmbots.mjw_env.parameter_distributions import UniformDistParams
from swarmbots.mjw_env.swarm.custom_urdf_swarm import DEFAULT_TETRA_MASS_KG, URDFConnectorConfig, URDFTetraSwarm
from swarmbots.mjw_env.swarm.mjw_homogeneous_swarm import MJWPreConnectedUnitLocationsConfig
from swarmbots.mjw_env.swarm.urdf_robot import DEFAULT_MOTOR_MASS_FRACTION, URDFJointControl
from swarmbots.scenario_presets.move_to_goal_config import AbsoluteGoalConfig, RelativePolarGoalConfig


@dataclass
class RunConfig:
    benchmark: str
    algorithm: str
    total_timesteps: int
    num_envs: int
    seed: int
    device: str
    episode_length: int | None
    scenario_kwargs: dict[str, Any]
    training_kwargs: dict[str, Any]
    env_kwargs: dict[str, Any]

    def environment_options(self) -> dict[str, Any]:
        return {
            "num_envs": self.num_envs, "seed": self.seed, "device": self.device,
            "episode_length": self.episode_length, "scenario_kwargs": self.scenario_kwargs,
        }


def load_config(path: Path, overrides: list[str], *, benchmark_id: str | None = None) -> RunConfig:
    with path.open("rb") as file:
        data = tomllib.load(file)
    parsed = {}
    for override in overrides:
        if "=" not in override:
            raise ValueError("Use --set dotted.key=value with a TOML value")
        name, value = override.split("=", 1)
        parsed[name] = tomllib.loads("value=" + value)["value"]

    benchmark = benchmark_id or parsed.get("benchmark", data.get("benchmark"))
    task_scenarios = data.pop("task_scenarios", {})
    if task_scenarios and benchmark not in task_scenarios:
        raise ValueError(f"{path} has no scenario settings for {benchmark!r}")
    data["scenario"] = {**data.get("scenario", {}), **task_scenarios.get(benchmark, {})}
    for name, value in parsed.items():
        if name == "benchmark":
            continue
        *parents, key = name.split(".")
        table = data
        for parent in parents:
            table = table.setdefault(parent, {})
        table[key] = value

    data.pop("mechanical_analysis", None)
    robot = data.pop("robot")
    control = data.pop("control", {})
    scenario = data.pop("scenario", {})
    observation = data.pop("observation", {})
    if observation and observation != {"mode": "simulator_full"}:
        raise ValueError("Only simulator_full observations are available")
    simulation = data.pop("simulation", {})
    training = data.pop("training", {})
    swarm = data.pop("swarm", {})
    connector = data.pop("connector", {})
    env_kwargs = data.pop("environment", {})
    data.pop("benchmark", None)
    if not isinstance(benchmark, str):
        raise ValueError("A benchmark ID is required")
    if data:
        raise ValueError(f"Unknown configuration sections: {', '.join(data)}")
    for key in ("swarm_start_x", "swarm_start_y", "wall_distance"):
        value = scenario.get(key)
        if isinstance(value, dict):
            scenario[key] = UniformDistParams(**value)
    if "goal" in scenario:
        goal = scenario["goal"].copy()
        kind = goal.pop("type", "relative")
        goal_types = {"relative": RelativePolarGoalConfig, "absolute": AbsoluteGoalConfig}
        scenario["goal"] = goal_types[kind](**goal)

    robot_type = robot.pop("type")
    mass_kg = robot.pop("mass_kg", DEFAULT_TETRA_MASS_KG)
    motor_mass_fraction = robot.pop("motor_mass_fraction", DEFAULT_MOTOR_MASS_FRACTION)
    use_urdf_mass = robot.pop("use_urdf_mass", False)
    if robot_type == "custom_urdf":
        seeds = swarm.pop("pool_seeds", {"start": 10000, "count": 100})
        probabilities = swarm.pop("active_agent_counts", None)
        if probabilities is not None:
            probabilities = {int(count): weight for count, weight in probabilities.items()}
        locations = MJWPreConnectedUnitLocationsConfig(
            num_units=swarm.pop("max_agents", 4), num_unit_probs=probabilities,
            pool_seeds=range(seeds["start"], seeds["start"] + seeds["count"]),
            **swarm.pop("locations", {}),
        )
        urdf_path = path.parent / robot.pop("urdf_path")
        leg_diameter_m = robot.pop("leg_diameter_m", None)
        mode = control.pop("mode", "torque")
        if swarm.get("dock_spawn_gap") is False:
            swarm.pop("dock_spawn_gap")
        scenario["swarm"] = URDFTetraSwarm(
            urdf_path, locations, connector=URDFConnectorConfig(**connector),
            length_scale=robot.pop("length_scale", 1.0),
            leg_diameter_m=None if leg_diameter_m is False else leg_diameter_m,
            mass_kg=None if use_urdf_mass else mass_kg, motor_mass_fraction=motor_mass_fraction,
            yaw=URDFJointControl(control_mode=mode, **control.pop("yaw", {})),
            pitch=URDFJointControl(control_mode=mode, **control.pop("pitch", {})),
            **swarm,
        )
    elif robot_type == "native":
        robot.pop("urdf_path", None)
        control.pop("mode", None)
    else:
        raise ValueError(f"Unknown robot type {robot_type!r}")
    if "actuator_strength" in control:
        scenario.setdefault("actuator_strength", control.pop("actuator_strength"))
    if robot or control:
        raise ValueError(f"Unknown robot or control settings: {', '.join((*robot, *control))}")
    for name in ("timestep", "action_repeat"):
        if name in simulation:
            scenario.setdefault(name, simulation.pop(name))
    device = simulation.pop("device", "cuda")
    num_envs = simulation.pop("num_envs", 128)
    episode_length = simulation.pop("episode_length", None)
    if simulation:
        raise ValueError(f"Unknown simulation settings: {', '.join(simulation)}")
    training.setdefault("use_nop", False)
    if training.get("model_scale") == "custom":
        training["model_scale"] = None
    return RunConfig(
        benchmark, training.pop("algorithm", "mappo__deepset_critic"),
        training.pop("total_timesteps", 10_000_000), num_envs,
        training.pop("seed", 42), device, episode_length, scenario, training, env_kwargs,
    )


def add_robot_config_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--robot-config", type=Path, help="TOML robot and scenario configuration")
    parser.add_argument("--robot-set", action="append", default=[], help="override a TOML key in --robot-config")


def load_robot_config_argument(args: argparse.Namespace) -> RunConfig | None:
    if args.robot_config is None:
        if args.robot_set:
            raise ValueError("--robot-set requires --robot-config")
        return None
    return load_config(args.robot_config, args.robot_set, benchmark_id=args.benchmark_id)


def random_actions(env: Any, generator: torch.Generator) -> dict[str, torch.Tensor]:
    result = {}
    for name, space in env.single_action_space.items():
        values = torch.rand((env.num_envs, *space.shape), generator=generator, device=env.device)
        if name == "connectors" and not env.scenario.continuous_connector_actions:
            result[name] = values >= 0.5
        else:
            result[name] = 2 * values - 1
    return result


def smoke(config: RunConfig, steps: int) -> None:
    env = make_env(config.benchmark, **config.environment_options(), **config.env_kwargs)
    try:
        generator = torch.Generator(device=env.device).manual_seed(config.seed)
        synchronize = torch.cuda.synchronize if env.device.type == "cuda" else lambda _device: None
        env.reset(seed=config.seed)
        actions = random_actions(env, generator)
        env.step(actions)
        synchronize(env.device)
        start = time.perf_counter()
        observations, _ = env.reset(seed=config.seed)
        synchronize(env.device)
        reset_seconds = time.perf_counter() - start
        start = time.perf_counter()
        unstable = torch.zeros((), device=env.device, dtype=torch.bool)
        for _ in range(steps):
            observations, _, _, _, info = env.step(actions)
            unstable |= info["reward_terms"]["simulation_instability"].ne(0).any()
        if bool(unstable):
            raise RuntimeError("Unstable simulation")
        synchronize(env.device)
        elapsed = time.perf_counter() - start
        if not all(bool(value.isfinite().all()) for value in observations.values()):
            raise RuntimeError("Non-finite observations")
        print(json.dumps({
            "num_envs": env.num_envs, "robots": env.scenario.swarm.num_units,
            "equalities": env._host_model.neq, "reset_seconds": reset_seconds,
            "world_steps_per_second": steps * env.num_envs / elapsed,
            **env.get_settings()["physics_workspace_caps"],
        }))
    finally:
        env.close()


def evaluate(config: RunConfig, checkpoint: Path, episodes: int) -> None:
    env_options = config.environment_options()
    env_options["num_envs"] = episodes
    trainer = make_training(
        config.benchmark, config.algorithm, **env_options,
        **config.training_kwargs, env_kwargs=config.env_kwargs,
    )
    try:
        trainer.load(checkpoint, restore_optimizer_state=False)
        result = evaluate_policy(
            policy=BenchmarkPolicy(trainer.policy, trainer.env), benchmark_id=config.benchmark, **env_options,
            num_episodes=episodes, action_mode="deterministic", env_kwargs=config.env_kwargs,
        )
        print(json.dumps(result.to_dict(), indent=2))
    finally:
        trainer.env.close()


def visualize(config: RunConfig) -> None:
    import mujoco
    import mujoco.viewer
    import numpy as np

    env = make_env(config.benchmark, **{**config.environment_options(), "num_envs": 1}, **config.env_kwargs)
    try:
        env.reset(seed=config.seed)
        model = env._host_model
        data = mujoco.MjData(model)
        joints = env._n_actuators
        connectors = env._n_connectors
        agents = env.scenario.swarm.num_units
        selected = [0, 0, 0]
        pending_key: list[str] = []
        random_mode = False
        generator = torch.Generator(device=env.device).manual_seed(config.seed)
        actions = {
            "actuators": torch.zeros((1, agents, joints), device=env.device),
            "connectors": torch.zeros((1, agents, connectors), device=env.device),
        }
        print("A robot | J joint | C connector | +/- torque | L request | U release | "
              "Space zero | R random | T state | Backspace reset")
        with mujoco.viewer.launch_passive(model, data, key_callback=lambda key: pending_key.append(chr(key).lower())) as viewer:
            viewer.opt.frame = mujoco.mjtFrame.mjFRAME_SITE
            while viewer.is_running():
                started = time.perf_counter()
                for key in pending_key[:]:
                    robot, joint, connector = selected
                    if key in ("a", "j", "c"):
                        index = ("a", "j", "c").index(key)
                        count = (agents, joints, connectors)[index]
                        selected[index] = (selected[index] + 1) % count
                        print("robot, joint, connector", selected)
                    elif key in ("+", "=", "-"):
                        axis = actions["actuators"][0, robot, joint]
                        axis.add_(-0.2 if key == "-" else 0.2).clamp_(-1, 1)
                    elif key in ("l", "u"):
                        release = -1 if env.scenario.continuous_connector_actions else 0
                        actions["connectors"][0, robot, connector] = 1 if key == "l" else release
                    elif key == " ":
                        for action in actions.values():
                            action.zero_()
                    elif key == "r":
                        random_mode = not random_mode
                    elif key in ("\b", chr(259)):
                        env.reset()
                    elif key == "t":
                        print("hinge q", env._qpos[0, env._qpos_indices[:, 7:]].tolist())
                        topology = env.get_connector_topology()
                        for name, value in topology.items():
                            print(name, value[0].tolist())
                    pending_key.remove(key)
                env.step(random_actions(env, generator) if random_mode else actions)
                with viewer.lock():
                    for name in ("qpos", "qvel", "eq_active", "mocap_pos", "mocap_quat"):
                        np.copyto(getattr(data, name), getattr(env, "_" + name)[0].detach().cpu().numpy())
                    mujoco.mj_forward(model, data)
                viewer.sync()
                time.sleep(max(0.0, model.opt.timestep * env.action_repeat - (time.perf_counter() - started)))
    finally:
        env.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Run SwarmBots with a custom URDF.")
    parser.add_argument("command", choices=("smoke", "train", "evaluate", "record", "view"))
    parser.add_argument("--config", type=Path, default=Path("configs/robots/tetrahedral.toml"))
    parser.add_argument("--set", action="append", default=[], help="Override a dotted TOML key")
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--output", type=Path, default=Path("runs/custom_robot"))
    parser.add_argument("--steps", type=int, default=100)
    parser.add_argument("--episodes", type=int, default=4)
    args = parser.parse_args()
    config = load_config(args.config, args.set)
    if args.command == "smoke":
        if args.steps < 1:
            parser.error("--steps must be positive")
        smoke(config, args.steps)
    elif args.command == "train":
        train(
            config.benchmark, config.algorithm, total_timesteps=config.total_timesteps,
            run_dir=args.output, load_path=args.checkpoint, **config.environment_options(),
            **config.training_kwargs, env_kwargs=config.env_kwargs,
        )
    elif args.command == "evaluate":
        if args.checkpoint is None:
            parser.error("evaluate requires --checkpoint")
        evaluate(config, args.checkpoint, args.episodes)
    elif args.command == "record":
        options = config.environment_options()
        options.pop("num_envs")
        if args.checkpoint is None:
            scenario = make_scenario(config.benchmark, seed=config.seed, **config.scenario_kwargs)
            action_space = scenario.get_single_action_space()

            def zero_policy(observations: Any, episode_starts: torch.Tensor) -> dict[str, torch.Tensor]:
                mask = observations["agent_mask"]
                return {
                    name: torch.zeros((mask.shape[0], *space.shape), device=mask.device)
                    for name, space in action_space.items()
                }

            record_policy(
                policy=zero_policy, benchmark_id=config.benchmark, num_episodes=args.episodes,
                video_folder=args.output, **options, env_kwargs=config.env_kwargs,
            )
        else:
            policy_options = {key: value for key, value in config.training_kwargs.items()
                              if key in {"model_scale", "use_nop", "policy_kwargs", "continuous_action_dist"}}
            record_checkpoint(
                args.checkpoint, config.benchmark, config.algorithm, num_episodes=args.episodes,
                video_folder=args.output, **options, **policy_options, env_kwargs=config.env_kwargs,
            )
    else:
        visualize(config)


if __name__ == "__main__":
    main()
