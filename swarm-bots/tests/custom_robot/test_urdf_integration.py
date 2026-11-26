from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest
import torch

from swarmbots import make_env
from swarmbots.mjw_env.scenarios.base_mjw_scenario import mjw_forward
from swarmbots.mjw_env.swarm.custom_urdf_swarm import URDFConnectorConfig, URDFTetraSwarm
from swarmbots.mjw_env.swarm.mjw_homogeneous_swarm import MJWPreConnectedUnitLocationsConfig

URDF = Path(__file__).resolve().parents[2] / "tetrahedral_4leg_continuous_yaw_pitch_120deg.urdf"

DEVICE = pytest.mark.parametrize("device", [
    "cpu", pytest.param("cuda", marks=[
        pytest.mark.cuda, pytest.mark.skipif(not torch.cuda.is_available(), reason="CUDA unavailable"),
    ]),
])


def swarm(count: int, *, probabilities: dict[int, float] | None = None, **kwargs: Any) -> URDFTetraSwarm:
    return URDFTetraSwarm(
        URDF, MJWPreConnectedUnitLocationsConfig(count, num_unit_probs=probabilities, pool_seeds=range(20, 24)),
        **kwargs,
    )


def axis_rotation(axis: np.ndarray | list[float], angle: float) -> np.ndarray:
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)


def origin(node: ET.Element) -> tuple[np.ndarray, np.ndarray]:
    item = node.find("origin")
    if item is None:
        return np.zeros(3), np.eye(3)
    roll, pitch, yaw = np.fromstring(item.get("rpy", "0 0 0"), sep=" ")
    rotation = axis_rotation([0, 0, 1], yaw) @ axis_rotation([0, 1, 0], pitch) @ axis_rotation([1, 0, 0], roll)
    return np.fromstring(item.get("xyz", "0 0 0"), sep=" "), rotation


@pytest.mark.parametrize("scale", [1.0, 0.103])
def test_urdf_forward_kinematics_and_inertia(scale: float) -> None:
    custom = swarm(2, mass_kg=None, length_scale=scale)
    model = custom.create_swarm_spec().compile()
    data = mujoco.MjData(model)
    xml = ET.parse(URDF).getroot()
    rng = np.random.default_rng(22)
    assert (model.nq, model.nv, model.nu, model.neq) == (30, 28, 16, 128)
    assert sum(model.body_mass) == 18
    max_position_error, max_angle_error = 0.0, 0.0
    for prefix in custom.config.unit_prefixes:
        root = model.joint(prefix + "-free")
        assert model.jnt_type[root.id] == mujoco.mjtJoint.mjJNT_FREE
        collision_geoms = [geom for geom in range(model.ngeom)
                           if model.geom_contype[geom] and model.body(model.geom_bodyid[geom]).name.startswith(prefix)]
        geom_radii = np.linalg.norm(model.geom_size[collision_geoms, :2], axis=1)
        for _ in range(20):
            root_position = rng.uniform(-3, 3, size=3)
            quat = rng.normal(size=4)
            quat /= np.linalg.norm(quat)
            root_matrix = np.empty(9)
            mujoco.mju_quat2Mat(root_matrix, quat)
            transforms = {"base_link": (root_position, root_matrix.reshape(3, 3))}
            data.qpos[root.qposadr[0]:root.qposadr[0] + 7] = np.r_[root_position, quat]

            for node in xml.findall("joint"):
                parent = node.find("parent").attrib["link"]
                child = node.find("child").attrib["link"]
                position, rotation = origin(node)
                parent_position, parent_rotation = transforms[parent]
                joint_type = node.attrib["type"]
                hinge_position = parent_position + parent_rotation @ (position * scale)
                hinge_rotation = parent_rotation @ rotation
                if joint_type != "fixed":
                    hinge = model.joint(prefix + node.attrib["name"])
                    axis = np.fromstring(node.find("axis").attrib["xyz"], sep=" ")
                    assert model.jnt_type[hinge.id] == mujoco.mjtJoint.mjJNT_HINGE
                    np.testing.assert_allclose(model.jnt_axis[hinge.id], axis, atol=1e-12)
                    if joint_type == "continuous":
                        assert not model.jnt_limited[hinge.id]
                        angle = rng.uniform(-8 * np.pi, 8 * np.pi)
                    else:
                        assert model.jnt_limited[hinge.id]
                        np.testing.assert_allclose(model.jnt_range[hinge.id], [-2*np.pi/3, 2*np.pi/3], atol=1e-12)
                        angle = rng.uniform(*model.jnt_range[hinge.id])
                    data.qpos[hinge.qposadr[0]] = angle
                    hinge_rotation = hinge_rotation @ axis_rotation(axis, angle)
                transforms[child] = (hinge_position, hinge_rotation)

            mujoco.mj_forward(model, data)
            if scale < 1.0:
                radii = np.linalg.norm(data.geom_xpos[collision_geoms] - root_position, axis=1) + geom_radii
                assert radii.max() <= 0.10
            for link, (position, rotation) in transforms.items():
                name = custom.robot.get_settings()["body_name_mapping"].get(link, link)
                body = model.body(prefix + name).id
                if scale < 1.0 and link in custom.robot.dock_links:
                    assert np.linalg.norm(data.xpos[body] - root_position) <= 0.10
                max_position_error = max(max_position_error, np.linalg.norm(data.xpos[body] - position))
                delta = rotation.T @ data.xmat[body].reshape(3, 3)
                max_angle_error = max(max_angle_error, math.acos(np.clip((np.trace(delta) - 1) / 2, -1, 1)))

        for link in xml.findall("link"):
            name = link.attrib["name"]
            mapped = custom.robot.get_settings()["body_name_mapping"].get(name, name)
            bid = model.body(prefix + mapped).id
            inertial = link.find("inertial")
            if inertial is None:
                assert model.body_mass[bid] == 0
                site = model.site(prefix + mapped + "-site")
                assert site.bodyid[0] == bid
                continue
            expected_pos, expected_rotation = origin(inertial)
            np.testing.assert_allclose(model.body_ipos[bid], expected_pos * scale, atol=1e-12)
            assert model.body_mass[bid] == float(inertial.find("mass").attrib["value"])
            matrix = np.array([[float(inertial.find("inertia").attrib["i" + "".join(sorted(a + b))])
                                for a in "xyz"] for b in "xyz"])
            rotation = np.empty(9)
            mujoco.mju_quat2Mat(rotation, model.body_iquat[bid])
            rotation = rotation.reshape(3, 3)
            actual = rotation @ np.diag(model.body_inertia[bid]) @ rotation.T
            np.testing.assert_allclose(actual, scale**2 * (expected_rotation @ matrix @ expected_rotation.T), atol=1e-12)

    print(f"FK errors {max_position_error:.3g} m and {max_angle_error:.3g} rad")
    assert max_position_error < 1e-5
    assert max_angle_error < 1e-5
    collision = model.geom_contype != 0
    assert np.count_nonzero(model.geom_type[collision] == mujoco.mjtGeom.mjGEOM_CYLINDER) == 16


@pytest.mark.parametrize("config_name", ["tetrahedral.toml", "tetrahedral_wall.toml"])
def test_example_compact_robot_has_two_centimeter_legs_and_preserves_mass(config_name: str) -> None:
    from examples.custom_robot import load_config

    config = URDF.parent / "configs/robots" / config_name
    compact = load_config(config, []).scenario_kwargs["swarm"].robot
    scale = compact.length_scale
    assert 0.19 < 2 * compact.extent <= 0.20
    assert compact.mass_kg == pytest.approx(0.7)
    model = compact.build_unit_spec().compile()
    baseline = swarm(1, length_scale=scale).robot.build_unit_spec().compile()
    cylinders = model.geom_type == mujoco.mjtGeom.mjGEOM_CYLINDER
    assert cylinders.sum() == 16
    np.testing.assert_allclose(model.geom_size[cylinders, 0], 0.01, atol=1e-12)
    np.testing.assert_allclose(model.geom_size[cylinders, 1:], baseline.geom_size[cylinders, 1:], atol=1e-12)
    np.testing.assert_allclose(model.geom_size[~cylinders], baseline.geom_size[~cylinders], atol=1e-12)
    for attribute in ("geom_pos", "body_ipos", "body_pos", "body_quat", "site_size"):
        np.testing.assert_allclose(getattr(model, attribute), getattr(baseline, attribute), atol=1e-12)
    np.testing.assert_allclose(model.body_mass, baseline.body_mass, atol=1e-12)
    leg = model.body("leg_1_lower")
    radial_moment = 0.14 / 9 * (0.01**2 - (0.05 * scale)**2)
    np.testing.assert_allclose(
        leg.inertia - baseline.body(leg.name).inertia, radial_moment * np.array([0.25, 0.25, 0.5]), atol=1e-12,
    )

    data = mujoco.MjData(model)
    collision = (model.geom_contype != 0) & cylinders
    radii = np.linalg.norm(model.geom_size[collision, :2], axis=1)
    rng = np.random.default_rng(582)
    for _ in range(40):
        data.qpos[7::2] = rng.uniform(-np.pi, np.pi, size=4)
        data.qpos[8::2] = rng.uniform(-2 * np.pi / 3, 2 * np.pi / 3, size=4)
        mujoco.mj_forward(model, data)
        assert (np.linalg.norm(data.geom_xpos[collision], axis=1) + radii).max() <= 0.10


def test_default_mass_is_concentrated_at_motor_joints() -> None:
    custom = swarm(2)
    corrected = custom.create_swarm_spec().compile()
    source = swarm(2, mass_kg=None).create_swarm_spec().compile()
    np.testing.assert_allclose(corrected.body_mass.sum(), 1.4, atol=1e-12)
    structural_scale = 0.14 / 9
    for unit, prefix in enumerate(custom.config.unit_prefixes):
        root = corrected.body(prefix + "-main_body")
        assert root.mass[0] == pytest.approx(structural_scale)
        motor_body_ids = corrected.jnt_bodyid[
            [corrected.joint(prefix + name).id for name in custom.robot.joint_names]
        ]
        extra_mass = corrected.body_mass[motor_body_ids] - structural_scale * source.body_mass[motor_body_ids]
        np.testing.assert_allclose(extra_mass, 0.07, atol=1e-12)
        dock_ids = [corrected.body(custom.config.get_connector_name(unit, leg)).id for leg in range(4)]
        np.testing.assert_array_equal(corrected.body_mass[dock_ids], 0.0)

        lower = corrected.body(prefix + "leg_1_lower")
        structure_center = np.array([0.0, 0.0, 0.25])
        expected_center = structure_center * structural_scale / lower.mass[0]
        np.testing.assert_allclose(lower.ipos, expected_center, atol=1e-12)
        # For two masses on the joint's local Z axis, the inertia shifts only along X and Y.
        shift = 0.07 * np.sum(expected_center**2) + structural_scale * np.sum((structure_center - expected_center)**2)
        axis = np.empty(9)
        mujoco.mju_quat2Mat(axis, lower.iquat)
        axis = axis.reshape(3, 3)
        expected = np.diag([0.021458333 * structural_scale + shift] * 2 + [0.00125 * structural_scale])
        np.testing.assert_allclose(axis @ np.diag(lower.inertia) @ axis.T, expected, atol=1e-12)


@DEVICE
@pytest.mark.parametrize("num_envs", [1, 2, 32])
def test_single_world_batch(num_envs: int, device: str) -> None:
    env = make_env(
        "CustomRobot-SingleLocomotion-v0", num_envs=num_envs, device=device,
        scenario_kwargs={"swarm": swarm(1, initialization="single"), "reset_settle_time": 0.12,
                         "action_repeat": 2, "compile_reward_kernel": False},
    )
    try:
        obs, _ = env.reset(seed=4)
        assert obs["local_obs"].shape == (num_envs, 1, 71)
        for step in range(15):
            actions = {
                "actuators": torch.zeros((num_envs, 1, 8), device=device) if step == 0
                else 2 * torch.rand((num_envs, 1, 8), device=device) - 1,
                "connectors": torch.zeros((num_envs, 1, 4), device=device),
            }
            obs, reward, terminated, _, info = env.step(actions)
            assert torch.isfinite(reward).all() and torch.isfinite(obs["local_obs"]).all()
            assert not info["reward_terms"]["simulation_instability"].any()
            assert not terminated.any()
        for _ in range(3):
            env.reset(seed=4)
            assert not env._eq_active.any()
    finally:
        env.close()


@DEVICE
@pytest.mark.parametrize("count,initialization,topology", [
    (2, "separate", "chain"), (4, "connected", "tree"), (5, "connected", "star"),
    (8, "connected", "chain"), (8, "connected", "random_tree"), (8, "partial_connected", "tree"),
])
def test_pool_layout_and_settling(count: int, initialization: str, topology: str, device: str) -> None:
    custom = swarm(count, initialization=initialization, topology=topology, connected_units=3)
    env = make_env(
        "SwarmBots-MoveToGoal-v0", num_envs=1, device=device,
        scenario_kwargs={"swarm": custom, "reset_settle_time": 0.12, "compile_reward_kernel": False},
    )
    try:
        for sample in range(env._pool.size):
            positions = env._pool.positions[sample].cpu().numpy()
            distances = np.linalg.norm(positions[:, None] - positions, axis=-1)
            assert np.all(distances[np.triu_indices(count, k=1)] >= 2 * custom.robot.collision_extent)
        obs, _ = env.reset(seed=0)
        expected = count - 1 if initialization == "connected" else 2 if initialization == "partial_connected" else 0
        assert env._eq_active.sum() == expected
        topology_data = env.get_connector_topology()
        assert topology_data["physical_adjacency_matrix"].sum() == 2 * expected
        connected = topology_data["partner_unit"] >= 0
        assert torch.linalg.vector_norm(topology_data["relative_connector_position"], dim=-1)[connected].lt(0.03).all()
        assert obs["local_obs"].isfinite().all() and env._qvel.abs().max() < 20
        zeros = {"actuators": torch.zeros((1, count, 8), device=device),
                 "connectors": torch.zeros((1, count, 4), device=device)}
        for _ in range(8):
            _, _, _, _, info = env.step(zeros)
            assert not info["reward_terms"]["simulation_instability"].any()
        assert env._eq_active.sum() == expected
        drift = env.get_connector_topology()["relative_connector_position"]
        assert torch.linalg.vector_norm(drift, dim=-1)[connected].lt(0.06).all()
        env.reset(seed=0)
        assert env._eq_active.sum() == expected
    finally:
        env.close()


@DEVICE
def test_docking_filters_twists_and_bidirectional_release(device: str) -> None:
    custom = swarm(2, dock_spawn_gap=0.007, random_yaw=False,
                   connector=URDFConnectorConfig(twist_tolerance_deg=3))
    env = make_env(
        "CustomRobot-PairDocking-v0", num_envs=5, device=device,
        scenario_kwargs={"swarm": custom, "action_repeat": 1, "stable_connection_steps": 100,
                         "disconnect_potential_threshold": 1.0, "compile_reward_kernel": False},
    )

    def place(twist: int) -> None:
        env.reset(seed=4)
        first_rotation = env._xmat[0, env._metadata.connector_body_indices[0, 0]].detach().cpu().numpy()
        first_pos = env._qpos[0, :3].detach().cpu().numpy().copy()
        next_pos, next_rotation = custom._mate(first_pos, first_rotation, 0, 0, twist, 0.007)
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, next_rotation.reshape(-1))
        second_adr = env._metadata.unit_qpos_adr[1]
        env._qpos[:, second_adr:second_adr + 7] = torch.tensor(np.r_[next_pos, quat], device=device)
        env._qpos[1, second_adr:second_adr + 3] += torch.tensor([0.25, 0, 0], device=device)
        env._qpos[2, second_adr + 3:second_adr + 7] = env._qpos[2, 3:7]
        local_pose = custom.robot.dock_rotations[0]
        extra_twist = local_pose @ axis_rotation([0, 0, 1], math.radians(10)) @ local_pose.T
        misaligned = next_rotation @ extra_twist
        dock_offset = custom.robot.dock_positions[0]
        misaligned_position = next_pos + (next_rotation - misaligned) @ dock_offset
        mujoco.mju_mat2Quat(quat, misaligned.reshape(-1))
        env._qpos[4, second_adr:second_adr + 7] = torch.tensor(np.r_[misaligned_position, quat], device=device)
        mjw_forward(env._runtime_bindings)

    try:
        for twist in (0, 1, 3, 6):
            place(twist)
            request = torch.zeros((5, 2, 4), device=device)
            request[:, :, 0] = 1
            request[3, 1, 0] = 0
            actions = {"actuators": torch.zeros((5, 2, 8), device=device), "connectors": request}
            env.step(actions)
            assert env._eq_active.sum(dim=1).tolist() == [1, 0, 0, 0, 0]
            assert env.partner_unit[0, :, 0].tolist() == [1, 0]
            assert env.partner_connector[0, :, 0].tolist() == [0, 0]
            assert env.connection_twist_idx[0, :, 0].tolist() == [twist, twist]
            transforms = env.get_connector_topology()
            target = np.empty(9)
            mujoco.mju_quat2Mat(target, custom.config.get_connection_quat(twist))
            assert np.linalg.norm(transforms["relative_connector_orientation"][0, 0, 0].cpu().numpy()
                                  - target.reshape(3, 3)) < 0.05
            env.step(actions)
            assert env._eq_active[0].sum() == 1
            request[0, 0, 0] = -1
            env.step(actions)
            assert not env._eq_active.any()
            assert (env.partner_unit == -1).all()
            assert (env.partner_connector == -1).all()
            assert (env.connection_twist_idx == -1).all()
    finally:
        env.close()


def test_equal_capacity_multitask_and_inactive_robots() -> None:
    from swarmbots.learn.env_wrappers.multi_scenario_vector_env import MultiScenarioVectorEnv

    single = swarm(4, probabilities={1: 1, 4: 0})
    double = swarm(4, probabilities={2: 1, 4: 0})
    common = {"reset_settle_time": 0.0, "action_repeat": 1, "compile_reward_kernel": False}
    children = {
        name: make_env(benchmark, num_envs=2, device="cpu", scenario_kwargs={**common, "swarm": robot})
        for name, benchmark, robot in (
            ("single", "CustomRobot-SingleLocomotion-v0", single),
            ("docking", "CustomRobot-PairDocking-v0", double),
        )
    }
    env = MultiScenarioVectorEnv(children)
    try:
        obs, _ = env.reset(seed=1)
        assert obs["scenario_id"].tolist() == [0, 0, 1, 1]
        assert obs["agent_mask"].sum(dim=-1).tolist() == [1, 1, 2, 2]
        assert obs["global_obs"].shape == (4, 8)
        assert torch.all(obs["global_obs"][:2, 2:] == 0)
        actions = {
            "actuators": torch.ones((4, 4, 8)),
            "connectors": torch.ones((4, 4, 4)),
        }
        _, rewards, _, _, _ = env.step(actions)
        assert rewards.isfinite().all()
        for child in children.values():
            assert not child._eq_active.any()
            unit_ctrl = child._ctrl[:, child._ctrl_flat_indices].view(2, 4, 8)
            assert not unit_ctrl[~child.units_active_mask].any()
            assert child._qpos[:, child._unit_qpos_adr[2]].min() > 30
    finally:
        env.close()


@pytest.mark.parametrize("benchmark", [
    "SwarmBots-MoveToGoal-v0", "SwarmBots-WallEasy-v0", "SwarmBots-WallMedium-v0",
    "SwarmBots-Climb-v0", "SwarmBots-PayloadPlane-v0", "SwarmBots-PayloadGoal-v0",
    "CustomRobot-ConnectedLocomotion-v0",
])
def test_custom_swarm_in_task_presets(benchmark: str) -> None:
    options: dict[str, Any] = {"reset_settle_time": 0.06, "action_repeat": 1, "compile_reward_kernel": False}
    if "Wall" in benchmark:
        options.update(wall_height=0.6, wall_distance=3.0, street_width=15.0, wall_success_threshold=2.0)
    if benchmark == "SwarmBots-PayloadPlane-v0":
        options.update(payload_offset_y=3.0)
    if benchmark == "SwarmBots-PayloadGoal-v0":
        options.update(payload_spawn_y=3.0)
    env = make_env(
        benchmark, num_envs=1, device="cpu",
        scenario_kwargs={**options, "swarm": swarm(2, initialization="connected")},
    )
    try:
        env.reset(seed=2)
        actions = {"actuators": torch.zeros((1, 2, 8)), "connectors": -torch.ones((1, 2, 4))}
        for _ in range(6):
            obs, rewards, _, _, info = env.step(actions)
            assert obs["local_obs"].isfinite().all() and rewards.isfinite().all()
            assert not info["reward_terms"]["simulation_instability"].any()
        expected = 1 if benchmark.startswith("CustomRobot") else 0
        assert env._eq_active.sum() == expected
    finally:
        env.close()


def test_torque_control_continuous_yaw_and_pitch_stop() -> None:
    from swarmbots.mjw_env.swarm.urdf_robot import URDFJointControl

    custom = swarm(
        1, initialization="single", random_yaw=False,
        yaw=URDFJointControl(gear_ratio=2, torque_limit=8, velocity_limit=9),
    )
    model = custom.create_swarm_spec().compile()
    model.opt.gravity[:] = 0
    model.opt.timestep = 0.001
    data = mujoco.MjData(model)
    data.ctrl[:2] = [100.0, 15.0]
    mujoco.mj_step(model, data, nstep=1800)
    assert abs(data.qpos[7]) > 2 * math.pi
    assert abs(data.qpos[8]) <= 2 * math.pi / 3 + 0.08
    assert abs(data.qfrc_actuator[6]) <= 8
    assert np.isfinite(data.qvel).all()

    env = make_env(
        "SwarmBots-MoveToGoal-v0", num_envs=1, device="cpu",
        scenario_kwargs={"swarm": custom, "reset_settle_time": 0.0, "action_repeat": 1, "compile_reward_kernel": False},
    )
    try:
        env.reset(seed=1)
        yaw_dof = env._metadata.qvel_indices[0, 6]
        env._qvel[0, yaw_dof] = 10
        commands = {"actuators": torch.ones((1, 1, 8)), "connectors": torch.zeros((1, 1, 4))}
        env.step(commands)
        assert env._ctrl[0, 0] == 0
        commands["actuators"][0, 0, 0] = -1
        env.step(commands)
        assert env._ctrl[0, 0] == -7.5
    finally:
        env.close()


@pytest.mark.parametrize(("scale", "diameter"), [(1.0, None), (0.103, 0.02)])
def test_folded_legs_keep_self_collision(scale: float, diameter: float | None) -> None:
    model = swarm(1, initialization="single", length_scale=scale, leg_diameter_m=diameter).create_swarm_spec().compile()
    data = mujoco.MjData(model)
    data.qpos[7:] = np.deg2rad([71.01, -114.96, -4.18, 93.47, 92.67, -93.78, -11.34, -113.12])
    mujoco.mj_forward(model, data)
    expected = {"Unit0-leg_1_lower", "Unit0-leg_4_lower"}
    assert any(
        {model.body(model.geom_bodyid[geom]).name for geom in contact.geom} == expected
        and contact.dist < -0.08 * scale
        for contact in data.contact[:data.ncon]
    )


@pytest.mark.parametrize("change", ["gear", "mass", "distribution", "scale", "diameter"])
def test_checkpoint_rejects_same_shape_with_different_dynamics(tmp_path: Path, change: str) -> None:
    from swarmbots.learn.training import make_training
    from swarmbots.mjw_env.swarm.urdf_robot import URDFJointControl

    def trainer(robot: URDFTetraSwarm) -> Any:
        return make_training(
            "CustomRobot-SingleLocomotion-v0", device="cpu", num_envs=2, use_nop=False,
            model_scale=None, scenario_kwargs={
                "swarm": robot, "reset_settle_time": 0.0, "compile_reward_kernel": False,
            },
        )

    path = tmp_path / "robot.pt"
    first = trainer(swarm(1, initialization="single"))
    try:
        first.save(path)
        first.load(path, restore_optimizer_state=False)
    finally:
        first.env.close()
    overrides, error = {
        "gear": ({"yaw": URDFJointControl(gear_ratio=2)}, "yaw"),
        "mass": ({"mass_kg": 0.8}, "mass properties"),
        "distribution": ({"motor_mass_fraction": 0.7}, "mass properties"),
        "scale": ({"length_scale": 0.103}, "length scale"),
        "diameter": ({"leg_diameter_m": 0.02}, "leg diameter"),
    }[change]
    second = trainer(swarm(1, initialization="single", **overrides))
    try:
        with pytest.raises(ValueError, match=f"custom robot checkpoint {error}"):
            second.load(path, restore_optimizer_state=False)
    finally:
        second.env.close()


def test_variable_population_and_exact_weld_reset() -> None:
    custom = URDFTetraSwarm(
        URDF, MJWPreConnectedUnitLocationsConfig(
            8, num_unit_probs={2: 1, 4: 1, 5: 1, 8: 1}, pool_seeds=range(24),
        ),
        initialization="connected", topology="random_tree",
    )
    env = make_env(
        "SwarmBots-MoveToGoal-v0", num_envs=1, device="cpu",
        scenario_kwargs={"swarm": custom, "reset_settle_time": 0.0, "compile_reward_kernel": False},
    )
    try:
        assert set(env._pool.active_mask.sum(dim=-1).tolist()) == {2, 4, 5, 8}
        model = env._host_model
        data = mujoco.MjData(model)
        metadata = env.model_metadata
        for sample in range(env._pool.size):
            mujoco.mj_resetData(model, data)
            data.qpos[metadata.unit_qpos_adr[:, None] + np.arange(3)] = torch.where(
                env._pool.active_mask[sample, :, None], env._pool.positions[sample], env._inactive_unit_positions,
            ).numpy()
            data.qpos[metadata.unit_qpos_adr[:, None] + np.arange(3, 7)] = env._pool.quats[sample].numpy()
            data.eq_active[:] = env._pool_eq_active[sample].numpy()
            mujoco.mj_forward(model, data)
            eq_rows = data.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY
            assert eq_rows.sum() == 6 * (env._pool.active_mask[sample].sum() - 1)
            assert np.linalg.norm(data.efc_pos[eq_rows], ord=np.inf) < 1e-6
    finally:
        env.close()


def test_rotated_off_diagonal_inertial_frame(tmp_path: Path) -> None:
    from swarmbots.mjw_env.swarm.urdf_robot import URDFJointControl, URDFRobotModel

    tree = ET.parse(URDF)
    link = tree.find("./link[@name='leg_1_lower']/inertial")
    link.find("origin").set("rpy", "0.2 -0.4 0.35")
    link.find("inertia").set("ixz", "0.0005")
    path = tmp_path / "rotated.urdf"
    tree.write(path)
    robot = URDFRobotModel(path, yaw=URDFJointControl(), pitch=URDFJointControl())
    model = robot.build_unit_spec().compile()
    body = model.body("leg_1_lower")
    expected_axis = origin(link)[1]
    expected = np.diag([0.021458333, 0.021458333, 0.00125])
    expected[0, 2] = expected[2, 0] = 0.0005
    rotation = np.empty(9)
    mujoco.mju_quat2Mat(rotation, body.iquat)
    actual_axis = rotation.reshape(3, 3)
    np.testing.assert_allclose(
        actual_axis @ np.diag(body.inertia) @ actual_axis.T,
        expected_axis @ expected @ expected_axis.T,
        atol=1e-8,
    )


@pytest.mark.parametrize("benchmark_id", ("SwarmBots-WallEasy-v0", "SwarmBots-POWallMedium-v0"))
def test_example_wall_spawns_clear_of_the_wall(benchmark_id: str) -> None:
    from examples.custom_robot import load_config

    config_path = URDF.parent / "configs" / "robots" / "tetrahedral_wall.toml"
    config = load_config(
        config_path, [
            "scenario.reset_settle_time=0.0",
            "scenario.swarm_start_x={low=-0.0309, high=0.0309}",
            "scenario.swarm_start_y={low=-0.01236, high=0.01236}",
        ], benchmark_id=benchmark_id,
    )
    env = make_env(benchmark_id, num_envs=16, device="cpu", scenario_kwargs=config.scenario_kwargs)
    try:
        env.reset(seed=1002)
        model = env._host_model
        wall = model.body("Wall")
        wall_id = wall.id
        wall_geom = wall.geomadr[0]
        expected_height = 0.21115 if benchmark_id == "SwarmBots-WallEasy-v0" else 0.23175
        assert expected_height > 2 * env.scenario.swarm.max_unit_extent
        assert model.geom_size[wall_geom, 1] * 2 == pytest.approx(0.0206)
        assert np.all(model.jnt_actfrcrange[env.model_metadata.joint_ids, 1] == 0.2575)
        data = mujoco.MjData(model)
        for qpos, mocap_pos in zip(env._qpos.numpy(), env._mocap_pos.numpy(), strict=True):
            data.qpos[:] = qpos
            data.mocap_pos[:] = mocap_pos
            mujoco.mj_forward(model, data)
            top = data.geom_xpos[wall_geom, 2] + model.geom_size[wall_geom, 2]
            assert top == pytest.approx(expected_height)
            assert all(wall_id not in model.geom_bodyid[contact.geom] for contact in data.contact[:data.ncon])
    finally:
        env.close()


@DEVICE
def test_wall_passage_requires_a_welded_supported_assembly(device: str) -> None:
    from examples.custom_robot import load_config

    config = load_config(URDF.parent / "configs/robots/tetrahedral_wall.toml", [])
    env = make_env(
        config.benchmark, num_envs=4, device=device, scenario_kwargs=config.scenario_kwargs, **config.env_kwargs,
    )
    try:
        env.reset(seed=123)
        act = torch.ones((4, 2, 4), device=device)
        act[0] = 0
        zero_torque = torch.zeros((4, 2, 8), device=device)
        for _ in range(5):
            _, _, _, _, info = env.step({"actuators": zero_torque, "connectors": act})
        assert info["assembly_connected"].tolist() == [False, True, True, True]
        assert info["terrain_support"].tolist() == [True, True, True, True]
        assert (env._eq_active.sum(dim=1) == torch.tensor([0, 1, 1, 1], device=device)).all()

        # Exercise the crossing predicate with midair and grounded snapshots.
        runtime = env._scenario_runtime
        bindings = env._runtime_bindings
        with env._warp_stream_scope():
            stable = torch.ones(4, device=device, dtype=torch.bool)
            grounded_z = bindings.qpos[3, bindings.unit_qpos_adr + 2].clone()
            bindings.qpos[3, bindings.unit_qpos_adr + 2] += 0.3
            mjw_forward(bindings)
            runtime.compute_step_rewards(stable_mask=stable)
            bindings.qpos[3, bindings.unit_qpos_adr + 2] = grounded_z
            bindings.qpos[:, bindings.unit_qpos_adr + 1] += 0.35
            bindings.qpos[:2, bindings.unit_qpos_adr + 2] += 0.3
            mjw_forward(bindings)
            result = runtime.compute_step_rewards(stable_mask=stable)
        assert result.info["terrain_support"].tolist() == [False, False, True, True]
        assert result.info["invalid_crossing"].tolist() == [True, True, False, True]
        assert result.info["success"].tolist() == [False, False, True, False]
        assert result.terminations.tolist() == [True, True, True, True]

        env.reset(seed=123)
        assert not env._eq_active.any()
        assert not runtime._assembly_crossing.crossed.any()
    finally:
        env.close()


def test_cooperative_wall_rejects_single_slots_and_short_walls() -> None:
    options = {"require_cooperative_crossing": True}
    with pytest.raises(ValueError, match="at least two"):
        make_env(
            "SwarmBots-WallEasy-v0", num_envs=1, device="cpu",
            scenario_kwargs={**options, "swarm": swarm(1), "wall_height": 2.05},
        )
    with pytest.raises(ValueError, match="full extended span"):
        make_env(
            "SwarmBots-WallEasy-v0", num_envs=1, device="cpu",
            scenario_kwargs={**options, "swarm": swarm(2), "wall_height": 1.8},
        )
