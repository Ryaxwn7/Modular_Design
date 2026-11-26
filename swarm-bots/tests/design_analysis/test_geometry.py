from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import pytest

from swarmbots.design_analysis.audit import inspect
from swarmbots.design_analysis.cli import make_parser, run
from swarmbots.design_analysis.collision import FOLDED_POSE_DEG, CollisionModel
from swarmbots.design_analysis.docking import DockingSearch, DockTolerance, docking_residuals
from swarmbots.design_analysis.kinematics import RootPose, forward, sample_angles
from swarmbots.design_analysis.model import RobotModel, parameterize, read_config, tensor

REPO = Path(__file__).resolve().parents[2]
URDF = REPO / "assets/robots/tetrahedral/tetrahedral_4leg_20cm_2cm_700g.urdf"
CONFIG = REPO / "configs/robots/tetrahedral.toml"


@pytest.fixture(scope="module")
def robot() -> RobotModel:
    return RobotModel(URDF.read_bytes())


def test_inspect_standalone_model(robot: RobotModel) -> None:
    result = inspect(robot)
    assert not result["diagnostics"]
    assert len(result["links"]) == 13
    assert len(robot.active) == 8
    assert result["compiled_site_count"] == 4
    assert result["mass_kg"] == pytest.approx(0.7)
    assert result["compiled_mass_kg"] == pytest.approx(0.7)
    assert result["body_radius_m"] == pytest.approx(0.02575)
    assert result["dock_radii_m"] == pytest.approx([0.09991] * 4)
    assert result["mounting_direction_dot_products"] == pytest.approx([-1 / 3] * 6)
    assert all(yaw.limits is None for yaw in robot.active[::2])
    assert all(pitch.limits == pytest.approx((-2 * np.pi / 3, 2 * np.pi / 3)) for pitch in robot.active[1::2])


def test_default_mechanical_model_is_300_grams_and_preserves_geometry(robot: RobotModel) -> None:
    path, overrides, assumptions, _ = read_config(CONFIG)
    candidate, parameters = parameterize(
        path.read_bytes(), overrides, baseline_motor_mass_kg=assumptions["baseline_motor_mass_kg"],
    )
    assert parameters["target_mass_kg"] == pytest.approx(0.3)
    assert parameters["motor_mass_kg"] == pytest.approx(0.030)
    assert candidate.xml.attrib["name"].endswith("_300g")
    report = inspect(candidate)
    assert not report["diagnostics"]
    assert report["mass_kg"] == pytest.approx(0.3)
    assert report["compiled_mass_kg"] == pytest.approx(0.3)
    assert report["dock_radii_m"] == pytest.approx([0.09991] * 4)
    for name, link in robot.links.items():
        assert [ET.tostring(xml) for xml in link.findall("collision")] == [
            ET.tostring(xml) for xml in candidate.links[name].findall("collision")
        ]
        previous = link.find("inertial")
        revised = candidate.links[name].find("inertial")
        if previous is None:
            assert revised is None
            continue
        assert revised.find("origin").attrib == previous.find("origin").attrib
        np.testing.assert_allclose(tensor(revised.find("inertia")), tensor(previous.find("inertia")) * (3 / 7))

def test_invalid_inertia_is_reported_even_if_mujoco_cannot_compile(robot: RobotModel) -> None:
    xml = ET.fromstring(robot.source)
    inertia = xml.find("link[@name='leg_1_upper']/inertial/inertia")
    inertia.set("ixx", "-0.001")
    result = inspect(RobotModel(ET.tostring(xml)))
    assert any("leg_1_upper: mass or inertia is not physically realizable" in item for item in result["diagnostics"])


def test_rotated_inertia_cross_check(robot: RobotModel) -> None:
    xml = ET.fromstring(robot.source)
    inertial = xml.find("link[@name='leg_1_upper']/inertial")
    inertial.find("origin").set("rpy", "0.24 -0.17 0.55")
    inertial.find("inertia").set("ixz", "1.1e-7")
    assert not inspect(RobotModel(ET.tostring(xml)))["diagnostics"]


@pytest.mark.parametrize(("parameter", "value", "dock_delta", "mass_delta"), [
    ("body_radius_m", 0.03075, 0.005, 0),
    ("upper_length_m", 0.0266, 0.006, 0),
    ("lower_length_m", 0.0555, 0.004, 0),
    ("dock_offset_m", 0.00306, 0.001, 0),
    ("body_mass_kg", 0.02555555555555555, 0, 0.010),
    ("upper_structure_mass_kg", 0.02555555555555555, 0, 0.040),
    ("motor_mass_kg", 0.060, 0, -0.080),
    ("lower_radius_m", 0.009, 0, 0),
    ("pitch_axis", [0, -1, 0], 0, 0),
    ("pitch_limits_rad", [-0.8, 1.1], 0, 0),
])
def test_parameter_override_updates_generated_model(
    robot: RobotModel, parameter: str, value: object, dock_delta: float, mass_delta: float,
) -> None:
    candidate, parameters = parameterize(robot.source, {parameter: value}, baseline_motor_mass_kg=0.07)
    assert parameters[parameter] == pytest.approx(value)
    result = inspect(candidate)
    assert not result["diagnostics"]
    assert result["dock_radii_m"] == pytest.approx([0.09991 + dock_delta] * 4)
    assert result["mass_kg"] == pytest.approx(0.7 + mass_delta)
    if parameter == "lower_radius_m":
        for link in ("leg_1_lower", "leg_4_lower"):
            for shape in candidate.links[link].findall("*/geometry/cylinder"):
                assert float(shape.get("radius")) == value
    if parameter == "pitch_limits_rad":
        _, bounds = sample_angles(candidate, 10, 42)
        np.testing.assert_array_equal(bounds[1::2], [value] * 4)


def test_batch_fk_and_jacobian_match_mujoco_and_finite_differences(robot: RobotModel) -> None:
    adapter, model = robot.compile()
    data = mujoco.MjData(model)
    root = RootPose((0.09, -0.51, 0.33), (0.5, -0.5, 0.5, 0.5))
    rng = np.random.default_rng(27)
    random, bounds = sample_angles(robot, 12, 93)
    random[:, ::2] = rng.uniform(-10 * np.pi, 10 * np.pi, (len(random), 4))
    angles = np.vstack((np.zeros(8), random, bounds[:, 0], bounds[:, 1]))
    poses = forward(robot, angles, root)
    np.testing.assert_allclose(poses.linear_jacobian[0, :, :, 0], 0, atol=1e-10)
    hinge = [model.joint(joint.name) for joint in robot.active]
    mapping = adapter.get_settings()["body_name_mapping"]
    for sample, joint_angles in enumerate(angles):
        data.qpos[:7] = (*root.position, *root.quaternion)
        data.qpos[[joint.qposadr[0] for joint in hinge]] = joint_angles
        mujoco.mj_forward(model, data)
        for name, pose in poses.links.items():
            body = data.body(mapping.get(name, name))
            np.testing.assert_allclose(pose.position[sample], body.xpos, atol=1e-9, rtol=0)
            delta = pose.rotation[sample].T @ body.xmat.reshape(3, 3)
            angle = np.arccos(np.clip((np.trace(delta) - 1) / 2, -1, 1))
            assert angle < 1e-6
        for leg, name in enumerate(adapter.dock_bodies):
            site = model.site(name + "-site")
            linear = np.empty((3, model.nv))
            angular = np.empty_like(linear)
            mujoco.mj_jacSite(model, data, linear, angular, site.id)
            columns = [joint.dofadr[0] for joint in hinge[2 * leg:2 * leg + 2]]
            np.testing.assert_allclose(poses.linear_jacobian[sample, leg], linear[:, columns], atol=1e-9)
            np.testing.assert_allclose(poses.angular_jacobian[sample, leg], angular[:, columns], atol=1e-9)

    step = 1e-6
    angle = angles[1]
    for index in range(8):
        leg, column = divmod(index, 2)
        offset = np.eye(8)[index] * step
        plus = forward(robot, angle + offset, root).connectors
        minus = forward(robot, angle - offset, root).connectors
        position_rate = (plus.position[leg] - minus.position[leg]) / (2 * step)
        angular_rate = ((plus.rotation[leg] - minus.rotation[leg]) / (2 * step)) @ poses.connectors.rotation[1, leg].T
        np.testing.assert_allclose(position_rate, poses.linear_jacobian[1, leg, :, column], atol=1e-8)
        np.testing.assert_allclose(angular_rate[[2, 0, 1], [1, 2, 0]],
                                   poses.angular_jacobian[1, leg, :, column], atol=1e-8)
    with pytest.raises(ValueError, match="outside URDF limits"):
        forward(robot, np.array([0, 3] * 4))


def test_collision_detects_folding_even_at_filtered_assembly_interfaces(robot: RobotModel) -> None:
    collision = CollisionModel(robot)
    assert not any(pair.penetrating for pair in collision.distances(np.zeros(8)))
    folded = collision.distances(np.deg2rad(FOLDED_POSE_DEG))
    nonadjacent = [pair for pair in folded if pair.penetrating and not pair.adjacent]
    assert len(nonadjacent) == 1
    assert set(nonadjacent[0].bodies) == {"leg_1_lower", "leg_4_lower"}
    assert nonadjacent[0].distance_m == pytest.approx(-0.01839, abs=2e-5)
    assert any(pair.adjacent and pair.penetrating for pair in folded)
    pair = CollisionModel(robot, units=2)
    overlap = pair.distances(np.zeros((2, 8)), (RootPose(), RootPose()))
    assert any(item.penetrating and item.bodies == ("A/-main_body", "B/-main_body") for item in overlap)


def test_dock_filters(robot: RobotModel) -> None:
    search = DockingSearch(robot, (1, 1), DockTolerance(), grid=3, refine_rounds=0)
    a = RootPose()
    b = RootPose((0, 0, 0.19982), (0, 1, 0, 0))
    assert search.search((a, b))["candidate"]["joint_motion_rad"] == pytest.approx(0)
    assert search.search((a, RootPose((0, 0, 0.25), b.quaternion)))["status"] == "not_found_within_budget"
    assert search.search((a, RootPose(b.position)))["status"] == "not_found_within_budget"
    aligned_rotation = b.rotation()
    residuals, twist = docking_residuals(np.zeros(3), np.eye(3), np.zeros(3), aligned_rotation, 8)
    np.testing.assert_allclose(residuals, 0, atol=1e-9)
    assert twist == 0

    angle = np.deg2rad(10)
    strict = DockingSearch(robot, (1, 1), DockTolerance(twist_deg=1), grid=3, refine_rounds=0)
    twisted = RootPose(b.position, (0, np.cos(angle / 2), np.sin(angle / 2), 0))
    assert strict.search((a, twisted))["status"] == "not_found_within_budget"

    # Verify the veto on an aligned pose with a known self-collision in the other legs.
    q = np.deg2rad(FOLDED_POSE_DEG)
    pose = forward(robot, q).connectors
    rotation = pose.rotation[0] @ np.diag([1, -1, -1])
    quaternion = np.empty(4)
    mujoco.mju_mat2Quat(quaternion, rotation.ravel())
    b = RootPose(tuple(pose.position[0] - rotation @ [0, 0, 0.09991]), tuple(quaternion))
    search = DockingSearch(robot, (1, 1), DockTolerance(), grid=3, refine_rounds=0)
    result = search.search((a, b), np.stack((q, np.zeros(8))))
    assert result["collision_blocked"] >= 1


def test_cli_collision_is_reproducible(tmp_path: Path) -> None:
    outputs = [tmp_path / directory for directory in ("first", "second")]
    for output in outputs:
        args = make_parser().parse_args([
            "collision", "--config", str(CONFIG), "--samples", "20", "--seed", "17", "--no-plots",
            "--output", str(output),
        ])
        run(args)
    for filename in ("collision_statistics.csv", "collision_pairs.csv", "summary.json", "robot.urdf"):
        assert (outputs[0] / filename).read_bytes() == (outputs[1] / filename).read_bytes()
    manifest = json.loads((outputs[0] / "manifest.json").read_text())
    assert manifest["seed"] == 17
    assert manifest["urdf_sha256"] != manifest["template_sha256"]
    assert manifest["parameters"]["target_mass_kg"] == pytest.approx(0.3)
