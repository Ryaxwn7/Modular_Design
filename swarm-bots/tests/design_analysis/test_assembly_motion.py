from pathlib import Path

import numpy as np
import pytest

from examples.mechanical_cad_screen import projected_gap, yaw_rotation
from swarmbots.design_analysis.model import RobotModel


def test_projected_gaps_support_distinct_sizes_in_a_pair_batch() -> None:
    left = np.zeros((3, 3))
    right = np.array([[5., 0., 1.], [0., 3., 1.], [-1., 0., 0.]])
    half = np.array([[.5, 1., 2.], [1., 2., 1.], [.5, .5, .5]])
    left_axes = yaw_rotation(np.array([.1, .5, .0]))
    right_axes = yaw_rotation(np.array([.0, -.5, .0]))

    args = left, left_axes, half, right, right_axes, half[::-1]
    scalar = [projected_gap(*row) for row in zip(*args, strict=True)]
    np.testing.assert_allclose(projected_gap(*args), scalar)


def test_sweep_detects_an_intermediate_contact_between_clear_endpoints() -> None:
    pytest.importorskip("OCP")
    from examples.mechanical_assembly_motion import AssemblySweep
    from examples.mechanical_integration import inventory_part
    from examples.mechanical_single_leg import block

    urdf = Path(__file__).resolve().parents[2] / "assets/robots/tetrahedral/tetrahedral_4leg_20cm_2cm_700g.urdf"
    robot = RobotModel(urdf.read_bytes())
    moving_box = block(np.array([10., 0., 0.]), np.ones(3))
    fixed_box = block(np.array([0., 10., 25.75]), np.ones(3))
    parts = [inventory_part("rotor", 1, robot.active[0].child, moving_box),
             inventory_part("fixed", 0, robot.root, fixed_box)]
    path = np.zeros((2, len(robot.active)))
    path[1, 0] = np.pi

    audit = AssemblySweep(robot, parts, 0.1).check(path, yaw_stage=True)

    assert not audit["verified"]
    assert audit["witnesses"][0]["reason"] == "interference"
    assert audit["witnesses"][0]["fraction"] == pytest.approx(0.5)
    assert audit["witnesses"][0]["intersection_mm3"] == pytest.approx(8.)


def test_errors_activate_held_joints_and_preserve_part_allowances() -> None:
    pytest.importorskip("OCP")
    from examples.mechanical_assembly_motion import AssemblySweep, PoseAllowance
    from examples.mechanical_integration import inventory_part
    from examples.mechanical_single_leg import block

    urdf = Path(__file__).resolve().parents[2] / "assets/robots/tetrahedral/tetrahedral_4leg_20cm_2cm_700g.urdf"
    robot = RobotModel(urdf.read_bytes())
    rotor = block(np.array([10., 0., 0.]), np.ones(3))
    fixed = block(np.array([10., 2.4, 25.75]), np.ones(3))
    parts = [inventory_part("rotor", 1, robot.active[0].child, rotor),
             inventory_part("fixed", 0, robot.root, fixed)]
    path = np.zeros((2, len(robot.active)))

    small = AssemblySweep(robot, parts, 0.1, allowance=PoseAllowance(.4, 0, .05)).check(path, yaw_stage=False)
    large = AssemblySweep(robot, parts, 0.1, allowance=PoseAllowance(1.5, 0, .1)).check(path, yaw_stage=False)

    assert small["verified"]
    assert small["motion_pairs"] == 1
    assert not large["verified"]
    assert large["witnesses"][0]["reason"] == "clearance not proven"
    assert large["witnesses"][0]["gap_mm"] == pytest.approx(.4)


def test_fold_angle_budget_bounds_independent_perturbations() -> None:
    pytest.importorskip("OCP")
    from examples.mechanical_assembly_motion import AssemblySweep, PoseAllowance
    from examples.mechanical_harness_clearance import corners
    from examples.mechanical_integration import frame_at, inventory_part
    from examples.mechanical_single_leg import block
    from swarmbots.design_analysis.kinematics import forward

    urdf = Path(__file__).resolve().parents[2] / "assets/robots/tetrahedral/tetrahedral_4leg_20cm_2cm_700g.urdf"
    robot = RobotModel(urdf.read_bytes())
    shape = block(np.array([2., -5., 47.]), np.array([3., 2., 7.]))
    tip = inventory_part("tip", 2, robot.active[3].child, shape)
    body = inventory_part("body", 0, robot.root, block(np.zeros(3), np.ones(3)))
    path = np.zeros((2, len(robot.active)))
    path[:, 2] = np.deg2rad(135.)
    path[1, 3] = np.deg2rad(-120.)
    errors = np.deg2rad([.31, .47])
    yaw, pitch = AssemblySweep(robot, [tip, body], .1, allowance=PoseAllowance(.31, .47)).tracking_displacements(path)
    samples = np.linspace(.01, .99, 17)
    part_points = corners(tip.box)
    for fraction in samples:
        angles = path[0] + fraction * (path[1] - path[0])
        nominal = frame_at(forward(robot, angles), tip.frame)
        world = part_points @ nominal.rotation.T + nominal.position * 1000
        for signs in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
            perturbed = angles.copy()
            perturbed[2:4] += errors * signs
            actual = frame_at(forward(robot, perturbed), tip.frame)
            changed = part_points @ actual.rotation.T + actual.position * 1000
            assert np.linalg.norm(changed - world, axis=1).max() <= yaw[0] + pitch[0] + 1e-8
