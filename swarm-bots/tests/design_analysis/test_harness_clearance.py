from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("OCP")

from examples.mechanical_harness_clearance import cross_clearance, yaw_support  # noqa: E402
from examples.mechanical_integration import inventory_part  # noqa: E402
from examples.mechanical_single_leg import block  # noqa: E402
from swarmbots.design_analysis.kinematics import forward  # noqa: E402
from swarmbots.design_analysis.model import RobotModel  # noqa: E402


def test_unrestricted_yaw_projection_matches_a_dense_rotation() -> None:
    axis = np.array([1., 2., 3.])
    axis /= np.linalg.norm(axis)
    direction = np.array([-2., 3., 1.])
    direction /= np.linalg.norm(direction)
    vertices = np.array([[1., -2., 3.], [-4., 2., -1.], [3., 1., 2.]])
    angles = np.deg2rad(np.arange(0, 360, 0.05))[:, None, None]
    axial = (vertices @ axis)[:, None] * axis
    radial = vertices - axial
    rotated = axial + radial * np.cos(angles) + np.cross(axis, radial) * np.sin(angles)

    expected = float(np.max(rotated @ direction))
    assert yaw_support(vertices, axis, direction) == pytest.approx(expected, abs=1e-6)
    assert yaw_support(vertices, axis, axis) == pytest.approx(float(np.max(vertices @ axis)))


def test_chassis_member_with_associated_leg_is_still_fixed_to_body() -> None:
    urdf = Path(__file__).resolve().parents[2] / "assets/robots/tetrahedral/tetrahedral_4leg_20cm_2cm_700g.urdf"
    robot = RobotModel(urdf.read_bytes())
    neutral = forward(robot, np.zeros(8))
    harness = inventory_part("harness", 1, robot.active[0].child, block(np.array([0., 0., 20.]), np.ones(3)))
    strut = inventory_part("strut", 1, robot.root, block(np.array([1., 0., 40.]), np.ones(3)))

    check, = cross_clearance(robot, neutral, [harness], [strut])

    assert check["motion"] == "fixed"
    assert check["target_leg"] == 1
    assert check["continuous_gap_lower_mm"] == pytest.approx(3.75, abs=1e-5)
