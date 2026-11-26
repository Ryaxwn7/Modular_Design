from pathlib import Path

import numpy as np
import pytest

from swarmbots.design_analysis.model import RobotModel


def test_yaw_bearing_allowance_allocates_catalog_mass_once() -> None:
    pytest.importorskip("OCP")
    from examples.mechanical_integration import inventory_part
    from examples.mechanical_mass_budget import budget_parts
    from examples.mechanical_single_leg import block

    shape = block(np.zeros(3), np.ones(3))
    parts = [inventory_part(name, leg, "fixed", shape) for leg in range(1, 5)
             for name in ("first_outer_race", "second_outer_race", "outboard_pinion_bearing")]
    allowance = {"yaw_bearing_flange_g": 1.62, "slip_ring_and_leads_g_per_leg": 0., "reader_electronics_g_per_leg": 0.}
    ledger = budget_parts(parts, {}, allowance, aluminum=True)
    assert sum(part.mass_g for part in ledger) == pytest.approx(9.04 + 1.62)
    assert [part.mass_g for part in ledger if part.name == "outboard_pinion_bearing"] == [.28] * 4


def test_packaging_check_catches_rotor_passing_from_behind() -> None:
    pytest.importorskip("OCP")
    from examples.mechanical_integration import inventory_part
    from examples.mechanical_packaging import certify_joint_sweep
    from examples.mechanical_single_leg import block
    from examples.mechanical_thin_yaw import Box

    path = Path(__file__).resolve().parents[2] / "assets/robots/tetrahedral/tetrahedral_4leg_20cm_2cm_700g.urdf"
    robot = RobotModel(path.read_bytes())
    rotor = inventory_part("rotor", 1, robot.active[0].child, block(np.array([7., 0., 0.]), np.ones(3)))
    pack = Box("electronics", np.array([-7., 0., 25.75]), np.eye(3), np.ones(3))
    proof = certify_joint_sweep(robot, pack, rotor, clearance_mm=.50, early_reject=True)
    assert proof["unresolved_cells"] > 0
    assert proof["rejection_box_gap_mm"] < 0.
    assert proof["rejection_pose_deg"][0] == pytest.approx(177.5, abs=5.)
