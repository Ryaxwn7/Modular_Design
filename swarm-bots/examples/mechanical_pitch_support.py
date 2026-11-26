"""Replace the Pitch bearing reservations with asymmetric catalog-size bearing seats and stub shafts."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_chassis import check_neutral
from examples.mechanical_integration import (
    ALUMINUM,
    NYLON,
    STEEL,
    Part,
    assembly_contacts,
    fixed_mount_sweep,
    inventory_part,
    mass_ledger,
    own_pitch_sweep,
    pitch_yoke,
    require_one_solid,
)
from examples.mechanical_packaging import input_reports, load_r7, verify_paired_packaging
from examples.mechanical_pitch_transfer import pitch_module
from examples.mechanical_single_leg import annulus, cylinder, write_step
from examples.mechanical_yaw_carrier import combine, shape_metrics
from swarmbots.design_analysis.collision import FOLDED_POSE_DEG
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel

SUPPORT_SEAT = (-17.30, 2.0, 4.0)
DRIVE_SEAT = (19.25, 3.0, 5.0)
SHAFT_RADIUS_MM = 2.50
SUPPORT_SHAFT_SPAN_MM = (-19.10, -15.15)
DRIVE_SHAFT_SPAN_MM = (16.10, 24.65)
FORK_RELIEF_RADIUS_MM = 9.60
AXIAL_CLEARANCE_MM = 0.15
GEAR_LOAD_PLANE_MM = 17.60
PART_NAMES = {"pitch_fork", "pitch_yoke", "support_bearing", "drive_bearing"}


def new_fork(original: TopoDS_Shape) -> TopoDS_Shape:
    axis = (0, 1, 0)
    extension = annulus((0, 23.83, 0), axis, 5.5, SHAFT_RADIUS_MM, DRIVE_SHAFT_SPAN_MM[1] - 23.83)
    result = combine(original, extension)
    reliefs = ((SUPPORT_SEAT[0] - AXIAL_CLEARANCE_MM, -16.02),
               (20.80, DRIVE_SEAT[0] + DRIVE_SEAT[1] + AXIAL_CLEARANCE_MM))
    for low, high in reliefs:
        result = combine(result, cylinder((0, low, 0), axis, FORK_RELIEF_RADIUS_MM, high - low), cut=True)
    return result


def make_parts(robot: RobotModel, drives: list[Part], pitch_step: Path) -> tuple[list[Part], float]:
    carrier = pitch_module(*read_servo(pitch_step), 9)[0][1].shape
    old_fork = next(part.shape for part in drives if part.leg == 1 and part.name == "pitch_fork")
    fork = new_fork(old_fork)
    yoke = pitch_yoke(carrier, (SUPPORT_SEAT, DRIVE_SEAT))
    require_one_solid(fork, "R8 Pitch fork")
    require_one_solid(yoke, "R8 Pitch yoke")
    axis = (0, 1, 0)
    additions = []
    bearing_budget = 0.0
    for leg, pitch in enumerate(robot.active[1::2], 1):
        for label, (origin, width, radius) in (("support", SUPPORT_SEAT), ("drive", DRIVE_SEAT)):
            body = annulus((0, origin, 0), axis, radius, SHAFT_RADIUS_MM, width)
            additions.append(inventory_part(f"{label}_bearing", leg, pitch.name, body))
            bearing_budget += shape_metrics(body, STEEL)[0]
        for label, (low, high) in (("support", SUPPORT_SHAFT_SPAN_MM), ("drive", DRIVE_SHAFT_SPAN_MM)):
            shaft = cylinder((0, low, 0), axis, SHAFT_RADIUS_MM, high - low)
            additions.append(inventory_part(f"pitch_{label}_stub_shaft", leg, pitch.child, shaft, density=STEEL))
        additions.append(inventory_part("pitch_yoke", leg, pitch.name, yoke, density=ALUMINUM))
        additions.append(inventory_part("pitch_fork", leg, pitch.child, fork, density=NYLON))
    return additions, bearing_budget


def bearing_screen() -> dict:
    bearing_center = DRIVE_SEAT[0] + DRIVE_SEAT[1] / 2
    fork_center = (DRIVE_SEAT[0] + DRIVE_SEAT[1] + AXIAL_CLEARANCE_MM + DRIVE_SHAFT_SPAN_MM[1]) / 2
    amplification = (fork_center - GEAR_LOAD_PLANE_MM) / (fork_center - bearing_center)
    values = []
    for torque in (0.26, 0.35):
        tangential = torque / 0.0045
        resultant = tangential / np.cos(np.deg2rad(20))
        values.append({"pitch_torque_nm": torque, "mesh_tangential_n": tangential, "mesh_radial_n": resultant * np.sin(np.deg2rad(20)),
                       "mesh_resultant_n": resultant, "drive_bearing_reaction_n": resultant * amplification,
                       "ddl1050_static_rating_over_reaction": 276 / (resultant * amplification)})
    return {"model": "Gear overhung from two simple supports at the drive bearing and the fork engagement midpoint",
            "bearing_center_local_y_mm": bearing_center, "fork_engagement_midpoint_local_y_mm": fork_center,
            "reaction_factor": amplification, "loads": values}


def analyze(urdf: Path, r3_report: Path, r7_report: Path, motor_step: Path, pitch_step: Path, output: Path,
            battery_report: Path | None = None) -> None:
    robot, r3, r7 = input_reports(urdf, r3_report, r7_report, motor_step, pitch_step)
    initial, chassis = load_r7(robot, r3, r7, motor_step, pitch_step)
    additions, upper_bearing_mass = make_parts(robot, initial, pitch_step)
    drives = [part for part in initial if part.name not in PART_NAMES] + additions
    zero = np.zeros(8)
    neutral = forward(robot, zero)
    fixed = [part for part in drives if part.frame in {joint.name for joint in robot.active[::2]}] + chassis
    step_parts = [part for part in additions if part.leg == 1]
    output.mkdir(parents=True, exist_ok=True)
    pitch_context = [part for part in drives if part.leg == 1 and part.name in {"pitch_servo", "pinion_blank", "driven_blank"}]
    write_step(output / "r8_pitch_support.step", [part.shape for part in step_parts + pitch_context])
    for name in ("pitch_fork", "pitch_yoke", "pitch_drive_stub_shaft", "pitch_support_stub_shaft"):
        write_step(output / f"r8_{name}.step", [part.shape for part in step_parts if part.name == name])

    previous = mass_ledger(robot, initial, zero)
    updated = mass_ledger(robot, drives, zero)
    r7_mass = r7["mass_ledger_neutral"]
    mass = r7_mass["subtotal_g"] + updated["subtotal_g"] - previous["subtotal_g"]
    center = (r7_mass["subtotal_g"] * np.asarray(r7_mass["subtotal_com_mm"])
              + updated["subtotal_g"] * np.asarray(updated["subtotal_com_mm"])
              - previous["subtotal_g"] * np.asarray(previous["subtotal_com_mm"])) / mass
    report = {
        "r7_report_sha256": hashlib.sha256(r7_report.read_bytes()).hexdigest(),
        "bearings": {"drive": {"catalog": "NMB DDL-1050", "id_od_width_mm": [5.0, 10.0, 3.0], "static_rating_n": 276},
                     "support": {"catalog": "NMB DDL-850", "id_od_width_mm": [5.0, 8.0, 2.0], "static_rating_n": 130}},
        "shaft_retention": "Plain stub-shaft geometry. Rotational keys, axial retention hardware and tolerances remain open.",
        "mass": {"known_r8_subtotal_g": mass, "known_subtotal_com_mm": center.tolist(),
                 "yaw_bearings_catalog_reserve_g": 9.04, "pitch_bearings_solid_steel_envelope_reserve_g": upper_bearing_mass,
                 "remaining_from_300_g_after_bearing_reserves": 300 - mass - 9.04 - upper_bearing_mass},
        "static_neutral": assembly_contacts(drives, neutral),
        "changed_parts_to_chassis_neutral": check_neutral(chassis, additions, neutral),
        "historical_fold_cross_leg": assembly_contacts(drives, forward(robot, np.deg2rad(FOLDED_POSE_DEG)), cross_leg_only=True),
        "own_leg_sweep": own_pitch_sweep(robot, drives),
        "changed_parts_against_fixed": fixed_mount_sweep(robot, additions, fixed_parts=fixed),
        "load_screen": bearing_screen(),
    }
    if battery_report:
        report["paired_packaging"] = verify_paired_packaging(robot, r3, report["r7_report_sha256"], drives, chassis, battery_report)
    (output / "r8_pitch_support.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--battery-report", type=Path)
    args = parser.parse_args()
    analyze(args.urdf, args.r3_report, args.r7_report, args.motor_step, args.pitch_step, args.output, args.battery_report)


if __name__ == "__main__":
    main()
