"""Check the legacy electronics pockets on the current assembly and budget the two rails."""

from __future__ import annotations

import argparse
import hashlib
import json
from dataclasses import replace
from pathlib import Path

import numpy as np

from examples.mechanical_assembly_motion import part_joint_indices
from examples.mechanical_drive_lightening import gap_mm
from examples.mechanical_foot_datum import make_inventory
from examples.mechanical_integration import Part, frame_at, posed_box, posed_solid
from examples.mechanical_mass_budget import ARGUMENTS
from examples.mechanical_packaging import SEPARATION_MM, SUPPORT_RESERVE_MM, certify_joint_sweep, input_reports, support_planes
from examples.mechanical_single_leg import block, placed, shared_volume, write_step
from examples.mechanical_thin_yaw import Box, gap
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel


def rail_budget() -> list[dict]:
    # R5 uses 0.292 A for #4796 at 0.26 N·m and 0.359 A at 0.35 N·m. R15 archives the Pitch current points.
    points = (
        ("one_leg_bench", (.292,), (.9,)),
        ("four_leg_screen", (.292,) * 4, (.9,) * 4),
        ("one_pitch_stall_fault", (.359,) * 4, (2., .9, .9, .9)),
        ("four_leg_pitch_1p5_a_electronic_load_screen", (.359,) * 4, (1.5,) * 4),
        ("four_pitch_stall_fault", (.359,) * 4, (2.,) * 4),
    )
    rows = []
    for state, yaw, pitch in points:
        yaw_current, pitch_current = sum(yaw), sum(pitch)
        yaw_power, pitch_power = 6.0 * yaw_current, 7.4 * pitch_current
        upstream = yaw_power / .90 + pitch_power
        rows.append({"case": state, "yaw_rail_current_a_at_6v": yaw_current, "pitch_rail_current_a_at_7p4v": pitch_current,
                     "input_power_w_assuming_90pct_yaw_conversion": upstream, "input_current_a_at_7p4v": upstream / 7.4})
    return rows


def assess(robot: RobotModel, pack: Box, stationary: list[Part], moving: list[Part]) -> dict:
    neutral = forward(robot, np.zeros(len(robot.active)))
    normals, offsets = support_planes(neutral.connectors.position * 1000)
    floor = float(np.min(offsets - pack.center @ normals.T - pack.half @ np.abs(pack.axes.T @ normals.T)))
    if floor < SUPPORT_RESERVE_MM:
        return {"certified": False, "reason": "tripod plane reserve", "floor_margin_mm": floor}
    shape = placed(block(np.zeros(3), pack.half), pack.axes, pack.center)
    minimum = float("inf")
    for part in stationary:
        pose = frame_at(neutral, part.frame)
        bound = float(gap(pack, posed_box(part, pose)))
        if bound < SEPARATION_MM:
            target = posed_solid(part, pose)
            intersect = shared_volume(shape, target)
            bound = 0. if intersect > 1e-5 else gap_mm(shape, target)
            if bound < SEPARATION_MM:
                return {"certified": False, "reason": "stationary solid", "part": part.name, "leg": part.leg,
                        "exact_gap_mm": bound, "intersection_mm3": intersect, "floor_margin_mm": floor}
        minimum = min(minimum, bound)
    static_min = minimum
    for part in moving:
        screen = certify_joint_sweep(robot, pack, part, clearance_mm=SEPARATION_MM, early_reject=True)
        if screen["unresolved_cells"]:
            rejection = {"certified": False, "reason": "continuous clearance unproved", "witness": screen, "floor_margin_mm": floor}
            if "rejection_pose_deg" in screen:
                state = forward(robot, np.deg2rad(screen["rejection_pose_deg"]))
                obstacle = posed_solid(part, frame_at(state, part.frame))
                rejection["witness_intersection_mm3"] = shared_volume(shape, obstacle)
                rejection["witness_exact_gap_mm"] = gap_mm(shape, obstacle)
            return rejection
        minimum = min(minimum, screen["certified_clearance_lower_bound_mm"])
    return {"certified": True, "floor_margin_mm": floor, "fixed_gap_lower_mm": static_min,
            "full_travel_gap_lower_mm": minimum, "moving_parts_checked": len(moving)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in (*ARGUMENTS, "r8-battery-report"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    robot, r3, r7 = input_reports(args.urdf, args.r3_report, args.r7_report, args.motor_step, args.pitch_step)
    r8_source = args.r8_battery_report.read_bytes()
    r8 = json.loads(r8_source)
    if r8["r7_report_sha256"] != hashlib.sha256(args.r7_report.read_bytes()).hexdigest():
        raise ValueError("The R8 envelope references a different chassis")
    original = next(row for row in r8["packages"] if row["name"] == "paired_cell_targets_16x12x5")
    sites = original["preserves_all_neutral_support_planes"]["selected_positions"]
    members: list[Part] = []
    parts, _ = make_inventory(args, robot, r3, r7, chassis_members_out=members)
    moving = [part for part in parts if part_joint_indices(robot, part)]
    stationary = members + [part for part in parts if part.leg and not part_joint_indices(robot, part)]
    outputs, approved = [], []
    for index, site in enumerate(sites, 1):
        base = Box(f"site_{index}", np.asarray(site["center_mm"]), np.asarray(site["axes"]), np.asarray(original["dimensions_mm"]) / 2)
        results = []
        for dimensions in (original["dimensions_mm"], (14., 10., 4.), (12., 8., 3.)):
            pack = replace(base, half=np.asarray(dimensions) / 2)
            assessment = assess(robot, pack, stationary, moving)
            results.append({"dimensions_mm": dimensions, **assessment})
            if assessment["certified"]:
                approved.append(pack)
                break
        outputs.append({"site": index, "center_mm": base.center.tolist(), "axes": base.axes.tolist(), "trials": results})
        print(f"Site {index}: {results[-1]}", flush=True)
    pair = float(gap(*approved)) if len(approved) == 2 else None
    if pair is not None and pair < SEPARATION_MM:
        raise ValueError("Separately certified envelopes interfere with each other")
    args.output.mkdir(parents=True, exist_ok=True)
    result = {"r8_report_sha256": hashlib.sha256(r8_source).hexdigest(), "cad_inventory_size": len(parts), "required_clearance_mm": SEPARATION_MM,
              "sites": outputs, "certified_pocket_pair_gap_lower_mm": pair, "rail_loads_excluding_controller": rail_budget()}
    (args.output / "r27_power_layout.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    if approved:
        write_step(args.output / "r27_verified_electronics_pockets.step",
                   [placed(block(np.zeros(3), box.half), box.axes, box.center) for box in approved])


if __name__ == "__main__":
    main()
