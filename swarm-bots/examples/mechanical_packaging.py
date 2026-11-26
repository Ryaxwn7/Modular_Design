"""Screen battery packages against the R7 assembly, leg sweep and neutral support planes."""

from __future__ import annotations

import argparse
import hashlib
import json
from dataclasses import replace
from itertools import combinations, product
from pathlib import Path

import numpy as np

from examples.mechanical_cad_screen import yaw_rotation
from examples.mechanical_chassis import build_chassis, mount_pads, route_obstacles, slip_ring_parts, update_mount_interfaces
from examples.mechanical_integration import Part, build_parts, frame_at, posed_box
from examples.mechanical_single_leg import block, placed, write_step
from examples.mechanical_thin_yaw import Box, gap
from swarmbots.design_analysis.kinematics import ForwardResult, forward
from swarmbots.design_analysis.model import RobotModel

PACKAGES = {
    "betafpv_2s_300_body": (45.0, 17.0, 12.0),
    "betafpv_protected_with_plug_reservation": (61.0, 19.0, 14.0),
    "compact_geometry_target_only": (29.0, 16.0, 11.0),
    "paired_cell_targets_23x15x7": (23.0, 15.0, 7.0),
    "paired_cell_targets_16x12x5": (16.0, 12.0, 5.0),
}
SEPARATION_MM = 0.5
SUPPORT_RESERVE_MM = 1.0
OUTER_SCREEN_LIMIT_MM = 78.0


def input_reports(urdf: Path, r3_report: Path, r7_report: Path,
                  motor_step: Path, pitch_step: Path) -> tuple[RobotModel, dict, dict]:
    r3 = json.loads(r3_report.read_text(encoding="utf-8"))
    r7 = json.loads(r7_report.read_text(encoding="utf-8"))
    for key, path in (("urdf", urdf), ("motor_step", motor_step), ("pitch_step", pitch_step)):
        if r3[f"{key}_sha256"] != hashlib.sha256(path.read_bytes()).hexdigest():
            raise ValueError(f"Mismatched input file: {path.name}")
    if r7["r3_report_sha256"] != hashlib.sha256(r3_report.read_bytes()).hexdigest():
        raise ValueError("R7 chassis must match the R3 drivetrain study")
    return RobotModel(urdf.read_bytes()), r3, r7


def load_r7(robot: RobotModel, r3: dict, r7: dict, motor_step: Path, pitch_step: Path) -> tuple[list[Part], list[Part]]:
    neutral = forward(robot, np.zeros(8))
    drives = [part for part in build_parts(robot, r3, motor_step, pitch_step) if part.name != "slip_ring"]
    by_interface = {(row["leg"], row["interface"]): row for row in r7["mount_routes"]}
    pads = mount_pads(robot, neutral, r3)
    rows = [by_interface[pad.leg, pad.interface] for pad in pads]
    pads = [replace(pad, recess=row["recess_mm"]) for pad, row in zip(pads, rows, strict=True)]
    if not np.allclose([pad.face_mm for pad in pads], [row["seating_point_mm"] for row in rows], atol=1e-6, rtol=0):
        raise ValueError("R7 routing interfaces do not match the drive geometry")
    replacements = {(part.leg, part.name): part for part in update_mount_interfaces(drives, pads, neutral)}
    drives = [replacements.get((part.leg, part.name), part) for part in drives]
    _, members = build_chassis(pads, [np.asarray(row["route_mm"]) for row in rows])
    return drives + slip_ring_parts(robot), members


def support_planes(feet: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The outward normal and origin offset of each neutral tripod plane."""
    normals, offsets = [], []
    for subset in combinations(feet, 3):
        first, second, third = subset
        normal = np.cross(second - first, third - first)
        normal /= np.linalg.norm(normal)
        normal *= np.sign(normal @ first)
        normals.append(normal)
        offsets.append(normal @ first)
    return np.array(normals), np.array(offsets)


def field_coordinates(feet: np.ndarray, normals: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    units = feet / np.linalg.norm(feet, axis=1, keepdims=True)
    edges = [first + second for first, second in combinations(units, 2)]
    paths = [*normals, *edges, *units]
    offsets = np.array(list(product((-8.0, 0.0, 8.0), (-8.0, 0.0, 8.0), np.arange(0.0, 79.0, 2.0))))
    azimuth = yaw_rotation(np.deg2rad(np.arange(0.0, 180.0, 15.0)))
    edge_on = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    rotations = np.concatenate((azimuth, azimuth @ edge_on), axis=0)
    centers, frames, group = [], [], []
    for index, direction in enumerate(paths):
        normal = direction / np.linalg.norm(direction)
        tangent = np.cross(np.eye(3)[np.argmin(np.abs(normal))], normal)
        tangent /= np.linalg.norm(tangent)
        axes = np.column_stack((tangent, np.cross(normal, tangent), normal))
        centers.append(np.repeat(offsets @ axes.T, len(rotations), axis=0))
        frames.append(np.tile(axes @ rotations, (len(offsets), 1, 1)))
        group.extend([index] * len(centers[-1]))
    return np.concatenate(centers), np.concatenate(frames), np.asarray(group)


def swept_parts(robot: RobotModel, drives: list[Part], step_deg: int) -> list[Box]:
    boxes = []
    for index, pitch in enumerate(robot.active[1::2]):
        grid = list(product(np.deg2rad(np.arange(0, 360, step_deg)), np.linspace(*pitch.limits, 240 // step_deg + 1)))
        positions = np.zeros((len(grid), 8))
        positions[:, 2 * index:2 * index + 2] = grid
        poses = forward(robot, positions)
        for part in drives:
            if part.leg == index + 1 and part.frame in (pitch.name, pitch.child):
                boxes.append(posed_box(part, frame_at(poses, part.frame)))
    return boxes


def fixed_parts(robot: RobotModel, neutral: ForwardResult, drives: list[Part], members: list[Part], r3: dict) -> list[Box]:
    yaw_frames = {joint.name for joint in robot.active[::2]}
    yaws = {joint.child for joint in robot.active[::2]}
    obstacle_parts = [part for part in drives if part.frame in yaw_frames]
    boxes = route_obstacles(robot, neutral, obstacle_parts, r3)
    for part in drives:
        if part.frame in yaws:
            box = part.box
            radius = max(np.abs(box.center[:2]) + box.half[:2])
            if part.name == "toothed_ring":
                # A tooth tip can align with the world axis after the rotor turns.
                radius = max(radius, 14.28 + 1e-6)
            # The R7 Yaw rotor solids sit on the axis and are bounded by their circular outside diameters.
            rotor = replace(part, box=Box(box.name, np.r_[0., 0., box.center[2]], box.axes,
                                           np.array([radius, radius, box.half[2]])))
            boxes.append(posed_box(rotor, frame_at(neutral, part.frame)))
    return boxes + [part.box for part in members]


def stationary_candidates(centers: np.ndarray, axes: np.ndarray, half: np.ndarray, boxes: list[Box], indices: np.ndarray) -> np.ndarray:
    for obstacle in boxes:
        distance = np.linalg.norm(centers[indices] - obstacle.center, axis=1)
        nearby = distance < np.linalg.norm(half) + np.linalg.norm(obstacle.half) + SEPARATION_MM
        check = indices[nearby]
        clear = np.ones(len(indices), dtype=bool)
        if len(check):
            clear[nearby] = gap(obstacle, Box("battery", centers[check], axes[check], half)) >= SEPARATION_MM
        indices = indices[clear]
        if not len(indices):
            break
    return indices


def moving_candidates(centers: np.ndarray, axes: np.ndarray, half: np.ndarray, boxes: list[Box], indices: np.ndarray) -> np.ndarray:
    for obstacle in boxes:
        clear_batches = []
        bound = np.linalg.norm(half) + np.linalg.norm(obstacle.half) + SEPARATION_MM
        for start in range(0, len(indices), 64):
            batch = indices[start:start + 64]
            distances = np.linalg.norm(centers[batch, None, :] - obstacle.center[None, :, :], axis=-1)
            packages, poses = np.where(distances < bound)
            fixed = Box("battery", centers[batch[packages]], axes[batch[packages]], half)
            moving = replace(obstacle, center=obstacle.center[poses], axes=obstacle.axes[poses])
            clear = np.ones(len(batch), dtype=bool)
            clear[packages[gap(fixed, moving) < SEPARATION_MM]] = False
            clear_batches.append(batch[clear])
        if not clear_batches:
            break
        indices = np.concatenate(clear_batches)
    return indices


def first_separated_pair(indices: list[int], centers: np.ndarray, axes: np.ndarray,
                         half: np.ndarray, radii: np.ndarray) -> tuple[int, int] | None:
    ordered = np.asarray(sorted(indices, key=lambda index: radii[index]), dtype=int)
    for high, second in enumerate(ordered[1:], 1):
        first = ordered[:high]
        left = Box("cell", centers[first], axes[first], half)
        right = Box("cell", centers[second], axes[second], half)
        free = np.flatnonzero(gap(left, right) >= SEPARATION_MM)
        if len(free):
            return int(first[free[0]]), int(second)
    return None


def screen_package(name: str, dimensions: tuple[float, float, float], field: tuple,
                   planes: tuple[np.ndarray, np.ndarray], stationary: list[Box],
                   coarse: list[Box], fine: list[Box]) -> dict:
    centers, axes, directions = field
    normals, offsets = planes
    half = np.asarray(dimensions) / 2
    corners = np.asarray(list(product((-1, 1), repeat=3))) * half
    radii = np.linalg.norm(centers[:, None, :] + corners @ axes.swapaxes(-1, -2), axis=-1).max(axis=1)
    support = np.min(offsets - centers @ normals.T - half @ np.abs(axes.swapaxes(-1, -2) @ normals.T), axis=1)
    inside = np.flatnonzero(radii <= OUTER_SCREEN_LIMIT_MM)
    paired = name.startswith("paired_cell")
    report = {"name": name, "dimensions_mm": dimensions, "required_positions": 2 if paired else 1,
              "generated_poses": len(centers), "inside_radius": len(inside)}
    fields = {"preserves_all_neutral_support_planes": inside[support[inside] >= SUPPORT_RESERVE_MM]}
    if not paired:
        fields["all_poses_in_radial_limit"] = inside
    for section, field_indices in fields.items():
        static = stationary_candidates(centers, axes, half, stationary, field_indices)
        retained = []
        coarse_count = 0
        checked = 0
        selected = ()
        for bound in np.arange(30, OUTER_SCREEN_LIMIT_MM + 4, 4):
            pool = static[(radii[static] > bound - 4) & (radii[static] <= bound)] if bound > 30 else static[radii[static] <= bound]
            checked += len(pool)
            coarse_positive = moving_candidates(centers, axes, half, coarse, pool)
            coarse_count += len(coarse_positive)
            fine_positive = moving_candidates(centers, axes, half, fine, coarse_positive)
            retained.extend(fine_positive.tolist())
            if paired:
                selected = first_separated_pair(retained, centers, axes, half, radii) or ()
            elif retained:
                selected = (min(retained, key=lambda i: (radii[i], -support[i])),)
            if selected:
                break
        answer = {"candidate_poses": len(field_indices), "stationary_positive": len(static),
                  "static_poses_checked_in_motion_by_ascending_radius": checked, "coarse_positive_checked": coarse_count,
                  "fine_positive_checked": len(retained), "selected_positions": []}
        for winner in selected:
            pack = Box(name, centers[winner], axes[winner], half)
            answer["selected_positions"].append({
                "center_mm": pack.center.tolist(), "axes": pack.axes.tolist(),
                "radial_extent_mm": float(radii[winner]), "minimum_tripod_plane_margin_mm": float(support[winner]),
                "fixed_separation_lower_bound_mm": min(float(gap(pack, box)) for box in stationary),
                "sampled_sweep_separation_lower_bound_mm": min(float(np.min(gap(pack, box))) for box in fine),
                "search_direction_index": int(directions[winner]),
            })
        report[section] = answer
    return report


def certify_joint_sweep(robot: RobotModel, pack: Box, part: Part, *, clearance_mm: float = 0., early_reject: bool = False) -> dict:
    yaw, pitch = robot.active[2 * (part.leg - 1):2 * part.leg]
    lower, upper = pitch.limits
    count = int(round(np.rad2deg(upper - lower) / 5))
    pitch_width = (upper - lower) / count
    widths = np.array([np.deg2rad(5), pitch_width])
    centers = np.array(list(product((np.arange(72) + 0.5) * widths[0], lower + (np.arange(count) + 0.5) * pitch_width)))
    corners = part.box.center + (np.asarray(list(product((-1, 1), repeat=3))) * part.box.half) @ part.box.axes.T
    if part.frame == yaw.child:
        yaw_radius = np.linalg.norm(np.cross(corners, yaw.axis), axis=1).max()
        pitch_radius = 0.0
    elif part.frame == pitch.name:
        locations = corners @ pitch.rotation.T + pitch.origin * 1000
        yaw_radius = np.linalg.norm(np.cross(locations, yaw.axis), axis=1).max()
        pitch_radius = 0.0
    else:
        yaw_radius = np.linalg.norm(corners, axis=1).max() + np.linalg.norm(np.cross(pitch.origin * 1000, yaw.axis))
        pitch_radius = np.linalg.norm(np.cross(corners, pitch.axis), axis=1).max()
    radii = np.array([yaw_radius, pitch_radius])
    minimum = np.inf
    success_count = 0
    depths = 5
    for depth in range(depths):
        angles = np.zeros((len(centers), 8))
        angles[:, 2 * (part.leg - 1):2 * part.leg] = centers
        pose = forward(robot, angles)
        # The midpoint separating plane remains valid after subtracting the summed joint chord bounds.
        motion = float((2 * np.sin(widths / 4)) @ radii)
        midpoint_gaps = gap(pack, posed_box(part, frame_at(pose, part.frame)))
        if early_reject and midpoint_gaps.min() <= clearance_mm:
            worst = int(np.argmin(midpoint_gaps))
            return {"leg": part.leg, "part": part.name, "certified_cells": success_count, "unresolved_cells": len(centers),
                    "certified_clearance_lower_bound_mm": None, "rejection_pose_deg": np.rad2deg(angles[worst]).tolist(),
                    "rejection_box_gap_mm": float(midpoint_gaps[worst])}
        clearances = midpoint_gaps - motion
        passed = clearances > clearance_mm
        success_count += int(passed.sum())
        if passed.any():
            minimum = min(minimum, float(clearances[passed].min()))
        centers = centers[~passed]
        if not len(centers) or depth == depths - 1:
            break
        widths /= 2
        shifts = np.asarray(list(product((-0.5, 0.5), repeat=2))) * widths
        centers = (centers[:, None, :] + shifts).reshape(-1, 2)
    return {"leg": part.leg, "part": part.name, "certified_cells": success_count, "unresolved_cells": len(centers),
            "certified_clearance_lower_bound_mm": float(minimum) if not len(centers) else None}


def verify_paired_packaging(robot: RobotModel, r3: dict, r7_digest: str, drives: list[Part],
                            members: list[Part], battery_report: Path) -> dict:
    report = json.loads(battery_report.read_text(encoding="utf-8"))
    if report["r7_report_sha256"] != r7_digest:
        raise ValueError("Battery targets were screened against a different R7 chassis")
    pair = next(row for row in report["packages"] if row["name"] == "paired_cell_targets_16x12x5")
    positions = pair["preserves_all_neutral_support_planes"]["selected_positions"]
    if len(positions) != 2:
        raise ValueError("Battery report has no separated pair within the neutral support planes")
    half = np.asarray(pair["dimensions_mm"]) / 2
    packs = [Box("cell_goal", np.asarray(row["center_mm"]), np.asarray(row["axes"]), half) for row in positions]
    first, second = packs
    neutral = forward(robot, np.zeros(8))
    stationary = fixed_parts(robot, neutral, drives, members, r3)
    coarse = swept_parts(robot, drives, 5)
    moving_frames = {name for pitch in robot.active[1::2] for name in (pitch.name, pitch.child)}
    results = []
    for number, pack in enumerate(packs, 1):
        proofs = [certify_joint_sweep(robot, pack, part) for part in drives if part.frame in moving_frames]
        results.append({"position_index": number,
                        "fixed_separation_lower_bound_mm": min(float(gap(pack, box)) for box in stationary),
                        "sampled_sweep_separation_lower_bound_mm": min(float(np.min(gap(pack, box))) for box in coarse),
                        "continuous_angle_cells": proofs})
    return {"battery_report_sha256": hashlib.sha256(battery_report.read_bytes()).hexdigest(),
            "cell_box_dimensions_mm": pair["dimensions_mm"], "pair_separation_lower_bound_mm": float(gap(first, second)),
            "checks": results}


def analyze(urdf: Path, r3_report: Path, r7_report: Path, motor_step: Path, pitch_step: Path, output: Path) -> None:
    robot, r3, r7 = input_reports(urdf, r3_report, r7_report, motor_step, pitch_step)
    neutral = forward(robot, np.zeros(8))
    drives, members = load_r7(robot, r3, r7, motor_step, pitch_step)
    planes = support_planes(neutral.connectors.position * 1000)
    field = field_coordinates(neutral.connectors.position * 1000, planes[0])
    stationary = fixed_parts(robot, neutral, drives, members, r3)
    coarse = swept_parts(robot, drives, 15)
    fine = swept_parts(robot, drives, 5)
    report = {"r7_report_sha256": hashlib.sha256(r7_report.read_bytes()).hexdigest(),
              "neutral_support_plane_offsets_mm": planes[1].tolist(), "support_reserve_mm": SUPPORT_RESERVE_MM,
              "obb_separation_screen_mm": SEPARATION_MM, "outer_screen_limit_mm": OUTER_SCREEN_LIMIT_MM,
              "primary_pose_sweep_per_leg": 72 * 49, "packages": []}
    output.mkdir(parents=True, exist_ok=True)
    for name, dimensions in PACKAGES.items():
        result = screen_package(name, dimensions, field, planes, stationary, coarse, fine)
        report["packages"].append(result)
        (output / "r8_battery_search.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        best = result["preserves_all_neutral_support_planes"]["selected_positions"] or result.get(
            "all_poses_in_radial_limit", {},
        ).get("selected_positions", [])
        if best:
            shape = block(np.zeros(3), np.asarray(dimensions) / 2)
            write_step(output / f"{name}.step", [placed(shape, np.asarray(item["axes"]), np.asarray(item["center_mm"])) for item in best])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    analyze(args.urdf, args.r3_report, args.r7_report, args.motor_step, args.pitch_step, args.output)


if __name__ == "__main__":
    main()
