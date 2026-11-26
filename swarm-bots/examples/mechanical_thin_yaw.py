"""Evaluate the drawing-based HLS3606M-C002 and a segmented 3:1 Yaw drive."""

from __future__ import annotations

import argparse
import hashlib
import json
from dataclasses import dataclass
from itertools import combinations, product
from pathlib import Path

import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import projected_gap, read_servo, yaw_rotation
from examples.mechanical_single_leg import PITCH_TO_SERVO, block, build_fork, cylinder, placed, shared_volume, write_step
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel


@dataclass(frozen=True)
class Box:
    name: str
    center: np.ndarray
    axes: np.ndarray
    half: np.ndarray


def drawing_case(spacing: float, plane: float) -> list[Box]:
    """Conservative boxes from the two orthogonal views, mounting ears and far horn."""
    # Shaft center is 5.75 mm from the short end of the 23 mm body on the 2D drawing.
    # The working-side horn/adapter is represented by the driver in drive().
    shaft_y = -spacing
    midpoint_y = shaft_y - 5.75
    identity = np.eye(3)
    return [
        Box("body", np.array([0, midpoint_y, plane - 18.6]), identity, np.array([6, 11.5, 13.75])),
        *[Box(f"mounting_ears_{side:+}", np.array([0, midpoint_y, plane - 18.6 + side * 9.775]),
              identity, np.array([9.5, 11.5, 0.975])) for side in (-1, 1)],
        Box("back_horn", np.array([0, shaft_y, plane - 18.6 - (13.75 + 18.6) / 2]),
            identity, np.array([6.5, 6.5, (18.6 - 13.75) / 2])),
    ]


def drive(spacing: float, plane: float, driver_teeth: int = 12) -> list[Box]:
    """Cover 3:1 pulley pitch circles and two common tangent segments separately."""
    pitch_mm = 2.0
    radius_small, radius_large = driver_teeth * np.array([1.0, 3.0]) * pitch_mm / (2 * np.pi)
    clearance = 1.0
    result = [
        Box(name, np.array([0, y, plane]), np.eye(3), np.array([r + clearance, r + clearance, 2.0]))
        for name, y, r in (("driver", -spacing, radius_small), ("driven", 0.0, radius_large))
    ]
    fraction = (radius_large - radius_small) / spacing
    if spacing <= radius_small + radius_large + 2 * clearance:
        raise ValueError("Pulley reservations overlap")
    mean_radius = (radius_small + radius_large) / 2
    for sign in (-1, 1):
        normal = np.array([sign * np.sqrt(1 - fraction**2), -fraction, 0])
        tangent = np.array([-normal[1], normal[0], 0])
        position = np.array([0, -spacing / 2, plane]) + mean_radius * normal
        axes = np.stack((normal, tangent, [0, 0, 1]), axis=1)
        span_half = np.sqrt(spacing**2 - (radius_large - radius_small)**2) / 2
        result.append(Box(f"belt_{sign:+}", position, axes, np.array([clearance, span_half + clearance, 2.])))
    return result


def transform(box: Box, rotation: np.ndarray, origin: np.ndarray) -> Box:
    return Box(box.name, origin + rotation @ box.center, rotation @ box.axes, box.half)


def pose_boxes(robot: RobotModel, step: int, critical: list[dict]) -> list[tuple[Box, np.ndarray]]:
    sizes, _, _ = build_fork()
    sampled = np.array(list(product(np.arange(0, 360, step), np.arange(-120, 121, step))), dtype=float)
    placements = []
    for leg, joint in enumerate(robot.active[1::2]):
        cases = np.array([[item["yaw_deg"], item["pitch_deg"]] for item in critical if item["leg"] == leg + 1])
        grid = np.vstack((sampled, cases))
        angles = np.zeros((len(grid), 8))
        angles[:, 2 * leg] = np.deg2rad(grid[:, 0])
        angles[:, 2 * leg + 1] = np.clip(np.deg2rad(grid[:, 1]), *joint.limits)
        link = forward(robot, angles).links[joint.child]
        for name, (center, half) in sizes.items():
            placements.append((Box(f"leg_{leg + 1}_{name}", link.position * 1000 + link.rotation @ center,
                                   link.rotation, np.array(half)), grid))
    return placements


def gap(fixed: Box, moving: Box) -> np.ndarray:
    return projected_gap(fixed.center, fixed.axes, fixed.half, moving.center, moving.axes, moving.half)


def closest(fixed: list[Box], moving: list[tuple[Box, np.ndarray]]) -> dict:
    best = {"gap_mm": float("inf")}
    for sta, (part, angles) in product(fixed, moving):
        distances = gap(sta, part)
        idx = distances.argmin()
        if distances[idx] < best["gap_mm"]:
            best = {"gap_mm": float(distances[idx]), "fixed": sta.name, "moving": part.name,
                    "yaw_deg": float(angles[idx, 0]), "pitch_deg": float(angles[idx, 1])}
    return best


def score_pair(first: list[Box], second: list[Box]) -> float:
    return min(float(gap(a, b)) for a, b in product(first, second))


def inward_clearance(robot: RobotModel) -> dict:
    """Bound the distance from the body center to the R0 lower-part sweep."""
    sizes, _, _ = build_fork()
    verified = forward(robot, np.zeros(8))
    for yaw in robot.active[::2]:
        pose = verified.joints[yaw.name]
        if np.linalg.norm(np.cross(pose.position, pose.rotation @ yaw.axis)) > 1e-8:
            raise ValueError("Radial clearance requires all Yaw axes to pass through the body center")
    angles = np.zeros((2401, 8))
    bound = {name: float("inf") for name in sizes}
    for leg, joint in enumerate(robot.active[1::2]):
        angles[:, 2 * leg + 1] = np.linspace(*joint.limits, len(angles))
        sample_margin = (joint.limits[1] - joint.limits[0]) / (2 * (len(angles) - 1))
        link = forward(robot, angles).links[joint.child]
        for name, (center, half) in sizes.items():
            position = link.position * 1000 + link.rotation @ center
            local = np.einsum("...ji,...j->...i", link.rotation, position)
            nearest = np.linalg.norm(np.maximum(abs(local) - half, 0), axis=-1)
            bound[name] = min(bound[name], float(nearest.min() - sample_margin * np.linalg.norm(abs(np.array(center)) + half)))
        angles.fill(0)
    return bound


def shape_of(box: Box) -> TopoDS_Shape:
    # Cylindrical bodies remove the square-corner false positives from the broad phase.
    if box.name in {"driver", "driven", "back_horn"}:
        primitive = cylinder((0, 0, -box.half[2]), (0, 0, 1), box.half[0], 2 * box.half[2])
    else:
        primitive = block(np.zeros(3), box.half)
    return placed(primitive, box.axes, box.center)


def fixed_clearance(groups: list[list[Box]]) -> tuple[float, list[dict], list[TopoDS_Shape]]:
    """Check inter-shoulder contacts on solid cylinders and drawing envelopes."""
    solids = {id(box): shape_of(box) for group in groups for box in group}
    overlaps = []
    clearance = float("inf")
    for (i, first), (j, second) in combinations(enumerate(groups, 1), 2):
        for a, b in product(first, second):
            broad = float(gap(a, b))
            if broad > 1.0:
                clearance = min(clearance, broad)
                continue
            shape_a, shape_b = solids[id(a)], solids[id(b)]
            distance = BRepExtrema_DistShapeShape(shape_a, shape_b)
            if not distance.IsDone():
                raise RuntimeError("CAD distance did not converge")
            clearance = min(clearance, distance.Value())
            if distance.Value() < 1e-6:
                volume = shared_volume(shape_a, shape_b)
                if volume > 1e-6:
                    overlaps.append({"shoulder_a": i, "part_a": a.name, "shoulder_b": j,
                                     "part_b": b.name, "volume_mm3": volume})
    return clearance, overlaps, list(solids.values())


def certify_lower_sweep(robot: RobotModel, groups: list[list[Box]]) -> dict:
    """Use displacement bounds to cover angles between the point samples."""
    sizes, _, _ = build_fork()
    pairs = []
    for leg, joint in enumerate(robot.active[1::2]):
        yaw = robot.active[2 * leg]
        # A pitch origin on its Yaw axis gives a Yaw displacement bound independent of link length.
        if np.linalg.norm(np.cross(joint.origin, yaw.axis)) * 1000 > 1e-6:
            raise ValueError("Sweep certification requires the Pitch pivot on the Yaw axis")
        yaw_centers = np.linspace(0, 2 * np.pi, 37)
        pitch_centers = np.linspace(*joint.limits, 25)
        grid = np.array(list(product((yaw_centers[:-1] + yaw_centers[1:]) / 2,
                                     (pitch_centers[:-1] + pitch_centers[1:]) / 2)))
        initial_half = np.array([yaw_centers[1] - yaw_centers[0], pitch_centers[1] - pitch_centers[0]]) / 2
        for name, (center, half) in sizes.items():
            corner = abs(np.array(center)) + half
            radii = np.array([np.linalg.norm(corner), np.linalg.norm(corner[[0, 2]])])
            cells, angle_half = grid, initial_half.copy()
            certified_min = float("inf")
            evaluated = 0
            sampled = None
            for _ in range(8):
                evaluated += len(cells)
                angles = np.zeros((len(cells), 8))
                angles[:, 2 * leg:2 * leg + 2] = cells
                pose = forward(robot, angles).links[joint.child]
                dynamic = Box(name, pose.position * 1000 + pose.rotation @ center, pose.rotation, np.array(half))
                gaps = np.min([gap(fixed, dynamic) for group in groups for fixed in group], axis=0)
                bounds = gaps - radii @ angle_half
                positive = bounds > 0
                if positive.any():
                    certified_min = min(certified_min, float(bounds[positive].min()))
                if positive.all():
                    cells = cells[:0]
                    break
                if gaps.min() <= 0:
                    index = gaps.argmin()
                    sampled = {"yaw_deg": float(np.rad2deg(cells[index, 0])),
                               "pitch_deg": float(np.rad2deg(cells[index, 1])), "box_gap_mm": float(gaps[index])}
                    break
                angle_half /= 2
                offsets = np.array(list(product((-1, 1), repeat=2))) * angle_half
                cells = (cells[~positive, None, :] + offsets).reshape(-1, 2)
            pairs.append({"leg": leg + 1, "part": name, "certified": not len(cells),
                          "eval_count": evaluated, "sampled_obstruction": sampled,
                          "minimum_certified_lower_bound_mm": certified_min if not len(cells) else None})
    return {"r0_lower_parts_to_fixed_drive_separated": all(pair["certified"] for pair in pairs), "details": pairs}


def selected_groups(reference: list, phases: list[int], parameters: dict) -> list[list[Box]]:
    spacing = parameters["spacing_mm"]
    plane = parameters["plane_mm"]
    return [
        [transform(box, joint.rotation @ yaw_rotation(np.deg2rad(phase)), joint.position * 1000)
         for box in (*drawing_case(spacing, plane), *drive(spacing, plane, parameters["driver_teeth"]))]
        for joint, phase in zip(reference, phases, strict=True)
    ]


def inspect_pitch_cases(robot: RobotModel, groups: list[list[Box]], step: Path) -> tuple[list[dict], dict]:
    """Check one limiting CF12-6 solid against each conflicting Yaw reservation."""
    shape, mid, half = read_servo(step)
    results = []
    shifts = {distance: float("inf") for distance in (3, 6, 9, 12, 15)}
    for leg, joint in enumerate(robot.active[1::2]):
        grid = np.arange(0, 360, 5)
        q = np.zeros((len(grid), 8))
        q[:, 2 * leg] = np.deg2rad(grid)
        pitch = forward(robot, q).joints[joint.name]
        axes = pitch.rotation @ PITCH_TO_SERVO
        origins = pitch.position * 1000 - axes @ [0, 0, mid[2]]
        moving = Box("pitch_case", origins + axes @ mid, axes, half)
        choices = []
        for i, group in enumerate(groups, 1):
            for box in group:
                distances = gap(box, moving)
                sample = distances.argmin()
                choices.append((float(distances[sample]), sample, i, box))
        distance, sample, i, part = min(choices, key=lambda item: item[0])
        result = {"pitch_leg": leg + 1, "fixed_yaw_leg": i, "fixed_part": part.name,
                  "yaw_deg": int(grid[sample]), "box_gap_mm": distance}
        if distance <= 0:
            result["solid_intersection_with_drawing_reservation_mm3"] = shared_volume(
                placed(shape, axes[sample], origins[sample]), shape_of(part),
            )
        results.append(result)
        for shift in shifts:
            moved = Box(moving.name, moving.center + pitch.rotation @ [0, 0, shift], axes, half)
            shifts[shift] = min(shifts[shift], min(float(gap(box, moved).min()) for group in groups for box in group))
    return results, shifts


def refine_drive(reference: list, layout: tuple, fine: list, output: Path) -> dict:
    rows = []
    selected = None
    for teeth, spacing, plane in product((10, 12), (19, 21, 21.5), (-16.0, -15.0, -14.9)):
        groups = []
        for joint, candidate in zip(reference, layout, strict=True):
            rotation = joint.rotation @ yaw_rotation(np.deg2rad(candidate[3]))
            groups.append([transform(box, rotation, joint.position * 1000)
                           for box in (*drawing_case(spacing, plane), *drive(spacing, plane, teeth))])
        moving = min((closest(group, fine) for group in groups), key=lambda item: item["gap_mm"])
        clearance, overlaps, shapes = fixed_clearance(groups)
        row = {"driver_teeth": teeth, "driven_teeth": 3 * teeth,
               "spacing_mm": spacing, "plane_mm": plane, "fixed_min_gap_lower_bound_mm": clearance,
               "fixed_intersections": overlaps, "moving_limiting_sample": moving}
        rows.append(row)
        if overlaps or moving["gap_mm"] <= 0 or clearance <= 1e-6:
            continue
        score = min(clearance, moving["gap_mm"])
        if selected is None or score > selected[0]:
            selected = (score, row, shapes)
    if selected is not None:
        write_step(output / "hl3606_refined_fixed_envelopes.step", selected[2])
    return {"tested": rows, "best_sampled_clearance_candidate": None if selected is None else selected[1]}


def analyze(urdf: Path, r0_report: Path, drawing: Path, pitch_step: Path, output: Path) -> None:
    robot = RobotModel(urdf.read_bytes())
    r0 = json.loads(r0_report.read_text())
    if robot.sha256 != r0["urdf_sha256"]:
        raise ValueError("This URDF does not match the R0 interference cases")
    if hashlib.sha256(pitch_step.read_bytes()).hexdigest() != r0["step_sha256"]:
        raise ValueError("The CF12-6 STEP does not match the R0 assembly")
    critical = r0["exact_step_tube_intersections"]
    neutral = forward(robot, np.zeros(8))
    reference = [neutral.joints[joint.name] for joint in robot.active[::2]]
    coarse = pose_boxes(robot, 30, critical)
    fine = pose_boxes(robot, 5, critical)
    candidates = []
    phase_angles = np.arange(-180, 180, 30)
    spacings, planes = (19, 23, 27), (-24, -16, -8, 0)
    count = len(phase_angles) * len(spacings) * len(planes)
    for joint in reference:
        leg = []
        for spacing, plane, phase in product(spacings, planes, phase_angles):
            rot = joint.rotation @ yaw_rotation(np.deg2rad(phase))
            shapes = [transform(box, rot, joint.position * 1000)
                      for box in (*drawing_case(spacing, plane), *drive(spacing, plane))]
            result = closest(shapes, coarse)
            leg.append((result["gap_mm"], spacing, plane, int(phase), shapes))
        candidates.append(sorted(leg, key=lambda item: item[0], reverse=True)[:6])
    fixed_pair_scores = {
        (id(first), id(second)): score_pair(first[4], second[4])
        for group_a, group_b in combinations(candidates, 2)
        for first, second in product(group_a, group_b)
    }
    top = sorted((
        (min(*(candidate[0] for candidate in combo),
             *(fixed_pair_scores[id(first), id(second)] for first, second in combinations(combo, 2))), combo)
        for combo in product(*candidates)
    ), key=lambda item: item[0], reverse=True)[:20]
    fine_candidates = {}
    def refined(candidate: tuple) -> dict:
        key = id(candidate)
        if key not in fine_candidates:
            fine_candidates[key] = closest(candidate[4], fine)
        return fine_candidates[key]

    fine_layouts = []
    for coarse_score, combo in top:
        detail = [refined(candidate) for candidate in combo]
        fine_layouts.append((min(coarse_score, *(value["gap_mm"] for value in detail)), combo, detail))
    score, layout, details = max(fine_layouts, key=lambda item: item[0])
    output.mkdir(parents=True, exist_ok=True)
    refinement = refine_drive(reference, layout, fine, output)
    selected = refinement["best_sampled_clearance_candidate"]
    if selected is not None:
        groups = selected_groups(reference, [candidate[3] for candidate in layout], selected)
        refinement["continuous_lower_sweep"] = certify_lower_sweep(robot, groups)
        checks, shifts = inspect_pitch_cases(robot, groups, pitch_step)
        refinement["pitch_case_spot_checks"] = checks
        refinement["pitch_case_radial_shift_sampled_gap_by_mm"] = shifts
    result = {
        "inner_radial_clearance_bound_by_lower_part_mm": inward_clearance(robot),
        "refinements_from_best_coarse_phases": refinement,
        "urdf_sha256": robot.sha256, "drawing_sha256": hashlib.sha256(drawing.read_bytes()).hexdigest(),
        "actuator": "FEETECH HL-3606-C002 (HLS3606M-C002)",
        "coarse_cases_per_shoulder": count, "combined_layouts_fine_checked": len(top),
        "fine_yaw_step_deg": 5, "fine_pitch_step_deg": 5, "r0_cases_included": critical,
        "best_sampled_gap_mm": score,
        "shoulders": [
            {"leg": index + 1, "shaft_offset_mm": spacing, "transmission_plane_mm": plane,
             "shoulder_azimuth_deg": phase, "moving_obstruction": detail}
            for index, ((_, spacing, plane, phase, _), detail) in enumerate(zip(layout, details, strict=True))
        ],
        "scope": "Conservative bounding-box screen. Drawing-based motor with mounting ears and horns; "
                 "two pulley envelopes and two tangent belt segments. Moving lower R0 parts versus fixed "
                 "drive envelopes. No housing, wires, deformation, loaded data or continuous clearance claim.",
    }
    (output / "thin_yaw_screen.json").write_text(json.dumps(result, indent=2) + "\n")
    print(f"Best sampled conservative clearance: {score:.3f} mm")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r0-report", "drawing", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    analyze(args.urdf, args.r0_report, args.drawing, args.pitch_step, args.output)


if __name__ == "__main__":
    main()
