"""Build and test split Yaw bearing cassettes and a lightened gear stage."""

from __future__ import annotations

import argparse
import hashlib
import json
from itertools import combinations, product
from pathlib import Path

import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_pitch_transfer import local_frames, pitch_module
from examples.mechanical_single_leg import annulus, block, cylinder, placed, shared_volume, write_step
from examples.mechanical_thin_yaw import Box, gap, transform
from examples.mechanical_yaw_driveline import (
    Mount, Trial, box, dense_motion_bound, drivetrain, feature_shape, min_gap, motor_in_mount,
    placed_boxes, reservations, sample_motion,
)
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel

BRIDGES = (((140, 19), (260, 20)), ((160, 20), (260, 19)), ((200, 19), (320, 20)), ((20, 19), (280, 20)))
BOUND_TOL_MM = 1e-6


def combine(first: TopoDS_Shape, second: TopoDS_Shape, cut: bool = False) -> TopoDS_Shape:
    operation = (BRepAlgoAPI_Cut if cut else BRepAlgoAPI_Fuse)(first, second)
    if not operation.IsDone():
        raise RuntimeError("CAD Boolean failed")
    return operation.Shape()


def cassette(pivot: object, plane: float, bridges: tuple) -> tuple[tuple[Box, ...], list[TopoDS_Shape]]:
    boxes, shapes = [], []
    for sign in (-1, 1):
        seat_z = plane + sign * 5.5
        socket = box("socket", [0, 0, seat_z], [7.5, 7.5, 1.75])
        boxes.extend(placed_boxes((socket,), pivot))
        carrier = cylinder((0, 0, seat_z - 1.75), (0, 0, 1), 7.5, 3.5)
        for direction, radius in bridges:
            spoke = box("radial_strut", [(7 + radius) / 2, 0, seat_z],
                        [(radius - 7) / 2 + 1.7, 2.2, 1.75])
            pillar = box("split_bridge", [radius, 0, plane + sign * 3.625], [1.7, 2.2, 3.625])
            # Use the same azimuth and origin for projected envelopes and exact solid geometry.
            boxes.extend(placed_boxes((spoke, pillar), pivot, direction))
            rotation = np.array([[np.cos(np.deg2rad(direction)), -np.sin(np.deg2rad(direction)), 0],
                                 [np.sin(np.deg2rad(direction)), np.cos(np.deg2rad(direction)), 0],
                                 [0, 0, 1]])
            for part in (spoke, pillar):
                carrier = combine(carrier, placed(block(part.center, part.half), rotation, np.zeros(3)))
            screw_axis = rotation @ [radius, 0, min(plane, seat_z - 1.75) - 0.01]
            carrier = combine(carrier, cylinder(tuple(screw_axis), (0, 0, 1), 1.1, 7.28), cut=True)
        carrier = combine(carrier, cylinder((0, 0, seat_z - 1.76), (0, 0, 1), 6, 3.52), cut=True)
        shapes.append(placed(carrier, pivot.rotation, pivot.position * 1000))
    return tuple(boxes), shapes


def gear_parts(plane: float, trial: Trial) -> tuple[TopoDS_Shape, TopoDS_Shape, dict]:
    if (trial.teeth, trial.module, trial.mesh) != (14, 0.4, "external"):
        raise ValueError("The lightened gear study implements the R3 14/70 external pair")
    module = trial.module
    thickness = 3.5
    pinion_shift = 0.30
    pinion_radius = module * (14 + 2 + 2 * pinion_shift) / 2
    ring_radius = module * (70 + 2 - 2 * pinion_shift) / 2
    bore_outer_ring = 12.6
    location = (0, 0, plane - thickness / 2)
    ring = annulus(location, (0, 0, 1), ring_radius, bore_outer_ring, thickness)
    hub = annulus(location, (0, 0, 1), bore_outer_ring, 4, thickness)
    for angle in np.deg2rad([45, 135, 225, 315]):
        tool = cylinder((float(8.5 * np.cos(angle)), float(8.5 * np.sin(angle)), location[2] - 0.01),
                        (0, 0, 1), 3.1, thickness + 0.02)
        hub = combine(hub, tool, cut=True)
    alpha = np.deg2rad(20)
    base_r = np.array([2.8, 14]) * np.cos(alpha)
    lengths = np.sqrt(np.array([pinion_radius, ring_radius])**2 - base_r**2)
    contact_ratio = (sum(lengths) - trial.distance * np.sin(alpha)) / (np.pi * module * np.cos(alpha))
    return ring, hub, {
        "outer_ring_radius_mm": ring_radius, "pinion_blank_radius_mm": pinion_radius,
        "reference_contact_ratio": float(contact_ratio), "profile_shifts": [pinion_shift, -pinion_shift],
        "mesh_tangential_n_at_0p35_nm": 0.35 / 0.014, "axial_face_width_mm": thickness,
        "state": "Profile-shifted blank envelope only. Attachments and gear strength are open.",
    }


def shape_metrics(shape: TopoDS_Shape, density: float) -> tuple[float, list]:
    gp = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, gp, True)
    return gp.Mass() * density, list(gp.CentreOfMass().Coord())


def verify_cradles(cassettes: list[tuple[tuple[Box, ...], list[TopoDS_Shape]]],
                   arms: tuple[tuple[Box, ...], ...], mounts: tuple[Mount, ...],
                   drives: list[list[tuple[str, TopoDS_Shape]]]) -> dict:
    broad = [min_gap(cassette_, mount.boxes) for (cassette_, _), mount in product(cassettes, mounts)]
    broad.extend(min_gap(a[0], b[0]) for a, b in combinations(cassettes, 2))
    broad.extend(min_gap(a[0], b) for i, a in enumerate(cassettes) for j, b in enumerate(arms) if i != j)
    intersections = []
    # Own bearings meet the intended seat. Rotor, slip ring, both gear blanks and the motor require free space.
    for i, (_, pieces) in enumerate(cassettes):
        for j, fixed in enumerate(drives):
            for part_name, fixed_solid in fixed:
                if i == j and part_name in {"inner_bearing_seat", "outer_bearing_seat"}:
                    continue
                for half, solid in enumerate(pieces):
                    interference = shared_volume(solid, fixed_solid)
                    if interference > 1e-6:
                        intersections.append({"cradle": i + 1, "half": half, "with_leg": j + 1,
                                              "component": part_name, "intersection_mm3": interference})
    for (i, (_, first)), (j, (_, second)) in combinations(enumerate(cassettes, 1), 2):
        for a, b in product(first, second):
            overlap = shared_volume(a, b)
            if overlap > 1e-6:
                intersections.append({"cradle": i, "with_leg": j, "component": "cradle", "intersection_mm3": overlap})
    return {"minimum_fixed_box_gap_mm": min(broad), "solid_intersections": intersections}


def certify_cradle_motion(robot: RobotModel, upper: list, lower: list,
                           cradles: list[tuple[tuple[Box, ...], list[TopoDS_Shape]]],
                           target_margin: float = 0.5) -> dict:
    """Subdivide joint-space cells until the target projected separation is bounded."""
    fixed = tuple(part for group, _ in cradles for part in group)
    corners = np.array(list(product((-1, 1), repeat=3)))
    rows = []
    for leg, pitch in enumerate(robot.active[1::2]):
        yaw_edges = np.linspace(0, 2 * np.pi, 37)
        pitch_edges = np.linspace(*pitch.limits, 25)
        centers = np.array(list(product((yaw_edges[:-1] + yaw_edges[1:]) / 2,
                                         (pitch_edges[:-1] + pitch_edges[1:]) / 2)))
        half = np.array([yaw_edges[1] - yaw_edges[0], pitch_edges[1] - pitch_edges[0]]) / 2
        for z, features in enumerate((upper, lower)):
            for feature in features:
                part = feature.box
                points = part.center + (corners * part.half) @ part.axes.T
                yaw_r = np.linalg.norm(points if z else points[:, :2], axis=1).max()
                pitch_r = np.linalg.norm(points[:, [0, 2]], axis=1).max() if z else 0
                cells, widths = centers, half.copy()
                seen = 0
                witness = None
                bound = float("inf")
                for _ in range(8):
                    seen += len(cells)
                    q = np.zeros((len(cells), 8))
                    q[:, 2 * leg:2 * leg + 2] = cells
                    poses = local_frames(robot, q, leg)[z]
                    moving = transform(part, poses.rotation, poses.position * 1000)
                    gaps = np.min([gap(cradle_box, moving) for cradle_box in fixed], axis=0)
                    conservative = gaps - np.dot(widths, [yaw_r, pitch_r])
                    positive = conservative > target_margin
                    if positive.any():
                        bound = min(bound, float(conservative[positive].min()))
                    if positive.all():
                        cells = cells[:0]
                        break
                    if gaps.min() < target_margin:
                        index = gaps.argmin()
                        witness = {"angles_deg": np.rad2deg(cells[index]).tolist(),
                                   "box_gap_mm": float(gaps[index])}
                        break
                    widths /= 2
                    offsets = np.array(list(product((-1, 1), repeat=2))) * widths
                    cells = (cells[~positive, None, :] + offsets).reshape(-1, 2)
                rows.append({"leg": leg + 1, "part": part.name, "checked_cells": seen,
                             "certified": not len(cells), "witness": witness,
                             "continuous_bound_mm": bound if not len(cells) else None})
    return {"all_parts_certified": all(row["certified"] for row in rows),
            "target_margin_mm": target_margin, "features": rows}


def face_power_search(robot: RobotModel, fixed: tuple[Box, ...], upper: list, lower: list,
                      dimensions: tuple[float, float, float]) -> dict:
    """Try tangential battery trays on four triangular faces inside a 45 mm radial limit."""
    neutral = forward(robot, np.zeros(8))
    half = np.array(dimensions) / 2 + 0.5  # Face margin; connector not included.
    corners = np.array(list(product((-1, 1), repeat=3)))
    positions, matrices = [], []
    for yaw in robot.active[::2]:
        frame = neutral.joints[yaw.name].rotation
        for azimuth, radius, a, b in product(np.arange(0, 180, 10), np.arange(18, 38, 2),
                                             (-6, -3, 0, 3, 6), (-6, -3, 0, 3, 6)):
            phi = np.deg2rad(azimuth)
            rotation = np.array([[np.cos(phi), -np.sin(phi), 0], [np.sin(phi), np.cos(phi), 0], [0, 0, 1]])
            positions.append(frame @ [a, b, -radius])
            matrices.append(frame @ rotation)
    centers, frames = np.array(positions), np.array(matrices)
    extent = np.linalg.norm(centers[:, None, :] + (corners * half) @ frames.swapaxes(-1, -2), axis=-1).max(axis=1)
    mask = extent <= 45
    field = Box("pack_tray", centers[mask], frames[mask], half)
    stationary = np.min([gap(v, field) for v in fixed], axis=0)
    best_static_indices = np.argsort(stationary)[-32:]
    moving = sample_motion(robot, upper, lower, 15, pitch_count=17)
    free = np.flatnonzero(stationary > 0)
    # Compare all statically clear locations with the modeled leg samples.
    # Process small batches and discard a placement as soon as a sample overlaps its envelope.
    for part in (part for group in moving for part in group):
        if not len(free):
            break
        part_grid = Box(part.name, part.center[None, ...], part.axes[None, ...], part.half)
        counts = []
        for batch in np.array_split(free, max(1, (len(free) + 31) // 32)):
            pack_grid = Box(field.name, field.center[batch, None], field.axes[batch, None], field.half)
            counts.append(batch[np.min(gap(pack_grid, part_grid), axis=1) > 0])
        free = np.concatenate(counts)
    best = None
    candidates = best_static_indices if not len(free) else free[np.argsort(stationary[free])[-16:]]
    for index in candidates:
        pack = Box(field.name, field.center[index], field.axes[index], field.half)
        active = min(float(np.min(gap(pack, part))) for group in moving for part in group)
        fixed_gap = float(stationary[index])
        candidate = {"position_mm": pack.center.tolist(), "axes": pack.axes.tolist(),
                     "fixed_gap_mm": fixed_gap, "coarse_single_leg_gap_mm": active,
                     "score_mm": min(fixed_gap, active), "maximum_radius_mm": float(extent[mask][index])}
        if best is None or candidate["score_mm"] > best["score_mm"]:
            best = candidate
    return {"dimensions_mm": dimensions, "radial_limit_mm": 45, "sampled_poses": len(centers),
            "inside_radial_limit": int(mask.sum()), "static_positive_candidates": int((stationary > 0).sum()),
            "coarse_motion_positive_candidates": int(len(free)), "selected_sample": best,
            "scope": "Vendor pack dimensions plus 0.5 mm face margin, no connector or chassis shape. "
                     "Tests the 15-degree grid against single moving legs."}



def route_power(fixed: tuple[Box, ...], shell_radius: float) -> list[dict]:
    rng = np.random.default_rng(72)
    rotations, _ = np.linalg.qr(rng.normal(size=(128, 3, 3)))
    rotations[:, :, 2] *= np.linalg.det(rotations)[:, None]
    translations = np.array(list(product(np.arange(-8, 9, 4), repeat=3)), dtype=float)
    rotations = np.tile(np.concatenate((np.eye(3)[None], rotations)), (len(translations), 1, 1))
    translations = np.repeat(translations, 129, axis=0)
    corners = np.array(list(product((-1, 1), repeat=3)))
    results = []
    for name, dimensions in (("BETAFPV_300", [45, 17, 12]), ("Spektrum_geometry_reference", [42, 19, 12]),
                             ("target_package_only", [32, 16, 10]), ("target_package_only", [27, 14, 9])):
        half = np.array(dimensions) / 2
        locations = translations[:, None, :] + (corners * half) @ rotations.swapaxes(-1, -2)
        wall_gap = shell_radius - np.linalg.norm(locations, axis=-1).max(axis=-1)
        fits = wall_gap >= 0
        report = {"pack": name, "dimensions_mm": dimensions, "sampled_poses": len(translations),
                  "shell_only_candidates": int(fits.sum()), "max_sampled_clearance_mm": None}
        if fits.any():
            moving = Box(name, translations[fits], rotations[fits], half)
            pack_gaps = np.min([gap(part, moving) for part in fixed], axis=0)
            gaps = np.minimum(pack_gaps, wall_gap[fits])
            idx = gaps.argmax()
            report["max_sampled_clearance_mm"] = float(gaps[idx])
            if gaps[idx] > 0:
                report["position_mm"] = moving.center[idx].tolist()
                report["axes"] = moving.axes[idx].tolist()
        results.append(report)
    return results


def analyze(urdf: Path, r3_report: Path, pitch_step: Path, motor_step: Path, output: Path) -> dict:
    robot = RobotModel(urdf.read_bytes())
    previous = json.loads(r3_report.read_text(encoding="utf-8"))
    for path, key in ((urdf, "urdf_sha256"), (pitch_step, "pitch_step_sha256"), (motor_step, "motor_step_sha256")):
        if hashlib.sha256(path.read_bytes()).hexdigest() != previous[key]:
            raise ValueError(f"Mismatched R3 input: {path.name}")
    neutral = forward(robot, np.zeros(8))
    yaws = [neutral.joints[joint.name] for joint in robot.active[::2]]
    selection = previous["candidate_combined"]
    trial = Trial(*(selection[k] for k in ("teeth", "module", "plane_mm", "mesh")))
    arms = tuple(placed_boxes(reservations(trial.plane_mm, float(np.linalg.norm(
        neutral.joints[pitch.name].position - yaw.position)) * 1000), yaw)
                 for yaw, pitch in zip(yaws, robot.active[1::2], strict=True))
    mounts = tuple(Mount(placed_boxes(drivetrain(trial, item["side"]), yaw, item["azimuth_deg"]),
                         item["side"], item["azimuth_deg"], 0, 0)
                   for yaw, item in zip(yaws, previous["combined_detail"]["mounts"], strict=True))
    ring, hub, gear = gear_parts(trial.plane_mm, trial)
    source, _, _ = read_servo(motor_step)
    cradles = [cassette(yaw, trial.plane_mm, route) for yaw, route in zip(yaws, BRIDGES, strict=True)]
    drives = []
    new_mounts = []
    added = []
    for yaw, arm, mount in zip(yaws, arms, mounts, strict=True):
        pinion = mount.boxes[1]
        pinion = Box(pinion.name, pinion.center, pinion.axes,
                     np.array([gear["pinion_blank_radius_mm"]] * 2 + [1.75]))
        pinion_solid = feature_shape(pinion)
        pieces = [placed(solid, yaw.rotation, yaw.position * 1000) for solid in (ring, hub)]
        added.append((pieces[0], pieces[1], pinion_solid))
        drives.append([("motor", motor_in_mount(source, mount)), ("ring", pieces[0]), ("hub", pieces[1]),
                       ("pinion", pinion_solid), *[(part.name, feature_shape(part)) for part in arm]])
        new_mounts.append(Mount((mount.boxes[0], pinion, *mount.boxes[2:]), mount.side, mount.angle, 0, 0))

    servo, mid, half = read_servo(pitch_step)
    upper, lower, _ = pitch_module(servo, mid, half, 9)
    # Treat the new fixed cradles as drive obstacles for all four moving legs, including their own.
    combined_mounts = tuple(Mount((*mount.boxes, *cradle_boxes), mount.side, mount.angle, 0, 0)
                            for mount, (cradle_boxes, _) in zip(new_mounts, cradles, strict=True))
    motion = sample_motion(robot, upper, lower, 5, pitch_count=49)
    swept = dense_motion_bound(arms, combined_mounts, motion, upper, lower)
    stationary = verify_cradles(cradles, arms, tuple(new_mounts), drives)
    fixed_boxes = tuple(part for group in [*arms, *(mount.boxes for mount in combined_mounts)] for part in group)

    result = {
        "r3_report_sha256": hashlib.sha256(r3_report.read_bytes()).hexdigest(),
        "urdf_sha256": robot.sha256, "bridge_routes": BRIDGES, "gear_geometry": gear,
        "stationary_cassette_screen": stationary, "continuous_single_leg_bound": swept,
        "drive_without_cradle_bound": dense_motion_bound(arms, tuple(new_mounts), motion, upper, lower),
        "cradle_adaptive_motion": certify_cradle_motion(robot, upper, lower, cradles),
        "battery_geometry": route_power(fixed_boxes, 24.25),
        "battery_face_pockets": [
            face_power_search(robot, fixed_boxes, upper, lower, dimensions)
            for dimensions in ((45, 17, 12), (32, 16, 10), (27, 14, 9))
        ],
        "masses": [],
    }
    for leg, ((_, pieces), gears) in enumerate(zip(cradles, added, strict=True), 1):
        for label, solid, density in [("cradle_half_a", pieces[0], 0.00105), ("cradle_half_b", pieces[1], 0.00105),
                                      ("steel_rim", gears[0], 0.00785), ("aluminum_hub", gears[1], 0.0027),
                                      ("steel_pinion_blank", gears[2], 0.00785)]:
            mass, center = shape_metrics(solid, density)
            result["masses"].append({"leg": leg, "part": label, "mass_g": mass, "world_com_neutral_mm": center})

    part_masses = np.array([part["mass_g"] for part in result["masses"]])
    centers = np.array([part["world_com_neutral_mm"] for part in result["masses"]])
    result["modeled_parts_subtotal"] = {
        "mass_g": float(part_masses.sum()), "neutral_com_mm": (part_masses @ centers / part_masses.sum()).tolist(),
        "scope": "Cradle halves and gear drive blanks; excludes purchased parts and chassis.",
    }
    output.mkdir(parents=True, exist_ok=True)
    for _, items in cradles:
        if not all(BRepCheck_Analyzer(shape).IsValid() for shape in items):
            raise RuntimeError("Invalid fused bearing cassette")
    write_step(output / "r4_yaw_cassettes.step", [shape for group in drives for _, shape in group]
               + [shape for _, group in cradles for shape in group])
    (output / "r4_carrier.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "pitch-step", "motor-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    analyze(args.urdf, args.r3_report, args.pitch_step, args.motor_step, args.output)


if __name__ == "__main__":
    main()
