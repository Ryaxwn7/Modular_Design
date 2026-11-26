"""Assemble four R15 harnesses and bound their clearance over continuous joint ranges."""

from __future__ import annotations

import argparse
import hashlib
import json
from itertools import product
from pathlib import Path

import numpy as np

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_dual_axis_bench import build_yaw_leg, load_archives
from examples.mechanical_integration import NYLON, Part, frame_at, inventory_part, posed_box, posed_solid
from examples.mechanical_packaging import input_reports, load_r7
from examples.mechanical_single_leg import write_step
from examples.mechanical_thin_yaw import Box, gap
from examples.mechanical_yaw_retention import archived_pitch_groups, gap_mm
from swarmbots.design_analysis.collision import FOLDED_POSE_DEG
from swarmbots.design_analysis.kinematics import ForwardResult, Poses, forward
from swarmbots.design_analysis.model import RobotModel

CORNERS = np.array(list(product((-1., 1.), repeat=3)))
HARNESS_NAMES = ("plug_external_envelope", "pigtail_envelope")
PITCH_REPORTING_MARGIN_MM = 2.0


def corners(box: Box) -> np.ndarray:
    return box.center + (CORNERS * box.half) @ box.axes.T


def oriented_axis(pose: Poses, axis: np.ndarray) -> np.ndarray:
    return pose.rotation @ axis


def yaw_support(points: np.ndarray, axis: np.ndarray, direction: np.ndarray) -> float:
    """Maximum directional projection of the vertices over an unrestricted axial rotation."""
    axial = points @ axis
    radial = np.linalg.norm(points - axial[..., None] * axis, axis=-1)
    alignment = np.clip(axis @ direction, -1.0, 1.0)
    return float(np.max(axial * alignment + radial * np.sqrt(1 - alignment**2)))


def relative_vertices(part: Part, joint: Poses, pose: Poses) -> np.ndarray:
    local_box = corners(part.box)
    locations = local_box @ pose.rotation.swapaxes(-1, -2) + pose.position[..., None, :] * 1000
    return (locations - joint.position * 1000) @ joint.rotation


def pitch_samples(robot: RobotModel, leg: int) -> tuple[ForwardResult, float]:
    pitch_number = 2 * leg - 1
    low, high = robot.active[pitch_number].limits
    count = int(np.ceil(np.rad2deg(high - low) - 1e-9))
    angles = np.zeros((count + 1, len(robot.active)))
    angles[:, pitch_number] = np.linspace(low, high, count + 1)
    return forward(robot, angles), (high - low) / count


def cross_clearance(
    robot: RobotModel, neutral: ForwardResult, harnesses: list[Part], parts: list[Part],
) -> list[dict]:
    """Use separating planes and conservative Pitch chord bounds for every target pair."""
    yaw_joints = {leg: yaw for leg, yaw in enumerate(robot.active[::2], 1)}
    yaw_frames = {leg: frame_at(neutral, joint.name) for leg, joint in yaw_joints.items()}
    yaw_axes = {leg: oriented_axis(yaw_frames[leg], joint.axis) for leg, joint in yaw_joints.items()}
    pitch_joints = {leg: pitch for leg, pitch in enumerate(robot.active[1::2], 1)}
    samples = {leg: pitch_samples(robot, leg) for leg in yaw_joints}
    supports = []
    for feature in parts:
        leg = feature.leg
        if feature.frame == robot.root or feature.frame == yaw_joints[leg].name:
            supports.append((feature, "fixed", corners(posed_box(feature, frame_at(neutral, feature.frame))), 0.0))
        elif feature.frame == pitch_joints[leg].child:
            sweep, step = samples[leg]
            points = relative_vertices(feature, yaw_frames[leg], frame_at(sweep, feature.frame))
            max_radius = np.linalg.norm(np.cross(corners(feature.box), pitch_joints[leg].axis), axis=1).max()
            # Every point moves by at most this chord between a sample and its nearest intermediate pose.
            supports.append((feature, "pitch", points, float(2 * max_radius * np.sin(step / 4))))
        else:
            points = relative_vertices(feature, yaw_frames[leg], frame_at(neutral, feature.frame))
            supports.append((feature, "yaw", points, 0.0))

    rows = []
    for harness in harnesses:
        own = harness.leg
        origin = yaw_frames[own].position * 1000
        source = relative_vertices(harness, yaw_frames[own], frame_at(neutral, harness.frame))
        for feature, motion, points, allowance in supports:
            target = feature.leg
            if target == own and motion != "fixed":
                continue
            directions = [yaw_axes[own]]
            if target and target != own:
                divider = yaw_axes[own] - yaw_axes[target]
                directions.append(divider / np.linalg.norm(divider))
            lower_bounds = []
            for normal in directions:
                harness_min = origin @ normal - yaw_support(source, yaw_joints[own].axis, -normal @ yaw_frames[own].rotation)
                if motion == "fixed":
                    target_max = np.max(points @ normal)
                else:
                    target_frame = yaw_frames[target]
                    target_max = target_frame.position @ normal * 1000 + yaw_support(
                        points, yaw_joints[target].axis, normal @ target_frame.rotation,
                    )
                lower_bounds.append(float(harness_min - target_max - allowance))
            selected = int(np.argmax(lower_bounds))
            rows.append({"harness_leg": own, "harness": harness.name, "target_leg": target, "target": feature.name,
                         "motion": motion, "continuous_gap_lower_mm": lower_bounds[selected],
                         "separating_axis": directions[selected].tolist()})
    return rows


def same_leg_pitch(
    robot: RobotModel, neutral: ForwardResult, harnesses: list[Part], moving: list[Part],
) -> list[dict]:
    """Certify intervals using a local box gap or exact CAD distance at their center."""
    pitch_joint = robot.active[1]
    low, high = pitch_joint.limits
    edges = np.linspace(low, high, 13)
    joints = np.zeros(len(robot.active))
    rows = []
    for source in harnesses:
        source_pose = frame_at(neutral, source.frame)
        source_box = posed_box(source, source_pose)
        source_solid = posed_solid(source, source_pose)
        for target in moving:
            radius = np.linalg.norm(np.cross(corners(target.box), pitch_joint.axis), axis=1).max()
            intervals = list(zip(edges[:-1], edges[1:], strict=True))
            minimum = np.inf
            exact_calls = 0
            unresolved = []
            margin_witnesses = []
            while intervals:
                left, right = intervals.pop()
                joints[1] = (left + right) / 2
                pose = frame_at(forward(robot, joints), target.frame)
                bound = 2 * radius * np.sin((right - left) / 4)
                separation = float(gap(source_box, posed_box(target, pose)))
                if separation <= bound + PITCH_REPORTING_MARGIN_MM:
                    separation = gap_mm(source_solid, posed_solid(target, pose))
                    exact_calls += 1
                    if separation < PITCH_REPORTING_MARGIN_MM:
                        margin_witnesses.append({"pitch_deg": float(np.rad2deg(joints[1])), "gap_mm": separation})
                can_subdivide = right - left > np.deg2rad(0.02)
                one_pose_within_margin = separation < PITCH_REPORTING_MARGIN_MM
                if separation > bound + 1e-6 and (
                    separation > bound + PITCH_REPORTING_MARGIN_MM or one_pose_within_margin or not can_subdivide
                ):
                    minimum = min(minimum, separation - bound)
                elif separation <= 1e-6 or not can_subdivide:
                    unresolved.append({"pitch_deg": np.rad2deg([left, right]).tolist(), "midpoint_gap_mm": separation})
                else:
                    intervals.extend(((left, joints[1]), (joints[1], right)))
            rows.append({"harness": source.name, "target": target.name, "exact_distance_calls": exact_calls,
                         "continuous_gap_lower_mm": float(minimum) if not unresolved else None, "unresolved": unresolved,
                         "below_reporting_margin_poses": margin_witnesses})
    return rows


def harness_mass(robot: RobotModel, harnesses: list[Part], r13: dict, r15: dict) -> dict:
    by_name = dict(zip(HARNESS_NAMES, (0.25, 0.40), strict=True))
    if not np.isclose(sum(by_name.values()), r15["single_leg_mass_allowance_g"]):
        raise ValueError("R16 mass split must sum to the R15 harness allowance")
    nominal = {}
    for variant, angles in (("neutral", np.zeros(8)), ("historical_fold", np.deg2rad(FOLDED_POSE_DEG))):
        state = forward(robot, angles)
        rows = []
        for part in harnesses:
            pose = frame_at(state, part.frame)
            center = pose.position * 1000 + pose.rotation @ part.com_local_mm
            rows.append({"leg": part.leg, "part": part.name, "mass_g": by_name[part.name], "center_mm": center.tolist()})
        nominal[variant] = rows
    moment = sum(row["mass_g"] * np.asarray(row["center_mm"]) for row in nominal["neutral"])
    base_g = r13["mass"]["subtotal_g"]
    subtotal = base_g + sum(row["mass_g"] for row in nominal["neutral"])
    center = (base_g * np.asarray(r13["mass"]["neutral_com_mm"]) + moment) / subtotal
    return {**nominal, "listed_subtotal_g": subtotal, "listed_neutral_com_mm": center.tolist(),
            "with_reserves_g": r15["mass_g"]}


def analyze(args: argparse.Namespace) -> None:
    robot, r3, r7 = input_reports(args.urdf, args.r3_report, args.r7_report, args.motor_step, args.pitch_step)
    _, r12, r13 = load_archives(args.r11_dir, args.r12_dir, args.r13_dir)
    r15_path = args.r15_dir / "r15_harness_geometry.json"
    r15 = json.loads(r15_path.read_text(encoding="utf-8"))
    r13_path = args.r13_dir / "r13_slip_ring_mount.json"
    sources = {key: hashlib.sha256(path.read_bytes()).hexdigest() for key, path in (
        ("r13_report", r13_path), ("r15_report", r15_path), ("pitch_step", args.pitch_step),
        *((name, args.r15_dir / f"r15_{name}.step") for name in HARNESS_NAMES),
    )}
    if r15["r13_report_sha256"] != sources["r13_report"] or r15["pitch_step_sha256"] != sources["pitch_step"]:
        raise ValueError("R15 must match the R13 hardware and official servo used here")
    hardware, chassis_members = load_r7(robot, r3, r7, args.motor_step, args.pitch_step)
    upper, lower = archived_pitch_groups(args.pitch_step, args.r10_dir, args.r11_dir)
    harness = {name: read_servo(args.r15_dir / f"r15_{name}.step")[0] for name in HARNESS_NAMES}
    harnesses = []
    parts = []
    for leg, (yaw, pitch) in enumerate(zip(robot.active[::2], robot.active[1::2], strict=True), 1):
        baseline = {p.name: p.shape for p in hardware if p.leg == leg and p.frame in {yaw.name, yaw.child}}
        drive = build_yaw_leg(baseline, args.r11_dir, args.r12_dir, args.r13_dir, r12, r13, leg)
        parts.extend(inventory_part(name, leg, yaw.child if name in drive.rotating else yaw.name, solid)
                     for name, solid in drive.solids.items())
        for group, frame in ((upper, pitch.name), (lower, pitch.child)):
            parts.extend(inventory_part(name, leg, frame, solid) for name, solid in group)
        harnesses.extend(inventory_part(name, leg, yaw.child, solid, mass_g=1.0) for name, solid in harness.items())

    neutral = forward(robot, np.zeros(len(robot.active)))
    cross = cross_clearance(robot, neutral, harnesses, chassis_members + parts + harnesses)
    cross_unresolved = [row for row in cross if row["continuous_gap_lower_mm"] <= 0]
    print(f"Cross-leg and fixed coverage: {len(cross)} pairs, {len(cross_unresolved)} unresolved", flush=True)
    same = same_leg_pitch(robot, neutral, [part for part in harnesses if part.leg == 1],
                          [part for part in parts if part.frame == robot.active[1].child])
    print(f"Same-leg Pitch coverage: {len(same)} pairs, {sum(bool(row['unresolved']) for row in same)} unresolved", flush=True)
    report = {"source_sha256": sources, "cross_leg_and_fixed_checks": cross, "same_leg_pitch_checks": same,
              "same_leg_pitch_reporting_margin_mm": PITCH_REPORTING_MARGIN_MM,
              "mass": harness_mass(robot, harnesses, r13, r15), "unresolved_cross_leg_or_fixed_pairs": cross_unresolved,
              "nominal_dock_radii_mm": (np.linalg.norm(neutral.connectors.position, axis=-1) * 1000).tolist(),
              "physical_measurements": "pending"}
    output = args.output
    output.mkdir(parents=True, exist_ok=True)
    if args.export_assembly:
        chassis_path = args.r7_report.with_name("r7_chassis.step")
        chassis = inventory_part("chassis", 0, robot.root, read_servo(chassis_path)[0], density=NYLON)
        if not np.isclose(chassis.mass_g, r7["chassis_mass_g"], atol=1e-5, rtol=0):
            raise ValueError("The exported chassis does not match the R7 solid")
        sources["chassis_step"] = hashlib.sha256(chassis_path.read_bytes()).hexdigest()
        write_step(output / "r16_four_leg_assembly.step",
                   [posed_solid(part, frame_at(neutral, part.frame)) for part in [chassis, *parts, *harnesses]])
    (output / "r16_harness_clearance.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "r10-dir", "r11-dir", "r12-dir", "r13-dir", "r15-dir",
                 "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--export-assembly", action="store_true")
    analyze(parser.parse_args())


if __name__ == "__main__":
    main()
