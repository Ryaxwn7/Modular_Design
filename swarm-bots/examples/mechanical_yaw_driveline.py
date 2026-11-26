"""Evaluate compact Yaw drives with the hollow spindle and both bearing seats reserved."""

from __future__ import annotations

import argparse
import hashlib
import json
from dataclasses import dataclass
from itertools import combinations, product
from pathlib import Path

import numpy as np
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_pitch_transfer import parts_at, pitch_module
from examples.mechanical_single_leg import annulus, block, cylinder, placed, shared_volume, write_step
from examples.mechanical_thin_yaw import Box, gap, transform, yaw_rotation
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel


@dataclass(frozen=True)
class Trial:
    teeth: int
    module: float
    plane_mm: float
    mesh: str

    @property
    def distance(self) -> float:
        factor = 6 if self.mesh == "external" else 4
        return self.teeth * self.module * factor / 2


@dataclass(frozen=True)
class Mount:
    boxes: tuple[Box, ...]
    side: int
    angle: int
    reserved_gap: float
    movement_gap: float


def box(name: str, center: list[float], half: list[float]) -> Box:
    return Box(name, np.array(center, dtype=float), np.eye(3), np.array(half, dtype=float))


def reservations(plane: float, upper_length: float) -> tuple[Box, ...]:
    base = plane - 8.0
    return (
        box("hollow_spindle", [0, 0, (upper_length + base) / 2], [4, 4, (upper_length - base) / 2]),
        box("inner_bearing_seat", [0, 0, plane - 5.5], [6, 6, 1.75]),
        box("outer_bearing_seat", [0, 0, plane + 5.5], [6, 6, 1.75]),
        box("slip_ring", [0, 0, plane - 10], [4, 4, 3]),
    )


def drivetrain(trial: Trial, side: int) -> tuple[Box, ...]:
    plane = trial.plane_mm
    center = trial.distance
    face = plane + side * 6
    big = (5 * trial.teeth + 2) * trial.module / 2
    small = (trial.teeth + 2) * trial.module / 2
    # Motor housing is modeled at 26 mm using the dimensional note, plus a 3 mm terminal reservation.
    return (
        box("yaw_gear_blank", [0, 0, plane], [big, big, 1.75]),
        box("motor_pinion_blank", [0, -center, plane], [small, small, 1.75]),
        box("motor_case", [0, -center, face + side * 13], [5, 6, 13]),
        box("motor_shaft", [0, -center, face - side * 4.5], [1.5, 1.5, 4.5]),
        box("terminal_clearance", [0, -center, face + side * 27.5], [5, 6, 1.5]),
    )


def placed_boxes(parts: tuple[Box, ...], pivot: object, azimuth: int = 0) -> tuple[Box, ...]:
    rotation = pivot.rotation @ yaw_rotation(np.deg2rad(azimuth))
    return tuple(transform(part, rotation, pivot.position * 1000) for part in parts)


def min_gap(a: tuple[Box, ...], b: tuple[Box, ...]) -> float:
    return min(float(np.min(gap(first, second))) for first, second in product(a, b))


def sample_motion(robot: RobotModel, upper: list, lower: list, step: int,
                  pitch_count: int = 9) -> tuple[tuple[Box, ...], ...]:
    motions = []
    for leg, pitch in enumerate(robot.active[1::2]):
        grid = np.array(list(product(np.deg2rad(np.arange(0, 360, step)), np.linspace(*pitch.limits, pitch_count))))
        angles = np.zeros((len(grid), 8))
        angles[:, 2 * leg:2 * leg + 2] = grid
        motions.append(tuple(parts_at(robot, angles, upper, lower)[leg]))
    return tuple(motions)


def layout_score(mounts: tuple[Mount, ...], reserved: float, pairwise: dict) -> tuple[float, float]:
    static = min(reserved, *(mount.reserved_gap for mount in mounts),
                 *(pairwise[id(a), id(b)] for a, b in combinations(mounts, 2)))
    motion = min(mount.movement_gap for mount in mounts)
    return static, motion


def study_trial(trial: Trial, pivots: list, arms: tuple[tuple[Box, ...], ...],
                motion: tuple[tuple[Box, ...], ...]) -> tuple[dict, tuple[Mount, ...], tuple[Mount, ...]]:
    groups = []
    reserved_gap = min(min_gap(a, b) for a, b in combinations(arms, 2))
    for leg, pivot in enumerate(pivots):
        choices = []
        for side, phase in product((-1, 1), range(0, 360, 30)):
            parts = placed_boxes(drivetrain(trial, side), pivot, phase)
            # Only the ring occupies its own coaxial spindle. The pinion, shaft, motor and cable must clear it.
            static = min(min_gap(parts[1:], arms[leg]),
                         *(min_gap(parts, arm) for index, arm in enumerate(arms) if index != leg))
            movement = min(min_gap(parts, moving) for moving in motion)
            choices.append(Mount(parts, side, phase, static, movement))
        static_best = sorted(choices, key=lambda r: r.reserved_gap, reverse=True)[:4]
        combined_best = sorted(choices, key=lambda r: min(r.reserved_gap, r.movement_gap), reverse=True)[:4]
        groups.append(list({id(mount): mount for mount in (*static_best, *combined_best)}.values()))

    pairwise = {(id(a), id(b)): min_gap(a.boxes, b.boxes)
                for g1, g2 in combinations(groups, 2) for a, b in product(g1, g2)}
    combos = [(layout_score(mounts, reserved_gap, pairwise), mounts) for mounts in product(*groups)]
    (static_gap, static_motion), static_layout = max(combos, key=lambda row: (row[0][0], row[0][1]))
    (combined_static, combined_motion), combined_layout = max(combos, key=lambda row: min(row[0]))
    row = {
        **trial.__dict__, "motor_to_yaw_axis_mm": trial.distance, "bearing_spindle_reservation_gap_mm": reserved_gap,
        "static_best_gap_mm": static_gap, "static_best_moving_gap_mm": static_motion,
        "combined_static_gap_mm": combined_static, "combined_moving_gap_mm": combined_motion,
        "combined_min_gap_mm": min(combined_static, combined_motion),
    }
    return row, static_layout, combined_layout


def feature_shape(part: Box) -> TopoDS_Shape:
    radial = {"hollow_spindle": 2.5, "inner_bearing_seat": 4, "outer_bearing_seat": 4,
              "yaw_gear_blank": 4, "motor_pinion_blank": 1.5}
    start = (0, 0, -part.half[2])
    normal = (0, 0, 1)
    if part.name in radial:
        shape = annulus(start, normal, part.half[0], radial[part.name], 2 * part.half[2])
    elif part.name in {"slip_ring", "motor_shaft"}:
        shape = cylinder(start, normal, part.half[0], 2 * part.half[2])
    else:
        shape = block(np.zeros(3), part.half)
    return placed(shape, part.axes, part.center)


def dense_motion_bound(
    arms: tuple[tuple[Box, ...], ...], mounts: tuple[Mount, ...], motion: tuple[tuple[Box, ...], ...],
    upper: list, lower: list,
) -> dict:
    """Bound the gaps between 5° samples for the R2 parts and the fixed R3 package."""
    corners = np.array(list(product((-1, 1), repeat=3)))
    half_step = np.deg2rad(2.5)
    margin = {}
    for feature, moving_pitch in [(item, False) for item in upper] + [(item, True) for item in lower]:
        box_ = feature.box
        positions = box_.center + (corners * box_.half) @ box_.axes.T
        if moving_pitch:
            # The Pitch pivot is on the Yaw axis. Over all Pitch angles, its full radial distance
            # bounds the subsequent Yaw displacement, while the local x-z radius bounds Pitch.
            yaw_radius = np.linalg.norm(positions, axis=-1).max()
            pitch_radius = np.linalg.norm(positions[:, [0, 2]], axis=-1).max()
        else:
            yaw_radius = np.linalg.norm(positions[:, :2], axis=-1).max()
            pitch_radius = 0.0
        margin[box_.name] = (yaw_radius + pitch_radius) * half_step

    min_drive, min_away = float("inf"), float("inf")
    for leg, moving in enumerate(motion):
        for part in moving:
            drive = min(float(np.min(gap(box_, part))) for mount in mounts for box_ in mount.boxes)
            supports_away = min(float(np.min(gap(box_, part))) for index, group in enumerate(arms)
                                if index != leg for box_ in group)
            min_drive = min(min_drive, drive - margin[part.name])
            min_away = min(min_away, supports_away - margin[part.name])
    return {"fixed_drive_continuous_gap_lower_bound_mm": min_drive,
            "other_leg_supports_continuous_gap_lower_bound_mm": min_away,
            "angular_half_step_deg": 2.5}


def motor_in_mount(source: TopoDS_Shape, mount: Mount) -> TopoDS_Shape:
    case = mount.boxes[2]
    # Pololu's +Z output face is z=10 mm. The D-shaft ends at z=19 mm in the source file.
    align = np.array([[0, mount.side, 0], [1, 0, 0], [0, 0, -mount.side]])
    frame = case.axes @ align
    face = case.center - mount.side * 13 * case.axes[:, 2]
    return placed(source, frame, face - frame @ [0, 0, 10])


def check_assembly(arms: tuple[tuple[Box, ...], ...], mounts: tuple[Mount, ...],
                   source: TopoDS_Shape, motion: tuple[tuple[Box, ...], ...], output: Path) -> dict:
    hardware = [[feature_shape(part) for part in group] for group in arms]
    motors = [motor_in_mount(source, mount) for mount in mounts]
    gaps = []
    for leg, (mount, moving) in enumerate(zip(mounts, motion, strict=True)):
        worst = min((float(np.min(gap(fixed, moving_part))), source_leg + 1, fixed.name, moving_part.name)
                    for source_leg, fixed_mount in enumerate(mounts)
                    for fixed, moving_part in product(fixed_mount.boxes, moving))
        away = min((float(np.min(gap(fixed, moving_part))), source_leg + 1, fixed.name, moving_part.name)
                   for source_leg, group in enumerate(arms) if source_leg != leg
                   for fixed, moving_part in product(group, moving))
        gaps.append({"moving_leg": leg + 1, "drive_gap_mm": worst[0], "drive_leg": worst[1],
                     "drive_feature": worst[2], "drive_moving_feature": worst[3],
                     "other_support_gap_mm": away[0], "other_support_leg": away[1],
                     "other_support_feature": away[2], "other_support_moving_feature": away[3]})
    exact_overlaps = []
    for leg, motor_shape in enumerate(motors):
        for opponent, group in enumerate(hardware):
            for part, shape in zip(arms[opponent], group, strict=True):
                overlap = shared_volume(motor_shape, shape)
                if overlap > 1e-6:
                    exact_overlaps.append({"motor_leg": leg + 1, "support_leg": opponent + 1,
                                           "support_feature": part.name, "intersection_mm3": overlap})
    primitives = [feature_shape(part) for mount in mounts for part in mount.boxes[:2]]
    write_step(output / "r3_combined_yaw_candidate.step", [*motors, *primitives, *sum(hardware, [])])
    return {
        "mounts": [{"azimuth_deg": mount.angle, "side": mount.side} for mount in mounts],
        "original_motor_step_to_support_overlaps": exact_overlaps,
        "five_degree_screen": gaps,
        "scope": "Moving R2 Pitch/leg reservations versus fixed motor, gears, leads and other-leg supports. "
                 "Same-leg support to upper carrier seating, the complete Yaw carrier and gear tooth engagement "
                 "still require structural design.",
    }


def analyze(urdf: Path, pitch_step: Path, motor_step: Path, output: Path) -> dict:
    robot = RobotModel(urdf.read_bytes())
    zero = forward(robot, np.zeros(8))
    pivots = [zero.joints[j.name] for j in robot.active[::2]]
    pitch_pivots = [zero.joints[j.name] for j in robot.active[1::2]]
    upper_lengths = [np.linalg.norm(a.position - b.position) * 1000
                     for a, b in zip(pivots, pitch_pivots, strict=True)]
    servo, mid, half = read_servo(pitch_step)
    upper, lower, _ = pitch_module(servo, mid, half, 9)
    motion = sample_motion(robot, upper, lower, 45)

    rows = []
    for teeth, module, plane, mesh in product((12, 14), (0.35, 0.4), (-14., -10., -6., -2.), ("external", "internal")):
        trial = Trial(teeth, module, plane, mesh)
        arms = tuple(placed_boxes(reservations(plane, length), pivot)
                     for length, pivot in zip(upper_lengths, pivots, strict=True))
        row, static, combined = study_trial(trial, pivots, arms, motion)
        rows.append((row, arms, static, combined))
    selection, arms, mounts, _ = max(rows, key=lambda item: item[0]["static_best_gap_mm"])
    combined, combined_arms, _, combined_mounts = max(rows, key=lambda item: item[0]["combined_min_gap_mm"])
    motor, motor_mid, motor_half = read_servo(motor_step)
    bounds = [motor_mid - motor_half, motor_mid + motor_half]
    if not np.allclose(bounds, [[-6, -5, -17.2], [6, 5, 19]], atol=0.1):
        raise ValueError("Unexpected coordinate frame or motor family for Pololu mmgm-cb")
    output.mkdir(parents=True, exist_ok=True)
    write_step(output / "r3_static_yaw_package.step", [
        feature_shape(part) for group in [*arms, *(mount.boxes for mount in mounts)] for part in group
    ])
    dense = sample_motion(robot, upper, lower, 5, pitch_count=49)
    result = {
        "continuous_single_leg_bound": dense_motion_bound(combined_arms, combined_mounts, dense, upper, lower),
        "urdf_sha256": robot.sha256, "pitch_step_sha256": hashlib.sha256(pitch_step.read_bytes()).hexdigest(),
        "geometry_basis": "Pololu #3068 drawing case 10 × 12 × 26 mm plus terminals, and a provisional "
                          "5:1 stage. Both bearing seats, hollow spindle, slip ring and pinion shaft reserved. "
                          "Projection gaps compare boxes including round-part envelopes.",
        "sample_coverage": "72 samples per leg (eight Yaw and nine Pitch points) for the original R2 lower and upper parts",
        "candidate_static": {**selection,
                             "phases_deg": [mount.angle for mount in mounts], "motor_axial_sides": [mount.side for mount in mounts]},
        "candidate_combined": combined, "summary": [entry[0] for entry in rows],
        "motor_step_sha256": hashlib.sha256(motor_step.read_bytes()).hexdigest(),
        "motor_step_bounds_mm": [point.tolist() for point in bounds],
        "combined_detail": check_assembly(combined_arms, combined_mounts, motor,
                                          dense, output),
    }
    (output / "r3_yaw_study.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "pitch-step", "motor-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    analyze(args.urdf, args.pitch_step, args.motor_step, args.output)


if __name__ == "__main__":
    main()
