"""Build the R2 remote Pitch study and screen it against R1 fixed drive geometry."""

from __future__ import annotations

import argparse
import hashlib
import json
from dataclasses import dataclass
from itertools import combinations, product
from pathlib import Path

import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_single_leg import (
    PITCH_TO_SERVO,
    annulus,
    block,
    cylinder,
    pitch_carrier,
    placed,
    shared_volume,
    volume,
    write_step,
)
from examples.mechanical_thin_yaw import Box, gap, selected_groups, shape_of, transform
from swarmbots.design_analysis.collision import FOLDED_POSE_DEG
from swarmbots.design_analysis.kinematics import RootPose, forward, sample_angles
from swarmbots.design_analysis.model import RobotModel


@dataclass(frozen=True)
class Feature:
    box: Box
    shape: TopoDS_Shape


def rectangular(name: str, center: list[float], half: list[float]) -> Feature:
    proxy = Box(name, np.array(center), np.eye(3), np.array(half))
    return Feature(proxy, block(proxy.center, proxy.half))


def round_part(name: str, center: list[float], along: int, radius: float,
               thickness: float, bore: float = 0.0) -> Feature:
    origin = np.array(center, dtype=float)
    start = origin.copy()
    start[along] -= thickness / 2
    direction = np.eye(3)[along]
    shape = (annulus(tuple(start), tuple(direction), radius, bore, thickness) if bore else
             cylinder(tuple(start), tuple(direction), radius, thickness))
    half = np.full(3, radius, dtype=float)
    half[along] = thickness / 2
    return Feature(Box(name, origin, np.eye(3), half), shape)


def require_envelope(feature: Feature) -> None:
    rotation = feature.box.axes.T
    shape = placed(feature.shape, rotation, -(rotation @ feature.box.center))
    bounds = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, bounds, False, False)
    if np.any(np.abs(np.array(bounds.Get()).reshape(2, 3)) > feature.box.half + 1e-5):
        raise ValueError(f"Box does not enclose the CAD feature: {feature.box.name}")


def pitch_module(servo: TopoDS_Shape, mid: np.ndarray, half: np.ndarray,
                 shift: float) -> tuple[list[Feature], list[Feature], TopoDS_Shape]:
    # Features are in the original Pitch joint frame in millimeters.
    servo_origin = np.array([0, -mid[2], shift])
    case = Feature(Box("pitch_servo", servo_origin + PITCH_TO_SERVO @ mid,
                       PITCH_TO_SERVO, half), placed(servo, PITCH_TO_SERVO, servo_origin))
    carrier = Feature(Box("carrier", servo_origin + PITCH_TO_SERVO @ [0, -7.5, 4.5],
                          PITCH_TO_SERVO, np.array([10, 17, 1])),
                      placed(pitch_carrier(), PITCH_TO_SERVO, servo_origin))
    # Use outside-diameter blanks. The overlapping pitch circle region is the intended tooth mesh.
    tooth_count = round(shift / 0.5)
    gear_radius = (tooth_count + 2) * 0.5 / 2
    upper = [
        case, carrier,
        round_part("pinion_blank", [0, 17.6, shift], 1, gear_radius, 3, bore=2.475),
        round_part("driven_blank", [0, 17.6, 0], 1, gear_radius, 3, bore=2.5),
        round_part("drive_bearing", [0, 20, 0], 1, 4.0, 1.5, bore=2.5),
        round_part("support_bearing", [0, -15.7, 0], 1, 4.0, 0.8, bore=2.5),
        rectangular("carrier_web", [0, 11.9, (shift - 12) / 2], [3.5, 1.4, (shift + 12) / 2]),
    ]
    crossbar_front = shift + 28.5
    rib_length = crossbar_front + 1 - 6
    lower = [
        round_part("drive_ear", [0, 22.35, 0], 1, 5.5, 3.0, bore=2.5),
        round_part("support_ear", [0, -17.6, 0], 1, 5.5, 3.0, bore=2.5),
        rectangular("drive_rib", [0, 22.35, (crossbar_front + 4) / 2], [4, 1.5, rib_length / 2 + 1]),
        rectangular("support_rib", [0, -17.6, (crossbar_front + 4) / 2], [4, 1.5, rib_length / 2 + 1]),
        rectangular("crossbar", [0, 2.375, crossbar_front + 1.5], [4.5, 21.475, 1.5]),
        round_part("tube", [0, 0, (crossbar_front + 3 + 51.5) / 2],
                   2, 9, 51.5 - crossbar_front - 3, bore=8.4),
        round_part("dock_reservation", [0, 0, 52.53], 2, 7, 2.06),
    ]
    fork = lower[4].shape
    for part in [*lower[2:4], *lower[:2]]:
        fuse = BRepAlgoAPI_Fuse(fork, part.shape)
        if not fuse.IsDone():
            raise RuntimeError("Unable to fuse the Pitch fork")
        fork = fuse.Shape()
    return upper, lower, fork


def local_frames(robot: RobotModel, angles: np.ndarray, leg: int,
                 root: RootPose = RootPose()) -> tuple:
    result = forward(robot, angles, root)
    pitch = robot.active[2 * leg + 1]
    return result.joints[pitch.name], result.links[pitch.child]


def parts_at(robot: RobotModel, angles: np.ndarray, upper: list[Feature], lower: list[Feature],
             root: RootPose = RootPose()) -> list[list[Box]]:
    pose = forward(robot, angles, root)
    legs = []
    for joint in robot.active[1::2]:
        mounts = pose.joints[joint.name]
        links = pose.links[joint.child]
        legs.append([
            *[transform(part.box, mounts.rotation, mounts.position * 1000) for part in upper],
            *[transform(part.box, links.rotation, links.position * 1000) for part in lower],
        ])
    return legs


def extrema(first: list[Box], second: list[Box], label: str, angles: np.ndarray) -> dict:
    best = None
    for a, b in product(first, second):
        distances = np.atleast_1d(gap(a, b))
        index = distances.argmin()
        if best is None or distances[index] < best["gap_mm"]:
            best = {"case": label, "a": a.name, "b": b.name, "gap_mm": float(distances[index]),
                    "sample": int(index), "angles_deg": np.rad2deg(angles[index]).tolist()}
    return best


def screen(robot: RobotModel, fixed: list[list[Box]], upper: list[Feature], lower: list[Feature]) -> dict:
    step_deg = 5
    critical = np.deg2rad(np.array(FOLDED_POSE_DEG))
    single = []
    for leg, pitch in enumerate(robot.active[1::2]):
        grid = np.array(list(product(np.arange(0, 360, step_deg) * np.pi / 180,
                                     np.linspace(*pitch.limits, 49))))
        angles = np.zeros((len(grid), 8))
        angles[:, 2 * leg:2 * leg + 2] = grid
        pose, link = local_frames(robot, angles, leg)
        upper_boxes = [transform(f.box, pose.rotation, pose.position * 1000) for f in upper]
        lower_boxes = [transform(f.box, link.rotation, link.position * 1000) for f in lower]
        for index, group in enumerate(fixed):
            single.append(extrema([*upper_boxes, *lower_boxes], group,
                                  f"leg{leg + 1}_to_fixed{index + 1}", angles))
        single.append(extrema(lower_boxes, upper_boxes, f"leg{leg + 1}_own_upper_to_lower", angles))
    rnd, bounds = sample_angles(robot, 512, 82)
    endpoints = np.zeros((16, 8))
    endpoints[:, 1::2] = np.array(list(product(*bounds[1::2])))
    angles = np.vstack((np.zeros(8), critical, endpoints, rnd))
    poses = parts_at(robot, angles, upper, lower)
    cross_leg = [extrema(poses[i], poses[j], f"leg{i + 1}_to_leg{j + 1}", angles)
                 for i, j in combinations(range(4), 2)]
    approach = []
    zoom = np.arange(0., 31.)
    neutral = np.zeros(8)
    poses_a = parts_at(robot, neutral, upper, lower)
    for twist in range(0, 360, 45):
        half_angle = np.deg2rad(twist) / 2
        # The frames mate at 199.82 mm. The two intended contact plates may touch at the endpoint.
        root = RootPose((0., 0., 0.19982), (0., float(np.cos(half_angle)), float(np.sin(half_angle)), 0.))
        poses_b = parts_at(robot, neutral, upper, lower, root)
        groups_b = [[transform(part, root.rotation(), np.array(root.position) * 1000) for part in group]
                    for group in fixed]
        pairs = [(a, b) for i, group_a in enumerate(poses_a) for j, group_b in enumerate(poses_b)
                 for a, b in product(group_a, group_b)
                 if not (i == j == 0 and a.name == b.name == "dock_reservation")]
        pairs += [(a, b) for groups_a, groups_b in ((fixed, poses_b), (poses_a, groups_b), (fixed, groups_b))
                  for group_a, group_b in product(groups_a, groups_b) for a, b in product(group_a, group_b)]
        translations = np.stack((np.zeros_like(zoom), np.zeros_like(zoom), zoom), axis=1)
        distances = np.full(len(zoom), np.inf)
        for a, b in pairs:
            shifted = Box(b.name, b.center + translations, b.axes, b.half)
            distances = np.minimum(distances, gap(a, shifted))
        approach.extend({"twist_deg": twist, "remaining_gap_mm": float(extra), "projected_gap_mm": float(distance)}
                        for extra, distance in zip(zoom, distances, strict=True))
    return {"single_leg_samples_per_leg": 72 * 49, "single_leg": single,
            "multi_leg_samples": len(angles), "multi_leg": cross_leg, "aligned_leg1_docking": approach}


def verify_representative_contacts(
    robot: RobotModel, fixed: list[list[Box]], upper: list[Feature], lower: list[Feature], report: dict,
) -> dict:
    features = {part.box.name: (part, level) for level, items in enumerate((upper, lower)) for part in items}

    def shape_at(name: str, angles: np.ndarray, leg: int) -> TopoDS_Shape:
        part, level = features[name]
        pose = local_frames(robot, angles, leg)[level]
        return placed(part.shape, pose.rotation, pose.position * 1000)

    def exact(sample: dict, first_leg: int, second_leg: int, stationary: bool) -> dict:
        angles = np.deg2rad(sample["angles_deg"])
        angles[1::2] = np.clip(angles[1::2], *np.array([j.limits for j in robot.active[1::2]]).T)
        a = shape_at(sample["a"], angles, first_leg)
        if stationary:
            box = next(box for box in fixed[second_leg] if box.name == sample["b"])
            b = shape_of(box)
        else:
            b = shape_at(sample["b"], angles, second_leg)
        return {**sample, "intersection_mm3": shared_volume(a, b)}

    fixed_hits = []
    for item in report["single_leg"]:
        if "_to_fixed" in item["case"] and item["gap_mm"] < 0:
            leg, target = item["case"].removeprefix("leg").split("_to_fixed")
            fixed_hits.append(exact(item, int(leg) - 1, int(target) - 1, True))
    case = min(report["multi_leg"], key=lambda item: item["gap_mm"])
    first, second = case["case"].removeprefix("leg").split("_to_leg")
    folded = np.deg2rad(FOLDED_POSE_DEG)
    tube_1 = shape_at("tube", folded, 0)
    tube_4 = shape_at("tube", folded, 3)
    return {
        "upper_or_lower_to_fixed": fixed_hits,
        "worst_multi_leg_case": exact(case, int(first) - 1, int(second) - 1, False),
        "historical_leg_1_to_leg_4_tube_overlap_mm3": shared_volume(tube_1, tube_4),
    }


def check_yaw_spindles(robot: RobotModel, fixed: list[list[Box]]) -> list[dict]:
    """Check the radial Ø8 mm shaft reservation needed from the driven wheel to the Pitch pivot."""
    pose = forward(robot, np.zeros(8))
    collisions = []
    for index, yaw in enumerate(robot.active[::2]):
        pivot = pose.joints[yaw.name]
        pitch = pose.joints[robot.active[2 * index + 1].name]
        span = np.linalg.norm(pitch.position - pivot.position) * 1000
        shaft = round_part("shaft", [0, 0, (span - 16.0) / 2], 2, 4.0, span + 16.0)
        shape = placed(shaft.shape, pivot.rotation, pivot.position * 1000)
        for opponent, group in enumerate(fixed):
            if index == opponent:
                continue
            for reservation in group:
                if reservation.name != "body":
                    continue
                overlap = shared_volume(shape, shape_of(reservation))
                if overlap > 1e-6:
                    collisions.append({"shaft_leg": index + 1, "body_leg": opponent + 1,
                                       "overlap_mm3": overlap})
    return collisions


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r1-report", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--shift", type=float, choices=(9, 12), default=9)
    args = parser.parse_args()
    robot = RobotModel(args.urdf.read_bytes())
    config = json.loads(args.r1_report.read_text(encoding="utf-8"))
    if robot.sha256 != config["urdf_sha256"]:
        raise ValueError("R1 and R2 require the same URDF")
    step, mid, half = read_servo(args.pitch_step)
    upper, lower, fork = pitch_module(step, mid, half, args.shift)
    for feature in (*upper, *lower):
        require_envelope(feature)
    zero = forward(robot, np.zeros(8))
    fixed = selected_groups([zero.joints[joint.name] for joint in robot.active[::2]],
                            [r["shoulder_azimuth_deg"] for r in config["shoulders"]],
                            config["refinements_from_best_coarse_phases"]["best_sampled_clearance_candidate"])
    origin = zero.joints[robot.active[1].name]
    shapes = [shape_of(box) for group in fixed for box in group]
    shapes += [placed(f.shape, origin.rotation, origin.position * 1000) for f in [*upper, *lower[-2:]]]
    shapes.append(placed(fork, origin.rotation, origin.position * 1000))
    if not all(BRepCheck_Analyzer(shape).IsValid() for shape in shapes):
        raise RuntimeError("At least one CAD part is not valid")
    args.output.mkdir(parents=True, exist_ok=True)
    write_step(args.output / "r2_pitch_transfer_neutral.step", shapes)
    result = {
        "urdf_sha256": robot.sha256, "pitch_step_sha256": hashlib.sha256(args.pitch_step.read_bytes()).hexdigest(),
        "r1_report_sha256": hashlib.sha256(args.r1_report.read_bytes()).hexdigest(),
        "pitch_radial_shift_mm": args.shift, "transfer_module_mm": 0.5, "equal_gear_teeth": int(args.shift * 2),
        "fork_volume_mm3": volume(fork), "tube_volume_mm3": volume(lower[-2].shape),
        "pitch_mesh_blank_intentional_intersection_mm3": shared_volume(upper[2].shape, upper[3].shape),
        "screen": screen(robot, fixed, upper, lower),
    }
    result["spot_checks"] = verify_representative_contacts(robot, fixed, upper, lower, result["screen"])
    result["yaw_spindle_to_fixed_body"] = check_yaw_spindles(robot, fixed)
    result["estimated_steel_pitch_blank_mass_g_per_leg"] = sum(volume(f.shape) for f in upper[2:4]) * 0.00785
    (args.output / "r2_screen.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
