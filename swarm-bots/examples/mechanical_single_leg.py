"""Build an initial CF12-6 single-leg STEP and find obstructions through the original travel."""

from __future__ import annotations

import argparse
import hashlib
import json
from itertools import combinations, product
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Builder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepGProp import BRepGProp
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.TopoDS import TopoDS_Compound, TopoDS_Shape
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf

from examples.mechanical_cad_screen import projected_gap, read_servo, yaw_rotation
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel

PITCH_TO_SERVO = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])


def placed(shape: TopoDS_Shape, frame: np.ndarray, position: np.ndarray) -> TopoDS_Shape:
    transform = gp_Trsf()
    transform.SetValues(*np.column_stack((frame, position)).ravel())
    return BRepBuilderAPI_Transform(shape, transform, False).Shape()


def block(center: np.ndarray, half: np.ndarray) -> TopoDS_Shape:
    return BRepPrimAPI_MakeBox(gp_Pnt(*(center - half)), *(2 * half)).Shape()


def cylinder(position: tuple[float, float, float], direction: tuple[float, float, float],
             radius: float, length: float) -> TopoDS_Shape:
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*position), gp_Dir(*direction)), radius, length).Shape()


def annulus(position: tuple[float, float, float], direction: tuple[float, float, float],
            outer: float, inner: float, length: float) -> TopoDS_Shape:
    return BRepAlgoAPI_Cut(cylinder(position, direction, outer, length),
                           cylinder(position, direction, inner, length)).Shape()


def write_step(path: Path, shapes: list[TopoDS_Shape]) -> None:
    assembly = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(assembly)
    for shape in shapes:
        builder.Add(assembly, shape)
    writer = STEPControl_Writer()
    if writer.Transfer(assembly, STEPControl_AsIs) != IFSelect_RetDone or writer.Write(str(path)) != IFSelect_RetDone:
        raise RuntimeError(f"STEP export failed: {path}")


def volume(shape: TopoDS_Shape) -> float:
    properties = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, properties, True)
    return properties.Mass()


def shared_volume(shape: TopoDS_Shape, other: TopoDS_Shape) -> float:
    intersection = BRepAlgoAPI_Common(shape, other)
    if not intersection.IsDone():
        raise RuntimeError("CAD intersection did not converge")
    return volume(intersection.Shape())


def build_fork() -> tuple[dict, dict[str, TopoDS_Shape], TopoDS_Shape]:
    # Positive and negative Y cheek inner faces are 16.1 mm from the Pitch midplane.
    dimensions = {
        "drive_ear": ([0, 17.6, 2], [6, 1.5, 8]),
        "support_ear": ([0, -17.6, 2], [6, 1.5, 8]),
        "drive_rib": ([0, 17.6, 18], [4, 1.5, 12]),
        "support_rib": ([0, -17.6, 18], [4, 1.5, 12]),
        "crossbar": ([0, 0, 30], [4, 19.1, 1.5]),
        "tube": ([0, 0, 41.5], [9, 9, 10]),
    }
    pieces = {name: block(np.array(center), np.array(half)) for name, (center, half) in dimensions.items()}
    for name, y in (("drive_ear", 16.1), ("support_ear", -19.1)):
        pieces[name] = BRepAlgoAPI_Cut(
            pieces[name], cylinder((0, y, 0), (0, 1, 0), 2.5, 3),
        ).Shape()
    fork = pieces["crossbar"]
    for name in ("drive_rib", "support_rib", "drive_ear", "support_ear"):
        fork = BRepAlgoAPI_Fuse(fork, pieces[name]).Shape()
    pieces["tube"] = annulus((0, 0, 31.5), (0, 0, 1), 9, 8.4, 20)
    return dimensions, pieces, fork


def build_yaw_cassette() -> list[TopoDS_Shape]:
    # Envelope parts. Seat tolerances, belt teeth, hub fixing and the slip-ring lead exit are still open.
    return [
        annulus((0, 0, -13), (0, 0, 1), 7.5, 6, 12),    # bearing housing
        annulus((0, 0, -12), (0, 0, 1), 6, 4, 3.5),     # lower 8 mm bore bearing
        annulus((0, 0, -5), (0, 0, 1), 6, 4, 3.5),      # upper 8 mm bore bearing
        annulus((0, 0, -13), (0, 0, 1), 4, 2.5, 21),   # hollow 8/5 mm spindle
        annulus((0, 0, 2), (0, 0, 1), 8.4, 4, 4),      # driven pulley envelope
        cylinder((0, -30, 2), (0, 0, 1), 8.4, 4),       # driver envelope
        cylinder((0, 0, -19), (0, 0, 1), 4, 5),        # slip-ring axial reservation
    ]


def pitch_carrier() -> TopoDS_Shape:
    plate = block(np.array([0, -7.5, 4.5]), np.array([10, 17, 1]))
    plate = BRepAlgoAPI_Cut(plate, cylinder((0, 0, 3.45), (0, 0, 1), 8.5, 2.1)).Shape()
    for x, y in product((-8.0, 8.0), (-22.5, 7.5)):
        plate = BRepAlgoAPI_Cut(plate, cylinder((x, y, 3.45), (0, 0, 1), 0.85, 2.1)).Shape()
    return plate


def compare_remounts(robot: RobotModel, roots: np.ndarray, axes: np.ndarray, sizes: dict) -> dict:
    """Screen shorter and inboard Yaw placements; the thin servo uses a preliminary box."""
    grid = np.array(list(product(np.arange(0, 360, 15), np.linspace(-1, 1, 17))))
    angles = np.zeros((len(grid), 8))
    moving = []
    for leg, joint in enumerate(robot.active[1::2]):
        angles[:, 2 * leg] = np.deg2rad(grid[:, 0])
        angles[:, 2 * leg + 1] = np.interp(grid[:, 1], [-1, 1], joint.limits)
        link = forward(robot, angles).links[joint.child]
        for center, half in sizes.values():
            moving.append((link.position * 1000 + link.rotation @ center, link.rotation, np.array(half)))
        angles.fill(0)

    def against_moving(fixed: np.ndarray, half: np.ndarray) -> float:
        return min(float(projected_gap(point, frame, size, other, orientation, half).min())
                   for point, frame, size in moving
                   for other, orientation in zip(fixed, axes, strict=True))

    results = {}
    packages = [
        ("cf12", [10, 17, 15.1], 7.5, 8.8),
        ("hl3606_provisional", [6, 11.5, 13.75], 4.0, 13.0),
    ]
    for name, dimensions, tangent, pulley_radius in packages:
        half = np.array(dimensions)
        rows = []
        for distance, plane in product([15, 20, 25, 30], [-30, -24, -18, -12, -6, 0, 4]):
            fixed = roots + axes @ [0, -distance - tangent, plane - half[2]]
            fixed_gap = float(min(projected_gap(fixed[i], axes[i], half, fixed[j], axes[j], half)
                                  for i, j in combinations(range(len(axes)), 2)))
            if fixed_gap < 0:
                continue
            belt = roots + axes @ [0, -distance / 2, plane]
            belt_half = np.array([pulley_radius, distance / 2 + pulley_radius, 2])
            servo_gap = against_moving(fixed, half)
            belt_gap = against_moving(belt, belt_half)
            core = np.linalg.norm(np.maximum(abs(np.einsum("...ji,...j->...i", axes, fixed)) - half, 0), axis=-1)
            rows.append({
                "spacing_mm": distance, "plane_mm": plane, "fixed_motor_pair_gap_mm": fixed_gap,
                "motor_to_moving_gap_mm": servo_gap, "belt_to_moving_gap_mm": belt_gap,
                "nearest_motor_box_to_body_center_mm": float(core.min()),
                "minimum_sampled_box_gap_mm": min(fixed_gap, servo_gap, belt_gap),
            })
        results[name] = {
            "evaluated_placements": 28, "fixed_motor_overlap_rejections": 28 - len(rows),
            "sampled_gap_passes": sum(row["minimum_sampled_box_gap_mm"] >= 0 for row in rows),
            "best_results": sorted(rows, key=lambda row: row["minimum_sampled_box_gap_mm"], reverse=True)[:3],
        }
    return {"samples_per_leg": len(grid), "details": results}


def analyze(servo_step: Path, urdf: Path, layout: Path, output: Path) -> dict:
    servo, servo_mid, servo_half = read_servo(servo_step)
    robot = RobotModel(urdf.read_bytes())
    settings = json.loads(layout.read_text(encoding="utf-8"))
    step_hash = hashlib.sha256(servo_step.read_bytes()).hexdigest()
    if settings["urdf_sha256"] != robot.sha256 or settings["step_sha256"] != step_hash:
        raise ValueError("The shoulder layout uses a different STEP or URDF input")
    neutral = forward(robot, np.zeros(8))
    basis = np.stack([neutral.joints[joint.name].rotation for joint in robot.active[::2]])
    roots_mm = np.stack([neutral.joints[joint.name].position for joint in robot.active[::2]]) * 1000
    fixed_origins = np.array(settings["yaw_servo_origin_mm"])
    fixed_axes = basis @ yaw_rotation(np.deg2rad(settings["yaw_azimuth_deg"]))
    fixed_centers = fixed_origins + fixed_axes @ servo_mid
    belt_half = np.array(settings["belt_envelope_half_extents_mm"])
    belt_centers = roots_mm + fixed_axes @ [0, -settings["yaw_center_distance_mm"] / 2,
                                         settings["belt_plane_offset_mm"]]
    sizes, pieces, fork = build_fork()

    grid = np.array(list(product(np.arange(0, 360, 5), np.linspace(-1, 1, 49))))
    angles = np.zeros((len(grid), 8))
    worst = []
    for leg, pitch_joint in enumerate(robot.active[1::2]):
        angles[:, 2 * leg] = np.deg2rad(grid[:, 0])
        angles[:, 2 * leg + 1] = np.interp(grid[:, 1], [-1, 1], pitch_joint.limits)
        poses = forward(robot, angles)
        link = poses.links[pitch_joint.child]
        for moving_name, (center, half) in sizes.items():
            moving = link.position * 1000 + link.rotation @ center
            for family, centers, extents in (("fixed_servo", fixed_centers, servo_half),
                                              ("belt_envelope", belt_centers, belt_half)):
                gaps = np.stack([
                    projected_gap(moving, link.rotation, np.array(half), centers[other], fixed_axes[other], extents)
                    for other in range(4)
                ])
                other, sample = np.unravel_index(gaps.argmin(), gaps.shape)
                if gaps[other, sample] < 0:
                    worst.append({
                        "leg": leg + 1, "piece": moving_name, "against": family, "against_leg": int(other + 1),
                        "yaw_deg": float(np.rad2deg(angles[sample, 2 * leg])),
                        "pitch_deg": float(np.rad2deg(angles[sample, 2 * leg + 1])),
                        "box_gap_mm": float(gaps[other, sample]),
                    })
        angles.fill(0)

    # Confirm the worst tube/servo candidate per leg with real cylinder and imported STEP solids.
    evidence = []
    fixed_solids = [placed(servo, axis, origin) for axis, origin in zip(fixed_axes, fixed_origins, strict=True)]
    for item in worst:
        if item["piece"] != "tube" or item["against"] != "fixed_servo":
            continue
        leg = item["leg"] - 1
        sample = np.zeros(8)
        sample[2 * leg] = np.deg2rad(item["yaw_deg"])
        pitch_joint = robot.active[2 * leg + 1]
        sample[2 * leg + 1] = np.clip(np.deg2rad(item["pitch_deg"]), *pitch_joint.limits)
        link = forward(robot, sample).links[pitch_joint.child]
        tube = placed(pieces["tube"], link.rotation, link.position * 1000)
        intersection = shared_volume(tube, fixed_solids[item["against_leg"] - 1])
        evidence.append({**item, "step_intersection_mm3": intersection})
        print(f"Leg {leg + 1} tube STEP intersection: {intersection:.2f} mm^3", flush=True)

    output.mkdir(parents=True, exist_ok=True)
    pitch_pivot = neutral.joints[robot.active[1].name]
    pitch_axes = pitch_pivot.rotation @ PITCH_TO_SERVO
    pitch_origin = pitch_pivot.position * 1000 - pitch_axes @ [0, 0, servo_mid[2]]
    # Release-quality assembly still needs the core-side motor mount and upper load-bearing web.
    write_step(output / "leg_1_neutral_obstruction_study.step", [
        fixed_solids[0], placed(servo, pitch_axes, pitch_origin),
        placed(pitch_carrier(), pitch_axes, pitch_origin),
        *[placed(shape, fixed_axes[0], roots_mm[0]) for shape in build_yaw_cassette()],
        placed(fork, pitch_pivot.rotation, pitch_pivot.position * 1000),
        placed(pieces["tube"], pitch_pivot.rotation, pitch_pivot.position * 1000),
    ])

    result = {
        "status": "obstruction_study",
        "urdf_sha256": robot.sha256, "step_sha256": step_hash,
        "remount_screen": compare_remounts(robot, roots_mm, fixed_axes, sizes),
        "axis_samples_per_leg": len(grid),
        "fork_volume_mm3": volume(fork), "lower_tube_volume_mm3": volume(pieces["tube"]),
        "negative_box_gaps": worst, "exact_step_tube_intersections": evidence,
        "omissions": ["Core-side motor mount and upper load-bearing web", "Fasteners and hub fixing",
                      "Actual belts, bearings and slip ring", "Connector and stop geometry",
                      "Full moving leg-to-leg sweeps and two-robot approaching motions"],
    }
    (output / "obstructions.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("servo-step", "urdf", "layout", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    analyze(args.servo_step, args.urdf, args.layout, args.output)


if __name__ == "__main__":
    main()
