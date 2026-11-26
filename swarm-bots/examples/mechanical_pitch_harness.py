"""Screen a CF12-6 rotor-side cable and qualify the MMC118 bench supply."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe
from OCP.GC import GC_MakeArcOfCircle
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_Ax2, gp_Circ, gp_Dir, gp_Pnt

from examples.mechanical_cad_screen import yaw_rotation
from examples.mechanical_dual_axis_bench import leg_yaw_parts, load_archives, pose_pitch
from examples.mechanical_integration import frame_at, require_one_solid
from examples.mechanical_packaging import input_reports, load_r7
from examples.mechanical_single_leg import block, placed, write_step
from examples.mechanical_yaw_retention import archived_pitch_groups, bounding_check, indexed_shapes
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.pitch_supply import RING_NETS, S08_ADDITIONAL_NETS, wire_screen

PLUG_FACE_Y_MM = -9.17
PLUG_CENTER_X_MM = 6.90
PLUG_CENTER_Z_MM = 38.35
PLUG_BODY_SIZE_MM = (2.0, 4.0, 6.1)
PIGTAIL_ALLOWANCE_G = 0.65


def cable_path(points: np.ndarray, bend_mm: float, jacket_radius_mm: float) -> tuple[TopoDS_Shape, float]:
    """Sweep a round cable around right-angle fillets along a clamped route."""
    displacements = np.diff(points, axis=0)
    lengths = np.linalg.norm(displacements, axis=1)
    directions = displacements / lengths[:, None]
    trim = bend_mm * np.ones(len(points))
    trim[[0, -1]] = 0.0
    if np.any(lengths <= trim[:-1] + trim[1:]):
        raise ValueError("The cable has insufficient length for its specified bends")
    if not np.allclose((directions[:-1] * directions[1:]).sum(axis=1), 0):
        raise ValueError("Each cable corner needs two perpendicular segments")

    wire = BRepBuilderAPI_MakeWire()
    cursor = points[0]
    offset = bend_mm * (1 - np.sqrt(0.5))
    for i, corner in enumerate(points[1:-1]):
        incoming, outgoing = directions[i:i+2]
        start = corner - bend_mm * incoming
        end = corner + bend_mm * outgoing
        midpoint = start + (bend_mm - offset) * incoming + offset * outgoing
        wire.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(*cursor), gp_Pnt(*start)).Edge())
        curve = GC_MakeArcOfCircle(gp_Pnt(*start), gp_Pnt(*midpoint), gp_Pnt(*end)).Value()
        wire.Add(BRepBuilderAPI_MakeEdge(curve).Edge())
        cursor = end
    wire.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(*cursor), gp_Pnt(*points[-1])).Edge())
    circle = gp_Circ(gp_Ax2(gp_Pnt(*points[0]), gp_Dir(*directions[0])), jacket_radius_mm)
    cross_section = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(circle).Edge()).Wire()).Face()
    sweep = BRepOffsetAPI_MakePipe(wire.Wire(), cross_section)
    if not sweep.IsDone():
        raise RuntimeError("Could not generate the Pitch cable envelope")
    length_mm = lengths.sum() - (len(points) - 2) * bend_mm * (2 - np.pi / 2)
    return sweep.Shape(), float(length_mm)


def end_geometry(x_mm: float) -> tuple[dict[str, TopoDS_Shape], np.ndarray, float]:
    plug_x, plug_y, plug_z = PLUG_BODY_SIZE_MM
    center = np.array([PLUG_CENTER_X_MM, PLUG_FACE_Y_MM - plug_y / 2, PLUG_CENTER_Z_MM])
    plug = block(center, np.array([plug_x, plug_y, plug_z]) / 2)
    y = -11.95
    points = np.array([[6.80, 0., 18.60], [x_mm, 0., 18.60], [x_mm, y, 18.60],
                       [x_mm, y, PLUG_CENTER_Z_MM], [PLUG_CENTER_X_MM + plug_x / 2, y, PLUG_CENTER_Z_MM]])
    cable, length = cable_path(points, 2.5, 1.10)
    return {"plug_external_envelope": plug, "pigtail_envelope": cable}, points, length


def envelope_intersections(parts: dict, obstacles: list) -> dict:
    return {name: hits for name, shape in parts.items() if (hits := bounding_check(shape, obstacles))}


def pitch_route(pitch_step: Path, r10: Path, r11: Path, r13: dict) -> tuple[dict, list, list, dict]:
    exit_geometry = r13["rotor_route"]
    if (exit_geometry["clock_deg"], exit_geometry["arc_start_z_mm"]) != (0., 15.):
        raise ValueError("The Pitch pigtail starts at the checked R13 rotor wire endpoint")
    upper, lower = archived_pitch_groups(pitch_step, r10, r11)
    fixed = indexed_shapes({name: pose_pitch(shape, 0) for name, shape in upper})
    sweep = [(float(angle), indexed_shapes({name: pose_pitch(shape, angle) for name, shape in lower}))
             for angle in np.linspace(-120., 120., 97)]
    for outside_x in (13.0, 14.0, 15.0, 16.0):
        parts, points, length = end_geometry(outside_x)
        if envelope_intersections(parts, fixed):
            continue
        if any(envelope_intersections(parts, obstacles) for _, obstacles in sweep):
            continue
        break
    else:
        raise ValueError("No right-angle pigtail layout cleared the Pitch assembly")
    for name, shape in parts.items():
        require_one_solid(shape, name)

    plug = parts["plug_external_envelope"]
    service_clear = []
    for angle, obstacles in sweep:
        if angle % 15:
            continue
        if all(not bounding_check(placed(plug, np.eye(3), np.array([0., -offset, 0.])), fixed + obstacles)
               for offset in np.linspace(0, 8, 17)):
            service_clear.append(angle)
    report = {
        "plug_external_dimensions_mm": PLUG_BODY_SIZE_MM, "plug_face_y_mm": PLUG_FACE_Y_MM,
        "plug_shell_and_latch": "provisional_external_envelope_only",
        "pigtail_centerline_vertices_mm": points.tolist(), "pigtail_centerline_length_mm": length,
        "pigtail_bend_radius_mm": 2.5, "pigtail_envelope_diameter_mm": 2.2,
        "same_leg_pitch_samples": len(sweep), "same_leg_pitch_observed_intersections": [],
        "unplug_envelope_distance_mm": 8, "unplug_envelope_samples": 17, "clear_unplug_pitch_angles_deg": service_clear,
    }
    return parts, upper, lower, report


def write_current_sheet(output: Path) -> None:
    load_amps = (0.30, 0.90, 1.50)
    conditions = ("stopped", "forward", "reverse")
    rows = [{"case_id": f"s06_{condition}_{round(100 * amps):03d}", "load_a": amps, "yaw": condition}
            for amps in load_amps for condition in conditions]
    measured = ["actual_load_a", "supply_v", "plug_min_v", "plug_max_v", "ground_rise_v",
                "r1_peak_a", "r2_peak_a", "r4_peak_a", "r5_peak_a", "capsule_max_c", "ambient_c",
                "duration_s", "frames_sent", "frames_received", "checksum_errors", "notes"]
    with (output / "r15_s06_measurements.csv").open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=["case_id", "load_a", "yaw", *measured])
        writer.writeheader()
        writer.writerows(rows)


def analyze(args: argparse.Namespace) -> None:
    robot, r3, r7 = input_reports(args.urdf, args.r3_report, args.r7_report, args.motor_step, args.pitch_step)
    _, r12, r13 = load_archives(args.r11_dir, args.r12_dir, args.r13_dir)
    parts, upper, lower, geometry = pitch_route(args.pitch_step, args.r10_dir, args.r11_dir, r13)
    print("Pitch pigtail cleared its local sweep", flush=True)
    baseline, chassis = load_r7(robot, r3, r7, args.motor_step, args.pitch_step)
    first_yaw = robot.active[0]
    yaw_local, _ = leg_yaw_parts(
        {p.name: p.shape for p in baseline if p.leg == 1 and p.frame in {first_yaw.name, first_yaw.child}},
        args.r11_dir, args.r12_dir, args.r13_dir, r12, r13,
    )
    cable_to_rotor = envelope_intersections(
        parts, indexed_shapes(yaw_local),
    )
    if cable_to_rotor:
        raise ValueError(f"Harness clashes with the R14 Yaw assembly: {cable_to_rotor}")
    neutral = forward(robot, np.zeros(8))
    fixed = {}
    for part in baseline + chassis:
        if part.leg and part.frame != robot.active[2 * (part.leg - 1)].name:
            continue
        pose = frame_at(neutral, part.frame)
        fixed[f"{part.leg}_{part.name}"] = placed(part.shape, pose.rotation, pose.position * 1000)
    static_obstacles = indexed_shapes(fixed)
    neutral_harnesses = {}
    for leg, joint in enumerate(robot.active[::2], 1):
        frame = frame_at(neutral, joint.name)
        for angle in np.arange(0, 360, 5):
            rotation = frame.rotation @ yaw_rotation(np.deg2rad(angle))
            moved = {name: placed(shape, rotation, frame.position * 1000) for name, shape in parts.items()}
            if hits := envelope_intersections(moved, static_obstacles):
                raise ValueError(f"Leg {leg} pigtail at Yaw {angle} clashes with R7 fixed stock: {hits}")
            if angle == 0:
                neutral_harnesses.update({f"{leg}_{name}": shape for name, shape in moved.items()})
    geometry["yaw_samples_per_leg_vs_r7_fixed_parts"] = 72
    geometry["yaw_vs_r7_fixed_intersections"] = []
    geometry["rotor_parts_at_zero_observed_intersections"] = cable_to_rotor
    geometry["rotor_exit_center_mm"] = [6.8, 0., 18.6]
    geometry["pitch_step_sha256"] = hashlib.sha256(args.pitch_step.read_bytes()).hexdigest()
    geometry["r13_report_sha256"] = hashlib.sha256((args.r13_dir / "r13_slip_ring_mount.json").read_bytes()).hexdigest()
    geometry["single_leg_mass_allowance_g"] = PIGTAIL_ALLOWANCE_G
    added = 4 * PIGTAIL_ALLOWANCE_G
    geometry["mass_g"] = {name: r13["mass"][name] + added for name in (
        "after_reserves_g", "with_aluminum_cradles_after_reserves_g",
    )}
    output = args.output
    output.mkdir(parents=True, exist_ok=True)
    for name, shape in parts.items():
        write_step(output / f"r15_{name}.step", [shape])
    write_step(output / "r15_four_pigtail_placements.step", list(neutral_harnesses.values()))
    write_step(output / "r15_single_leg_harness_neutral.step",
               [*yaw_local.values(), *(pose_pitch(shape, 0) for _, shape in upper + lower), *parts.values()])
    (output / "r15_harness_geometry.json").write_text(json.dumps(geometry, indent=2) + "\n", encoding="utf-8")
    report = wire_screen(args.pigtail_length_mm)
    report["s06_ring_assignment"] = RING_NETS
    report["s08_ring_assignment"] = (*RING_NETS, *S08_ADDITIONAL_NETS)
    report["physical_measurements"] = "pending"
    (output / "r15_pitch_supply.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    write_current_sheet(output)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pigtail-length-mm", type=float, default=60.0, help="Wire-only voltage model cut length")
    for name in ("urdf", "r3-report", "r7-report", "r10-dir", "r11-dir", "r12-dir", "r13-dir",
                 "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    analyze(parser.parse_args())


if __name__ == "__main__":
    main()
