"""Build and verify the R9 Pitch torque interfaces and removable axial retention."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import yaw_rotation
from examples.mechanical_chassis import check_neutral
from examples.mechanical_integration import (
    CONTACT_TOL_MM3,
    NYLON,
    STEEL,
    assembly_contacts,
    fixed_mount_sweep,
    inventory_part,
    mass_ledger,
    own_pitch_sweep,
    require_one_solid,
)
from examples.mechanical_packaging import input_reports, load_r7
from examples.mechanical_pitch_support import PART_NAMES, make_parts
from examples.mechanical_single_leg import annulus, block, cylinder, placed, shared_volume, write_step
from examples.mechanical_yaw_bench import check_mesh, extrude, outline
from examples.mechanical_yaw_carrier import combine
from swarmbots.design_analysis.collision import FOLDED_POSE_DEG
from swarmbots.design_analysis.kinematics import forward

TEETH = 18
MODULE = 0.50
BACKLASH = 0.075
GEAR_CENTER = 9.0
GEAR_FACE = (16.10, 19.10)
GEAR_SHOULDER = 19.20
GEAR_AXES = np.array([[0, -1, 0], [0, 0, 1], [-1, 0, 0]])
Y_AXIS = (0, 1, 0)
X_AXIS = (1, 0, 0)
SHAFT_RADIUS = 2.49
FLAT_X = 1.69
NOSE_END = 14.50
GROOVE = (15.50, 16.14)
GROOVE_RADIUS = 1.60
DRIVE_FORK = (22.40, 24.65)
DRIVE_COLLAR_SHOULDER = 22.30
DRIVE_PIN_Y = 23.525
SUPPORT_PIN_Y = -18.275
PIN_LENGTH = 10.0
REPLACED = {"pinion_blank", "driven_blank", "pitch_fork", "pitch_drive_stub_shaft", "pitch_support_stub_shaft"}


def axial_cylinder(radius: float, face: tuple[float, float]) -> TopoDS_Shape:
    low, high = face
    return cylinder((0, low, 0), Y_AXIS, radius, high - low)


def flat_profile(radius: float, flat: float, low: float, high: float, *, opposite: bool = False) -> TopoDS_Shape:
    shape = axial_cylinder(radius, (low, high))
    for sign in ((-1, 1) if opposite else (1,)):
        length = (high - low) / 2 + 0.1
        offset = (flat + radius + 0.10) / 2
        if opposite:
            cut = block(np.array([0., (low + high) / 2, sign * offset]), np.array([radius + 0.1, length, offset - flat]))
        else:
            cut = block(np.array([sign * offset, (low + high) / 2, 0.]), np.array([offset - flat, length, radius + 0.1]))
        shape = combine(shape, cut, cut=True)
    return shape


def cross_pin(radius: float, center_y: float, length: float = PIN_LENGTH, center_x: float = 0.0) -> TopoDS_Shape:
    return cylinder((center_x - length / 2, center_y, 0), X_AXIS, radius, length)


def wire_gear() -> tuple[TopoDS_Shape, TopoDS_Shape, np.ndarray]:
    outline_xy = outline(TEETH, 0.0, BACKLASH, module=MODULE)
    profile = extrude(outline_xy, GEAR_FACE[0], GEAR_FACE[1] - GEAR_FACE[0])
    pinion = placed(profile, GEAR_AXES, np.array([0., 0., GEAR_CENTER]))
    pinion_bore = cylinder((0, GEAR_FACE[0] - 0.01, GEAR_CENTER), Y_AXIS, 2.475, GEAR_FACE[1] - GEAR_FACE[0] + 0.02)
    driven = placed(profile, GEAR_AXES @ yaw_rotation(np.array(np.pi / TEETH)), np.zeros(3))
    shoulder = axial_cylinder(3.10, (GEAR_FACE[1] - 0.02, GEAR_SHOULDER))
    bore = flat_profile(2.515, FLAT_X + 0.04, GEAR_FACE[0] - 0.01, GEAR_SHOULDER + 0.01)
    return combine(pinion, pinion_bore, cut=True), combine(combine(driven, shoulder), bore, cut=True), outline_xy


def gear_retaining_ring() -> TopoDS_Shape:
    # A conservative open retaining-ring envelope uses the catalog outer size and throat.
    ring = annulus((0, GROOVE[0], 0), Y_AXIS, 3.65, GROOVE_RADIUS, 0.60)
    return combine(ring, block(np.array([2.0, 15.80, 0]), np.array([2.1, 0.31, 1.35])), cut=True)


def torque_parts(fork: TopoDS_Shape) -> dict[str, TopoDS_Shape]:
    drive_key = flat_profile(SHAFT_RADIUS, FLAT_X, NOSE_END, GEAR_SHOULDER)
    journal = axial_cylinder(SHAFT_RADIUS, (GEAR_SHOULDER, DRIVE_FORK[1]))
    groove = annulus((0, GROOVE[0], 0), Y_AXIS, SHAFT_RADIUS + 0.05, GROOVE_RADIUS, GROOVE[1] - GROOVE[0])
    drive_shaft = combine(combine(drive_key, journal), groove, cut=True)
    drive_shaft = combine(drive_shaft, cross_pin(0.76, DRIVE_PIN_Y, 12), cut=True)

    sleeve = flat_profile(4.15, 3.30, *DRIVE_FORK, opposite=True)
    sleeve = combine(sleeve, axial_cylinder(3.10, (DRIVE_COLLAR_SHOULDER, DRIVE_FORK[0] + 0.02)))
    sleeve = combine(sleeve, axial_cylinder(2.515, (DRIVE_COLLAR_SHOULDER - 0.01, DRIVE_FORK[1] + 0.01)), cut=True)
    sleeve = combine(sleeve, cross_pin(0.75, DRIVE_PIN_Y, 12), cut=True)
    fork = combine(fork, flat_profile(4.20, 3.35, DRIVE_FORK[0] - 0.005, DRIVE_FORK[1] + 0.01, opposite=True), cut=True)
    fork = combine(fork, cross_pin(0.84, DRIVE_PIN_Y, 26), cut=True)
    fork = combine(fork, cross_pin(0.56, SUPPORT_PIN_Y, 12), cut=True)
    support_shaft = combine(axial_cylinder(SHAFT_RADIUS, (-19.10, -15.15)), cross_pin(0.50, SUPPORT_PIN_Y, 12), cut=True)

    return {"pitch_fork": fork, "pitch_drive_stub_shaft": drive_shaft, "pitch_support_stub_shaft": support_shaft,
            "pitch_drive_key_sleeve": sleeve, "pitch_drive_cross_pin": cross_pin(0.75, DRIVE_PIN_Y),
            "pitch_support_cross_pin": cross_pin(0.50, SUPPORT_PIN_Y), "pitch_gear_retaining_ring": gear_retaining_ring()}


def lateral_cylinder_envelope(radius: float, y_face: tuple[float, float], offset_x: float) -> TopoDS_Shape:
    low, high = y_face
    end = cylinder((offset_x, low, 0), Y_AXIS, radius, high - low)
    middle = block(np.array([offset_x / 2, (low + high) / 2, 0.]), np.array([abs(offset_x / 2), (high - low) / 2, radius]))
    return combine(combine(axial_cylinder(radius, y_face), middle), end)


def assembly_paths(parts: dict[str, TopoDS_Shape]) -> dict:
    def check(shape: TopoDS_Shape, names: tuple[str, ...]) -> dict:
        volumes = {name: shared_volume(shape, parts[name]) for name in names}
        return {"body_intersection_mm3": volumes, "passes": all(value <= CONTACT_TOL_MM3 for value in volumes.values())}

    body = ("pitch_servo", "pitch_yoke", "pitch_fork", "support_bearing", "drive_bearing")
    insertion_offset = 10.5
    stem_path = combine(flat_profile(SHAFT_RADIUS, FLAT_X, NOSE_END, GEAR_SHOULDER + insertion_offset),
                        axial_cylinder(SHAFT_RADIUS, (GEAR_SHOULDER, DRIVE_FORK[1] + insertion_offset)))
    sleeve_path = combine(flat_profile(4.15, 3.30, DRIVE_FORK[0], DRIVE_FORK[1] + 5, opposite=True),
                          axial_cylinder(3.10, (DRIVE_COLLAR_SHOULDER, DRIVE_FORK[0] + 0.03)))
    sleeve_path = combine(sleeve_path, axial_cylinder(2.515, (DRIVE_COLLAR_SHOULDER - 0.01, DRIVE_FORK[1] + 5.01)), cut=True)
    clip_path = lateral_cylinder_envelope(3.65, (GROOVE[0], GROOVE[0] + 0.60), -16)
    report = {
        "gear_slide_before_servo_pinion": check(lateral_cylinder_envelope(5.0, (GEAR_FACE[0], GEAR_SHOULDER), 16), body),
        "keyed_drive_shaft_axial_insert": check(stem_path, body + ("driven_blank",)),
        "drive_sleeve_axial_insert": check(sleeve_path, body + ("pitch_drive_stub_shaft",)),
        "ring_side_insert_except_intended_groove": check(clip_path, body + ("pinion_blank", "driven_blank")),
        "passive_shaft_axial_insert": check(axial_cylinder(SHAFT_RADIUS, (-27.10, -15.15)), body),
    }
    for label, pin_radius, y in (("drive", 0.75, DRIVE_PIN_Y), ("support", 0.50, SUPPORT_PIN_Y)):
        components = body + (f"pitch_{label}_stub_shaft",)
        if label == "drive":
            components += ("pitch_drive_key_sleeve",)
        corridor = check(cross_pin(pin_radius, y, 44), components)
        installed = check(cross_pin(pin_radius, y), components)
        report[f"{label}_cross_pin_two_side_corridor"] = {**corridor, "installed": installed,
                                                        "passes": corridor["passes"] and installed["passes"]}
    return report


def thrust_limits(parts: dict[str, TopoDS_Shape]) -> list[dict]:
    stationary = ("pitch_servo", "pitch_yoke", "drive_bearing", "support_bearing")
    moving = ("pitch_drive_stub_shaft", "pitch_support_stub_shaft", "pitch_gear_retaining_ring",
              "pitch_drive_key_sleeve", "driven_blank", "pitch_fork")
    rows = []
    for offset in (-0.08, -0.05, 0.0, 0.05, 0.08):
        hits = []
        for name in moving:
            shifted = placed(parts[name], np.eye(3), np.array([0., offset, 0.]))
            for obstacle in stationary:
                overlap = shared_volume(shifted, parts[obstacle])
                if overlap > CONTACT_TOL_MM3:
                    hits.append({"moving": name, "fixed": obstacle, "intersection_mm3": overlap})
        rows.append({"axial_shift_mm": offset, "intersections": hits})
    return rows


def connection_load_screen() -> dict:
    torque_nmm = 350.0
    crosspin_radius_mm = 0.75
    crosspin_force_arm_mm = 2.0
    half_flat_width_mm = np.sqrt(SHAFT_RADIUS**2 - FLAT_X**2)
    d_flat_engagement_mm = GEAR_SHOULDER - GROOVE[1]
    return {"torque_nm": torque_nmm / 1000, "drive_pin_force_arm_mm_assumed": crosspin_force_arm_mm,
            "drive_dowel_double_shear_mpa": float(torque_nmm / (crosspin_force_arm_mm * 2 * np.pi * crosspin_radius_mm**2)),
            "drive_flat_engagement_mm": d_flat_engagement_mm,
            "drive_flat_half_face_nominal_pressure_mpa": float(torque_nmm / (0.5 * half_flat_width_mm**2 * d_flat_engagement_mm)),
            "scope": "Nominal stresses use a simple load split. Verify pin bending, fits, contact edges and cycling on the prototype."}


def analyze(urdf: Path, r3_report: Path, r7_report: Path, r8_report: Path, motor_step: Path, pitch_step: Path,
            output: Path, local_only: bool = False) -> None:
    robot, r3, r7 = input_reports(urdf, r3_report, r7_report, motor_step, pitch_step)
    baseline = json.loads(r8_report.read_text(encoding="utf-8"))
    if baseline["r7_report_sha256"] != hashlib.sha256(r7_report.read_bytes()).hexdigest():
        raise ValueError("The R8 bearing study must use the same R7 mounting geometry")
    initial, chassis = load_r7(robot, r3, r7, motor_step, pitch_step)
    r8, pitch_bearing_reserve = make_parts(robot, initial, pitch_step)
    previous = [part for part in initial if part.name not in PART_NAMES] + r8
    old_fork = next(part.shape for part in r8 if part.name == "pitch_fork")
    shapes = torque_parts(old_fork)
    pinion, driven, tooth_outline = wire_gear()
    shapes.update({"pinion_blank": pinion, "driven_blank": driven})
    for name, shape in shapes.items():
        require_one_solid(shape, name)
    context = {part.name: part.shape for part in previous if part.leg == 1}
    paths = assembly_paths(context | shapes)

    modifications = []
    for leg, pitch in enumerate(robot.active[1::2], 1):
        for name, shape in shapes.items():
            frame = pitch.name if name == "pinion_blank" else pitch.child
            modifications.append(inventory_part(name, leg, frame, shape, density=NYLON if name == "pitch_fork" else STEEL))
    drives = [part for part in previous if part.name not in REPLACED] + modifications
    zero = np.zeros(8)
    neutral = forward(robot, zero)
    output.mkdir(parents=True, exist_ok=True)
    write_step(output / "r9_pitch_module.step", [*shapes.values(), *(context[name] for name in (
        "pitch_yoke", "pitch_servo", "drive_bearing", "support_bearing",
    ))])
    for name, shape in shapes.items():
        write_step(output / f"r9_{name}.step", [shape])
    r8_mass = baseline["mass"]
    old, new = mass_ledger(robot, previous, zero), mass_ledger(robot, drives, zero)
    delta = new["subtotal_g"] - old["subtotal_g"]
    total = r8_mass["known_r8_subtotal_g"] + delta
    center = (r8_mass["known_r8_subtotal_g"] * np.asarray(r8_mass["known_subtotal_com_mm"])
              + new["subtotal_g"] * np.asarray(new["subtotal_com_mm"])
              - old["subtotal_g"] * np.asarray(old["subtotal_com_mm"])) / total
    report = {
        "r8_report_sha256": hashlib.sha256(r8_report.read_bytes()).hexdigest(),
        "mesh": check_mesh(tooth_outline, tooth_outline, GEAR_CENTER, teeth=(TEETH, TEETH)),
        "assembly_paths": paths,
        "nominal_axial_thrust_limits": thrust_limits(context | shapes),
        "connection_load_screen": connection_load_screen(),
        "known_mass": {"r9_delta_g": delta, "subtotal_g": total,
                       "subtotal_com_mm": center.tolist(),
                       "after_bearing_reserves_g": total + pitch_bearing_reserve + 9.04,
                       "left_to_300_g_after_bearing_reserves": 300 - total - pitch_bearing_reserve - 9.04},
        "neutral": assembly_contacts(drives, neutral),
        "own_pitch": own_pitch_sweep(robot, drives),
        "historical_fold_cross_leg": assembly_contacts(drives, forward(robot, np.deg2rad(FOLDED_POSE_DEG)), cross_leg_only=True),
    }
    if not local_only:
        fixed = [part for part in drives if part.frame in {joint.name for joint in robot.active[::2]}] + chassis
        report["chassis_neutral"] = check_neutral(chassis, modifications, neutral)
        report["changed_parts_against_fixed"] = fixed_mount_sweep(robot, modifications, fixed_parts=fixed)
    (output / "r9_pitch_retention.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "r8-report", "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--local-only", action="store_true", help="Omit the fixed chassis motion overlay")
    args = parser.parse_args()
    analyze(args.urdf, args.r3_report, args.r7_report, args.r8_report, args.motor_step, args.pitch_step, args.output, args.local_only)


if __name__ == "__main__":
    main()
