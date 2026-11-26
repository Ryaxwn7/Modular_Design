"""Check a lighter Yaw spindle and relieved steel Pitch pinion against R10 CAD."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Shape
from shapely.geometry import Point, box

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_integration import (
    ALUMINUM,
    CONTACT_TOL_MM3,
    STEEL,
    frame_at,
    require_one_solid,
)
from examples.mechanical_packaging import input_reports, load_r7
from examples.mechanical_pitch_interfaces import HORN_FACE, HORN_PLATE_END, PILOT_Z, PIN_RADIUS, PIN_X
from examples.mechanical_single_leg import annulus, block, cylinder, placed, shared_volume, volume, write_step
from examples.mechanical_yaw_carrier import combine, shape_metrics
from swarmbots.design_analysis.collision import FOLDED_POSE_DEG
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel

AL_7075 = 0.00280
AXIS_Z = (0, 0, 1)
AXIS_X = (1, 0, 0)
SPINDLE_OUTER_RADIUS = 4.00
BORE_RADIUS = 2.50
TIP_RADIUS = 3.99
TIP_FLAT = 3.60
SEAT_FLAT = 3.61
SEAT_SPAN = (-10.0, -3.5)
PIN_Y = 3.90
PIN_Z = -6.75
RETAINING_PIN_RADIUS = 0.50
NOTCH_RADIUS = 0.55
PIN_LENGTH = 8.0
GEAR_WEB_HALF_WIDTH = 1.55
GEAR_WEB_RADIUS = 3.48


def pitch_pinion_relief(gear: TopoDS_Shape) -> TopoDS_Shape:
    flange = annulus((0, HORN_FACE - 0.02, PILOT_Z), (0, 1, 0), 5.40, GEAR_WEB_RADIUS,
                     HORN_PLATE_END - HORN_FACE + 0.02)
    # Retain both dowel bosses and the central column. The two side pockets stop before the neck and teeth.
    web = block(np.array([0., (HORN_FACE + HORN_PLATE_END) / 2, PILOT_Z]), np.array([5.5, 1., GEAR_WEB_HALF_WIDTH]))
    return combine(gear, combine(flange, web, cut=True), cut=True)


def double_flat(outer: float, flat: float, low: float, high: float) -> TopoDS_Shape:
    profile = cylinder((0, 0, low), AXIS_Z, outer, high - low)
    width = (outer - flat + 0.1) / 2
    for sign in (-1, 1):
        cutter = block(np.array([sign * (flat + width), 0., (low + high) / 2]),
                       np.array([width, outer + 0.1, (high - low) / 2 + 0.1]))
        profile = combine(profile, cutter, cut=True)
    return profile


def cross_pin(radius: float, z: float = PIN_Z, length: float = PIN_LENGTH) -> TopoDS_Shape:
    return cylinder((-length / 2, PIN_Y, z), AXIS_X, radius, length)


def yaw_yoke_connection(spindle: TopoDS_Shape, yoke: TopoDS_Shape,
                        pitch_offset_mm: float) -> tuple[TopoDS_Shape, TopoDS_Shape, TopoDS_Shape]:
    tip_low, tip_high = np.asarray(SEAT_SPAN) + pitch_offset_mm
    round_tip = cylinder((0, 0, tip_low - 0.02), AXIS_Z, SPINDLE_OUTER_RADIUS + 0.05, tip_high - tip_low + 0.04)
    tip = double_flat(TIP_RADIUS, TIP_FLAT, tip_low - 0.03, tip_high + 0.03)
    spindle = combine(spindle, combine(round_tip, tip, cut=True), cut=True)
    spindle = combine(spindle, cross_pin(NOTCH_RADIUS, PIN_Z + pitch_offset_mm, 14.), cut=True)

    low, high = SEAT_SPAN
    # Restore stock around the old circular bore, then machine the smaller keyed opening.
    socket_stock = annulus((0, 0, low), AXIS_Z, 4.10, BORE_RADIUS, high - low)
    yoke = combine(yoke, socket_stock)
    yoke = combine(yoke, double_flat(4.01, SEAT_FLAT, low - 0.01, high + 0.01), cut=True)
    yoke = combine(yoke, cross_pin(RETAINING_PIN_RADIUS, length=14.), cut=True)
    return spindle, yoke, cross_pin(RETAINING_PIN_RADIUS)


def gap_mm(first: TopoDS_Shape, second: TopoDS_Shape) -> float:
    distance = BRepExtrema_DistShapeShape(first, second)
    if not distance.IsDone():
        raise RuntimeError("Unable to compute minimum CAD clearance")
    return float(distance.Value())


def connection_checks(old_spindle: TopoDS_Shape, old_yoke: TopoDS_Shape, spindle: TopoDS_Shape,
                      yoke: TopoDS_Shape, pin: TopoDS_Shape, pitch_offset_mm: float) -> dict:
    offset = np.array([0., 0., pitch_offset_mm])
    old_stem = placed(old_spindle, np.eye(3), -offset)
    stem = placed(spindle, np.eye(3), -offset)
    original_envelope = combine(old_stem, old_yoke)
    lumen = cylinder((0, 0, SEAT_SPAN[0] - 0.03), AXIS_Z, BORE_RADIUS, SEAT_SPAN[1] - SEAT_SPAN[0] + 0.06)
    # Ignore the released lower end of the stock spindle in the inboard vertical approach.
    approach = double_flat(TIP_RADIUS, TIP_FLAT, SEAT_SPAN[0] - 8., SEAT_SPAN[1])
    pin_path = cross_pin(RETAINING_PIN_RADIUS, length=28.)
    axial_stops = []
    for shift in (-0.10, -0.05, 0., 0.05, 0.10):
        shifted = placed(stem, np.eye(3), np.array([0., 0., shift]))
        axial_stops.append({"shift_mm": shift, "pin_overlap_mm3": shared_volume(shifted, pin)})

    return {"added_outside_r10_envelope_mm3": {name: volume(combine(shape, original_envelope, cut=True))
                                               for name, shape in (("spindle", stem), ("yoke", yoke), ("pin", pin))},
            "installed_overlap_mm3": {"shaft_yoke": shared_volume(stem, yoke), "pin_yoke": shared_volume(pin, yoke),
                                      "pin_shaft": shared_volume(pin, stem)},
            "wire_lumen_overlap_mm3": {"spindle": shared_volume(stem, lumen), "yoke": shared_volume(yoke, lumen),
                                       "pin": shared_volume(pin, lumen)},
            "wire_bore_min_pin_clearance_mm": gap_mm(lumen, pin),
            "axial_insertion_envelope_overlap_mm3": shared_volume(approach, yoke),
            "pin_tool_corridor_overlap_mm3": {"spindle": shared_volume(pin_path, stem), "yoke": shared_volume(pin_path, yoke)},
            "axial_retaining_stops": axial_stops}


def beam_prediction(elastic_modulus_mpa: float, mesh_force_n: float) -> dict:
    # Simply supported bearing centers; point loads and tip couple in one bending plane.
    inner, outer, mesh, tip = -7.5, 3.5, -2., 17.1
    lateral_force, applied_bend = 10.0, 350.0
    upper_reaction = (mesh_force_n * (mesh - inner) + lateral_force * (tip - inner) + applied_bend) / (outer - inner)
    lower_reaction = mesh_force_n + lateral_force - upper_reaction
    radius = SPINDLE_OUTER_RADIUS
    second_moment = np.pi * (radius**4 - BORE_RADIUS**4) / 4
    elastic_stiffness = elastic_modulus_mpa * second_moment

    def integrated_bending(z: float) -> float:
        return sum(force * max(0., z - load_z)**3 / 6 for load_z, force in
                   ((inner, lower_reaction), (mesh, -mesh_force_n), (outer, upper_reaction)))

    integration_slope = -integrated_bending(outer) / (outer - inner)

    def deflection(z: float) -> float:
        return (integrated_bending(z) + integration_slope * (z - inner)) / elastic_stiffness

    return {"elastic_modulus_mpa": elastic_modulus_mpa, "signed_mesh_force_n": mesh_force_n,
            "signed_reactions_n": [float(lower_reaction), float(upper_reaction)],
            "gear_plane_deflection_mm": float(deflection(mesh)), "tip_deflection_mm": float(deflection(tip)),
            "nominal_upper_bearing_bend_mpa": float((applied_bend + lateral_force * (tip - outer)) * radius / second_moment)}


def loads() -> dict:
    section = Point(0, 0).buffer(TIP_RADIUS, quad_segs=256).difference(Point(0, 0).buffer(BORE_RADIUS, quad_segs=256))
    keyed = section.intersection(box(-TIP_FLAT, -TIP_RADIUS, TIP_FLAT, TIP_RADIUS))
    notched = keyed.intersection(box(-TIP_FLAT, -TIP_RADIUS, TIP_FLAT, PIN_Y - NOTCH_RADIUS))
    torque = 350.0
    flat_half_width = np.sqrt(TIP_RADIUS**2 - TIP_FLAT**2)
    flat_length = SEAT_SPAN[1] - SEAT_SPAN[0]
    angular_free_play_deg = 2 * np.rad2deg(np.arccos(TIP_FLAT / TIP_RADIUS) - np.arccos(SEAT_FLAT / TIP_RADIUS))
    pitch_dowel_force = torque / (2 * PIN_X)
    web_ligament = GEAR_WEB_HALF_WIDTH - PIN_RADIUS
    tooth_force = torque / 14 / np.cos(np.deg2rad(20))
    shear_modulus_mpa = 71000. / (2 * (1 + 0.33))
    polar_area_moment = np.pi * (SPINDLE_OUTER_RADIUS**4 - BORE_RADIUS**4) / 2
    pin_diameter = 2 * RETAINING_PIN_RADIUS
    pin_unsupported_span = 2 * np.sqrt(4.01**2 - (PIN_Y - RETAINING_PIN_RADIUS)**2)
    axial_screen_n = 20.
    return {"yaw_7075_material": {"elastic_modulus_mpa": 71000., "density_g_cm3": 2.80, "typical_yield_mpa": 503.},
            "yaw_balance_assumptions": {"tip_lateral_n": 10., "tip_bending_nmm": 350., "shaft_torque_nmm": torque},
            "yaw_beam": [beam_prediction(m, sign * tooth_force) for m in (200000., 71000.) for sign in (-1, 1)],
            "yaw_nominal_key_pressure_mpa_two_faces": float(torque / (flat_length * flat_half_width**2)),
            "yaw_ideal_key_peak_to_peak_play_deg": float(angular_free_play_deg),
            "yaw_nominal_tube_twist_deg_at_20_mm": float(np.rad2deg(torque * 20 / (shear_modulus_mpa * polar_area_moment))),
            "yaw_axial_pin_screen": {"load_n": axial_screen_n, "assumed_clear_span_mm": float(pin_unsupported_span),
                                     "pin_center_point_load_nominal_bending_mpa": float(
                                         axial_screen_n * pin_unsupported_span / 4 / (np.pi * pin_diameter**3 / 32))},
            "yaw_shaft_section_mm2": {"round_tip": section.area, "keyed": keyed.area, "at_notch": notched.area},
            "wire_lumen_to_notch_wall_mm": PIN_Y - NOTCH_RADIUS - BORE_RADIUS,
            "pitch_dowel_ligament_mm": web_ligament,
            "pitch_dowel_shear_out_mpa_two_pins": pitch_dowel_force / (2 * web_ligament * (HORN_PLATE_END - HORN_FACE)),
            "pitch_dowel_shear_out_mpa_one_pin": 2 * pitch_dowel_force / (2 * web_ligament * (HORN_PLATE_END - HORN_FACE)),
            "scope": "Nominal beam and key screens. Fits, local stress concentrations, fatigue and gear wear require prototype checks."}


def mass_update(robot: RobotModel, baseline: dict, parts: list[tuple[str, str, TopoDS_Shape, float, TopoDS_Shape | None, float]]) -> dict:
    neutral = forward(robot, np.zeros(len(robot.active)))
    folded = forward(robot, np.deg2rad(FOLDED_POSE_DEG))
    delta_g = 0.
    delta_neutral = np.zeros(3)
    delta_folded = np.zeros(3)
    rows = []
    for name, level, changed, density, old, old_density in parts:
        mass, center = shape_metrics(changed, density)
        old_mass, old_center = shape_metrics(old, old_density) if old is not None else (0., [0., 0., 0.])
        change = mass - old_mass
        local_moment = mass * np.asarray(center) - old_mass * np.asarray(old_center)
        for yaw, pitch in zip(robot.active[::2], robot.active[1::2], strict=True):
            frame = yaw.child if level == "yaw" else pitch.name
            for state, moment in ((neutral, delta_neutral), (folded, delta_folded)):
                pose = frame_at(state, frame)
                moment += pose.rotation @ local_moment + change * pose.position * 1000
            delta_g += change
        rows.append({"part": name, "before_g_per_leg": old_mass, "after_g_per_leg": mass,
                     "local_center_mm": center, "frame": level})
    subtotal = baseline["subtotal_g"] + delta_g
    center = (baseline["subtotal_g"] * np.asarray(baseline["subtotal_com_mm"]) + delta_neutral) / subtotal
    total = baseline["after_bearing_reserves_g"] + delta_g
    return {"part_changes": rows, "delta_g": delta_g, "subtotal_g": subtotal, "known_neutral_com_mm": center.tolist(),
            "folded_delta_mass_moment_g_mm": delta_folded.tolist(), "after_bearing_reserves_g": total,
            "left_to_300_g": 300 - total}


def replace_pitch_solids(r10_dir: Path, replacements: list[tuple[TopoDS_Shape, TopoDS_Shape]]) -> list[TopoDS_Shape]:
    source = read_servo(r10_dir / "r10_pitch_module.step")[0]
    explorer = TopExp_Explorer(source, TopAbs_SOLID)
    signatures = [volume(old) for old, _ in replacements]
    matches = [0] * len(replacements)
    shapes = []
    while explorer.More():
        shape = explorer.Current()
        size = volume(shape)
        for index, ((_, replacement), signature) in enumerate(zip(replacements, signatures, strict=True)):
            if np.isclose(size, signature, atol=1e-5, rtol=0):
                shapes.append(replacement)
                matches[index] += 1
                break
        else:
            shapes.append(shape)
        explorer.Next()
    if matches != [1] * len(replacements):
        raise ValueError("R10 assembly does not contain the expected pinion and yoke exactly once")
    return shapes


def analyze(urdf: Path, r3_report: Path, r7_report: Path, r10_dir: Path, motor_step: Path,
            pitch_step: Path, output: Path) -> None:
    robot, r3, r7 = input_reports(urdf, r3_report, r7_report, motor_step, pitch_step)
    r10_report = r10_dir / "r10_pitch_interfaces.json"
    r10 = json.loads(r10_report.read_text(encoding="utf-8"))
    if (r10["neutral"]["intersections"] or r10["historical_fold"]["intersections"] or r10["own_pitch"]["intersections"]
            or r10["chassis_neutral"] or any(x["positive_intersection_samples"] for x in r10["fixed_sweep"]["checks"])):
        raise ValueError("The baseline must be a cleared R10 assembly")
    original_parts, _ = load_r7(robot, r3, r7, motor_step, pitch_step)
    original_spindle = next(part.shape for part in original_parts if part.leg == 1 and part.name == "flanged_spindle")
    parent_steps = {name: r10_dir / f"r10_{name}.step" for name in ("pinion_blank", "pitch_yoke")}
    old_pinion, old_yoke = (read_servo(path)[0] for path in parent_steps.values())
    baseline_mass = {part["part"]: part["mass_g"] for part in r10["drive_pose_mass"]["parts"] if part["leg"] == 1}
    for name, shape, density in (("pinion_blank", old_pinion, STEEL), ("pitch_yoke", old_yoke, ALUMINUM),
                                 ("flanged_spindle", original_spindle, STEEL)):
        if not np.isclose(shape_metrics(shape, density)[0], baseline_mass[name], atol=1e-4, rtol=0):
            raise ValueError(f"Source CAD differs from the R10 mass ledger: {name}")
    neutral = forward(robot, np.zeros(len(robot.active)))
    offsets = []
    for yaw, pitch in zip(robot.active[::2], robot.active[1::2], strict=True):
        yaw_frame, pitch_frame = frame_at(neutral, yaw.child), frame_at(neutral, pitch.name)
        offset = yaw_frame.rotation.T @ (pitch_frame.position - yaw_frame.position) * 1000
        if not np.allclose(offset[:2], 0.) or not np.allclose(yaw_frame.rotation.T @ pitch_frame.rotation, np.eye(3)):
            raise ValueError("Yaw spindle and Pitch socket CAD frames differ from the reviewed layout")
        offsets.append(float(offset[2]))
    if not np.allclose(offsets, offsets[0]):
        raise ValueError("Yaw to Pitch spacing must agree for all four legs")
    spindle, yoke, pin = yaw_yoke_connection(original_spindle, old_yoke, offsets[0])
    pinion = pitch_pinion_relief(old_pinion)
    for name, shape in (("yaw_spindle", spindle), ("pitch_yoke", yoke), ("retaining_pin", pin), ("pitch_pinion", pinion)):
        require_one_solid(shape, name)
    connection = connection_checks(original_spindle, old_yoke, spindle, yoke, pin, offsets[0])
    pinion_outside = volume(combine(pinion, old_pinion, cut=True))
    mass = mass_update(robot, r10["mass"], [
        ("yaw_spindle", "yaw", spindle, AL_7075, original_spindle, STEEL),
        ("pitch_yoke", "pitch", yoke, ALUMINUM, old_yoke, ALUMINUM),
        ("yaw_socket_retaining_pin", "pitch", pin, STEEL, None, 0.),
        ("pitch_pinion", "pitch", pinion, STEEL, old_pinion, STEEL),
    ])
    offsets_mm = np.array([0., 0., offsets[0]])
    yaw, pitch = robot.active[:2]
    pitch_frame = frame_at(neutral, pitch.name)
    yaw_assembly = []
    for part in original_parts:
        if part.leg != 1 or part.frame not in {yaw.name, yaw.child, pitch.child} or part.name in {"flanged_spindle", "pitch_fork"}:
            continue
        pose = frame_at(neutral, part.frame)
        rotation = pitch_frame.rotation.T @ pose.rotation
        position = pitch_frame.rotation.T @ (pose.position - pitch_frame.position) * 1000
        yaw_assembly.append((part.name, placed(part.shape, rotation, position)))
    pitch_assembly = replace_pitch_solids(r10_dir, [(old_yoke, yoke), (old_pinion, pinion)])
    spindle_at_pitch = placed(spindle, np.eye(3), -offsets_mm)
    pin_approach = cross_pin(RETAINING_PIN_RADIUS, length=28.)
    tool_obstacles = {name: shared_volume(pin_approach, shape) for name, shape in yaw_assembly}
    inherited_geometry = max(*connection["added_outside_r10_envelope_mm3"].values(), pinion_outside) <= CONTACT_TOL_MM3
    report = {"r10_sha256": hashlib.sha256(r10_report.read_bytes()).hexdigest(), "yaw_to_pitch_mm": offsets,
              "r10_step_sha256": {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in parent_steps.items()},
              "rotating_envelope_contained_in_r10": inherited_geometry, "yaw_connection": connection,
              "pinion_outside_r10_mm3": pinion_outside, "load_screen": loads(), "mass": mass,
              "single_leg_yaw_parts_vs_pin_installation_corridor_mm3": tool_obstacles}
    output.mkdir(parents=True, exist_ok=True)
    for name, shape in (("yaw_spindle", spindle), ("pitch_yoke", yoke), ("yaw_socket_retaining_pin", pin), ("pitch_pinion", pinion)):
        write_step(output / f"r11_{name}.step", [shape])
    write_step(output / "r11_yaw_socket.step", [spindle_at_pitch, yoke, pin])
    write_step(output / "r11_single_leg.step", [spindle_at_pitch, pin, *pitch_assembly, *(s for _, s in yaw_assembly)])
    (output / "r11_drive_lightening.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "r10-dir", "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    analyze(args.urdf, args.r3_report, args.r7_report, args.r10_dir, args.motor_step, args.pitch_step, args.output)


if __name__ == "__main__":
    main()
