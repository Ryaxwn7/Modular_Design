"""Package an off-axis encoder on the hollow R13 Yaw output shaft."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from itertools import product
from pathlib import Path

import numpy as np
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import read_servo, yaw_rotation
from examples.mechanical_dual_axis_bench import build_yaw_leg, load_archives, pose_pitch, yaw_lever
from examples.mechanical_integration import (
    NYLON, STEEL, Part, fixed_mount_sweep, frame_at, inventory_part, posed_solid, require_one_solid,
)
from examples.mechanical_packaging import input_reports, load_r7
from examples.mechanical_single_leg import block, placed, write_step
from examples.mechanical_slip_ring_mount import rod, to_frame
from examples.mechanical_yaw_carrier import combine
from examples.mechanical_yaw_retention import (
    CAP_SCREW_RADIUS, CAP_WIDTH, TOP_FACE, archived_pitch_groups, axial, bounding_check, cone, gap_mm, indexed_shapes, sleeve,
)
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.yaw_encoder_field import ring_field_components

RADII_MM = (7.25, 4.50)
RING_HEIGHT_MM = 2.00
LIGHT_RING_HEIGHT_MM = 1.50
RING_Z_MM = 8.20
SENSOR_RADIUS_MM = 10.20
SENSOR_Z_MM = 9.20
PCB_BOTTOM_MM = 8.00
PCB_THICKNESS_MM = 0.60
QFN_HEIGHT_ENVELOPE_MM = 1.05
CAP_TOP_MM = TOP_FACE + CAP_WIDTH
BRACKET_HEIGHT_MM = 1.0
MAGNET_DENSITY_G_MM3 = 0.0075
LEADS_AND_COMPONENTS_ALLOWANCE_G = 0.17
FR4_DENSITY_G_MM3 = 0.00190


def output_ring() -> dict[str, TopoDS_Shape]:
    outer, bore = RADII_MM
    ring = sleeve(outer, bore, RING_Z_MM, RING_Z_MM + RING_HEIGHT_MM)
    hub = sleeve(bore - 0.035, 4.045, RING_Z_MM - 0.26, RING_Z_MM + RING_HEIGHT_MM)
    lip = sleeve(5.35, 4.045, RING_Z_MM - 0.26, RING_Z_MM)
    return {"diametric_ring": ring, "bonded_hub": combine(hub, lip)}


def reader_package(degrees: float) -> dict[str, TopoDS_Shape]:
    # The upper cap keeps its bearing seat. The adapter uses a flush screw
    # so its head stays below the R12 circlip envelope.
    foot_top = CAP_TOP_MM + BRACKET_HEIGHT_MM
    foot = block(np.array([9.58, 0., (CAP_TOP_MM + foot_top) / 2]), np.array([3.35, 1.53, BRACKET_HEIGHT_MM / 2]))
    screw_xy = (CAP_SCREW_RADIUS, 0.)
    bore = axial(0.87, CAP_TOP_MM - 0.05, foot_top + 0.05, screw_xy)
    relief = cone(0.82, 1.49, foot_top - .68, foot_top + .01, screw_xy)
    foot = combine(combine(foot, bore, cut=True), relief, cut=True)
    post = block(np.array([12.65, 0., (foot_top - 0.2 + PCB_BOTTOM_MM) / 2]), np.array([
        .75, 1.34, (PCB_BOTTOM_MM - foot_top + .2) / 2,
    ]))
    qfn_half_height = QFN_HEIGHT_ENVELOPE_MM / 2
    package = {
        "reader_bracket": combine(foot, post),
        "flush_cap_screw": combine(
            cone(.80, 1.47, foot_top - .67, foot_top, screw_xy),
            axial(.80, foot_top - 4., foot_top - .66, screw_xy),
        ),
        "reader_pcb": block(np.array([11.90, 0., PCB_BOTTOM_MM + PCB_THICKNESS_MM / 2]),
                            np.array([3.55, 2.18, PCB_THICKNESS_MM / 2])),
        "sensor_qfn": block(np.array([SENSOR_RADIUS_MM, 0., PCB_BOTTOM_MM + PCB_THICKNESS_MM + qfn_half_height]),
                            np.array([1.55, 1.55, qfn_half_height])),
        "pcb_passives": block(np.array([13.60, 0., PCB_BOTTOM_MM + .81]), np.array([1.08, 1.32, .21])),
        "solder_tail": rod(np.array([15.45, 0., 8.96]), np.array([17.70, 0., 8.96]), .66),
    }
    rotation = yaw_rotation(np.deg2rad(degrees))
    return {name: placed(solid, rotation, np.zeros(3)) for name, solid in package.items()}


def overlaps(group: dict[str, TopoDS_Shape], targets: dict[str, TopoDS_Shape]) -> dict:
    index = indexed_shapes(targets)
    return {name: hits for name, shape in group.items() if (hits := bounding_check(shape, index))}


def field_report(height_mm: float = RING_HEIGHT_MM) -> dict:
    outer, inner = RADII_MM
    nominal = ring_field_components(outer, inner, height_mm, SENSOR_RADIUS_MM, 0., 1.195)
    trials = []
    for od, bore, height, sensor, axial_offset, remanence in product(
        (-.025, 0., .025), (-.025, .025), (-.05, .05), (-.25, 0., .25), (0., .35), (1.17, 1.22),
    ):
        radial, tangent = ring_field_components(
            outer + od, inner + bore, height_mm + height, SENSOR_RADIUS_MM + sensor, axial_offset, remanence,
        )
        trials.append([radial, tangent])
    radial_min, tangent_min = np.min(trials, axis=0)
    radial_max, tangent_max = np.max(trials, axis=0)
    if min(radial_min, tangent_min) <= 10 or max(radial_max, tangent_max) >= 100:
        raise ValueError("The free-space samples leave the MA600A screening field window")
    ratio = nominal[0] / nominal[1]
    return {"height_mm": height_mm, "radial_tangential_at_nominal_mT": nominal, "tolerance_samples": len(trials),
            "radial_range_mT": [radial_min, radial_max], "tangential_range_mT": [tangent_min, tangent_max],
            "assumed_Br_T": [1.17, 1.22], "sensor_radius_tolerance_mm": .25, "axial_offset_mm": .35,
            "diameter_tolerance_mm": .05, "height_tolerance_mm": .05,
            "nominal_amplitudes_ratio": ratio, "initial_bct_estimate": round(258 * (1 - 1 / ratio))}


def mass_report(rotor: dict, reader: dict, baseline: dict) -> dict:
    materials = {"diametric_ring": MAGNET_DENSITY_G_MM3, "bonded_hub": NYLON,
                 "reader_bracket": NYLON, "flush_cap_screw": STEEL, "reader_pcb": FR4_DENSITY_G_MM3}
    grams = {name: inventory_part(name, 1, "", shape, density=materials[name]).mass_g
             for name, shape in (rotor | reader).items() if name in materials}
    old_screw_mass_g = np.pi * (1.5**2 + .8**2 * 3) * STEEL
    added_g = sum(grams.values()) - old_screw_mass_g + LEADS_AND_COMPONENTS_ALLOWANCE_G
    light_savings_g = 4 * grams["diametric_ring"] * (1 - LIGHT_RING_HEIGHT_MM / RING_HEIGHT_MM)
    return {"part_estimates_g_per_leg": grams, "removed_original_screw_g_per_leg": old_screw_mass_g,
            "leads_copper_components_and_adhesive_reserve_g_per_leg": LEADS_AND_COMPONENTS_ALLOWANCE_G,
            "net_added_g_per_leg": added_g, "nylon_chassis_budget_g": baseline["after_reserves_g"] + 4 * added_g,
            "aluminum_cradles_budget_g": baseline["with_aluminum_cradles_after_reserves_g"] + 4 * added_g,
            "light_ring_magnet_only_savings_g": light_savings_g}


def measurement_sheet(path: Path) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(("test", "yaw_reference_deg", "direction", "pitch_deg", "sample_count", "raw_angle_deg",
                         "corrected_angle_deg", "field_mT", "encoder_status", "yaw_current_A", "pitch_current_A", "notes"))
        for direction, angle in product(("CW", "CCW"), range(0, 360, 5)):
            writer.writerow(("index_calibration", angle, direction, 0))
        for condition in ("power_cycle", "motor_start", "motor_load", "pitch_sweep", "neighbor_drives", "three_turns", "heat_soak"):
            writer.writerow((condition,))


def analyze(args: argparse.Namespace) -> None:
    robot, r3, r7 = input_reports(args.urdf, args.r3_report, args.r7_report, args.motor_step, args.pitch_step)
    _, r12, r13 = load_archives(args.r11_dir, args.r12_dir, args.r13_dir)
    r13_path = args.r13_dir / "r13_slip_ring_mount.json"
    h_report = json.loads((args.r15_dir / "r15_harness_geometry.json").read_text(encoding="utf-8"))
    if (h_report["r13_report_sha256"] != hashlib.sha256(r13_path.read_bytes()).hexdigest()
            or h_report["pitch_step_sha256"] != r3["pitch_step_sha256"]):
        raise ValueError("R15 geometry does not match the R13 hardware and Pitch servo")
    stock, chassis = load_r7(robot, r3, r7, args.motor_step, args.pitch_step)
    upper, lower = archived_pitch_groups(args.pitch_step, args.r10_dir, args.r11_dir)
    leads = {name: read_servo(args.r15_dir / f"r15_{name}.step")[0]
             for name in ("pigtail_envelope", "plug_external_envelope")}
    local_pitch_upper = {name: pose_pitch(shape, 0.) for name, shape in upper}
    rotor = output_ring()
    static_lever = yaw_lever()
    neutral = forward(robot, np.zeros(len(robot.active)))
    slots = []
    all_encoders: list[Part] = []
    moving: list[Part] = []
    hardware: list[Part] = list(chassis)
    for leg, (yaw, pitch) in enumerate(zip(robot.active[::2], robot.active[1::2], strict=True), 1):
        base = {part.name: part.shape for part in stock if part.leg == leg and part.frame in (yaw.name, yaw.child)}
        assembly = build_yaw_leg(base, args.r11_dir, args.r12_dir, args.r13_dir, r12, r13, leg)
        frame = frame_at(neutral, yaw.name)
        stationary = {name: solid for name, solid in assembly.solids.items() if name not in assembly.rotating}
        rotation = {name: assembly.solids[name] for name in sorted(assembly.rotating)}
        fixed_chassis = {f"chassis_{index}": to_frame(part.shape, frame_at(neutral, part.frame), frame)
                         for index, part in enumerate(chassis)}
        rotating_yaw = rotation | leads | local_pitch_upper
        clock = r12["layouts"][leg - 1]["cradle_outer"]["clock_deg"]
        trials = []
        for index in (2, 1):
            phase = (clock + (index - 1) * 180) % 360
            original = f"cradle_outer_cap_screw_{index}"
            others = {name: shape for name, shape in stationary.items() if name != original}
            reader = reader_package(float(phase))
            hits = overlaps(reader, others | fixed_chassis | rotating_yaw | rotor)
            trials.append({"reader_phase_deg": phase, "hits": hits})
            if not hits:
                break
        else:
            raise ValueError(f"No encoder readhead brackets fit Leg {leg}: {trials}")
        if hits := overlaps(rotor, others | fixed_chassis | rotating_yaw | reader):
            raise ValueError(f"Yaw magnet does not fit Leg {leg}: {hits}")
        for name, solid in reader.items():
            if hits := overlaps({name: solid}, {other: shape for other, shape in reader.items() if name != other}):
                raise ValueError(f"Readhead parts overlap on Leg {leg}: {hits}")
        if leg == 1:
            shaft = {name: rotation[name] for name in ("flanged_spindle", "upper_shaft_clip")}
            for shift in np.linspace(0, 12, 25):
                insertion = {name: placed(shape, np.eye(3), np.array([0., 0., shift])) for name, shape in rotor.items()}
                if hits := overlaps(insertion, shaft):
                    raise ValueError(f"Magnet and hub clash during pre-wiring insertion: {hits}")
        static_clock = next((angle for angle in (0, 180, 90, 270)
            if not overlaps({name: placed(shape, yaw_rotation(np.deg2rad(angle)), np.zeros(3))
                             for name, shape in static_lever.items()}, reader)), None)
        slots.append({"leg": leg, "reader_phase_deg": phase, "replaces": original,
                      "magnet_to_sensor_body_gap_mm": gap_mm(rotor["diametric_ring"], reader["sensor_qfn"]),
                      "retaining_clip_to_hub_gap_mm": gap_mm(rotation["upper_shaft_clip"], rotor["bonded_hub"]),
                      "r14_lever_clock_without_ring_deg": static_clock, "trials": trials})
        for shapes, frame_name in ((rotor, yaw.child), (reader, yaw.name)):
            parts = [inventory_part(name, leg, frame_name, solid) for name, solid in shapes.items()]
            all_encoders.extend(parts)
        moving.extend(inventory_part(name, leg, pitch.child, solid) for name, solid in lower)
        moving.extend(inventory_part(name, leg, pitch.name, solid) for name, solid in upper)
        moving.extend(inventory_part(name, leg, yaw.child, solid) for name, solid in (rotation | leads).items())
        for frame_name, group in ((yaw.name, others), (yaw.child, rotation | leads),
                                  (pitch.name, dict(upper)), (pitch.child, dict(lower))):
            hardware.extend(inventory_part(name, leg, frame_name, solid) for name, solid in group.items())
        print(f"Leg {leg}: encoder readhead at {phase} degrees", flush=True)

    args.output.mkdir(parents=True, exist_ok=True)
    world_fixed = {f"{i}_{part.name}": posed_solid(part, frame_at(neutral, part.frame))
                   for i, part in enumerate(hardware)
                   if part.frame in {robot.root, *(yaw.name for yaw in robot.active[::2])}}
    world_encoders = {f"{part.leg}_{part.name}": posed_solid(part, frame_at(neutral, part.frame)) for part in all_encoders}
    if hits := overlaps(world_encoders, world_fixed):
        raise ValueError(f"Encoder clashes with the fixed four-leg assembly: {hits}")
    sweep_targets = all_encoders  # The concentric magnet and hub occupy the same volume throughout a Yaw turn.
    sweeps = fixed_mount_sweep(robot, moving, fixed_parts=sweep_targets)
    yaw_only = fixed_mount_sweep(robot, moving, fixed_parts=sweep_targets, yaw_only=True)
    positive = [row for check in (sweeps, yaw_only) for row in check["checks"] if row["positive_intersection_samples"]]
    if positive:
        raise ValueError(f"Encoder readhead and motion clash: {positive[:15]}")
    for name, solid in (rotor | reader_package(0.)).items():
        require_one_solid(solid, name)
        write_step(args.output / f"r17_{name}.step", [solid])
    write_step(args.output / "r17_four_encoder_placements.step",
               [posed_solid(part, frame_at(neutral, part.frame)) for part in all_encoders])
    write_step(args.output / "r17_single_leg_encoder.step",
               [posed_solid(part, frame_at(neutral, part.frame)) for part in hardware + all_encoders if part.leg == 1
                and not part.name.startswith(("pad_", "joint_", "strut_"))])
    report = {"mounting": slots, "magnet_OD_ID_height_mm": [2 * RADII_MM[0], 2 * RADII_MM[1], RING_HEIGHT_MM],
              "magnet_bottom_z_mm": RING_Z_MM, "sensor_r_z_mm": [SENSOR_RADIUS_MM, SENSOR_Z_MM],
              "ideal_field": field_report(), "light_ring_field_screen": field_report(LIGHT_RING_HEIGHT_MM),
              "mass": mass_report(rotor, reader_package(0.), h_report["mass_g"]),
              "pitch_yaw_grid": sweeps, "yaw_rotor_sweep": yaw_only, "pre_wiring_insertions": 25,
              "physical_measurements": "pending"}
    (args.output / "r17_yaw_encoder.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    measurement_sheet(args.output / "r17_encoder_measurements.csv")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "r10-dir", "r11-dir", "r12-dir", "r13-dir", "r15-dir",
                 "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    analyze(parser.parse_args())


if __name__ == "__main__":
    main()
