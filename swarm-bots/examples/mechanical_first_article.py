"""Export the Leg 1 hardware and recheck the static tooling against the R18 assembly."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_dual_axis_bench import (
    BENCH_BASE_TOP, bench_base, jaw_insertion_checks, pitch_stem_clamp, pose_pitch, radial_shadow, yaw_lever,
)
from examples.mechanical_foot_datum import FOOT_NAME, make_inventory
from examples.mechanical_integration import frame_at, inventory_part, require_one_solid
from examples.mechanical_mass_budget import ARGUMENTS, pitch_component_names, signature
from examples.mechanical_packaging import input_reports
from examples.mechanical_pitch_interfaces import compound
from examples.mechanical_single_leg import write_step
from examples.mechanical_slip_ring_mount import to_frame
from examples.mechanical_yaw_carrier import combine
from examples.mechanical_yaw_retention import axial, bounding_check, indexed_shapes, stationary_parts
from swarmbots.design_analysis.kinematics import forward

CUSTOM = {
    "yaw": ("motor_face_plate", "outboard_bearing_plate", "pinion_support_post_1", "pinion_support_post_2", "pinion",
            "toothed_ring", "lower_rim_retainer", "upper_rim_retainer", "flanged_spindle", "aluminum_hub",
            "inner_race_spacer", "cradle_inner", "cradle_outer", "cradle_inner_cap", "cradle_outer_cap"),
    "slip_ring": ("fixed_carrier", "stator_relief_clip", "compliant_rotor_coupling", "rotor_lead_clip"),
    "encoder": ("reader_bracket", "bonded_hub"),
    "pitch": ("pinion_blank", "pitch_yoke", "pitch_fork", "pitch_drive_stub_shaft", "pitch_support_stub_shaft",
              "pitch_drive_key_sleeve", "driven_blank", "pitch_drive_cap", "pitch_support_cap", "pitch_drilled_horn"),
    "foot": ("lower_tube", FOOT_NAME),
}
READHEAD_SUBASSEMBLY = frozenset({"reader_bracket", "flush_cap_screw", "reader_pcb", "sensor_qfn", "pcb_passives", "solder_tail"})
MAGNET_SUBASSEMBLY = frozenset({"diametric_ring", "bonded_hub"})
UPDATE_PARTS = READHEAD_SUBASSEMBLY | MAGNET_SUBASSEMBLY | {"pigtail_envelope", "plug_external_envelope", FOOT_NAME}
STOCK_OPERATIONS = {"pitch_drilled_horn": "modify_stock", "lower_tube": "cut_stock"}


def clearance(leg: dict[str, TopoDS_Shape], stand: dict[str, TopoDS_Shape], yaw_parts: dict[str, TopoDS_Shape],
              pitch_parts: dict[str, TopoDS_Shape], original_cap_screw: TopoDS_Shape) -> dict:
    with_magnet = leg | stand
    without_magnet = {name: shape for name, shape in with_magnet.items() if name not in MAGNET_SUBASSEMBLY}
    phases = tuple(np.arange(0., 360., 10.))
    yaw_installed = radial_shadow(yaw_parts, phases, with_magnet)
    yaw_removed = radial_shadow(yaw_parts, phases, without_magnet)
    clear_phases = {row["yaw_clock_deg"] for row in yaw_removed if not row["intersections"]}
    trials = []
    for phase in dict.fromkeys((0., 90., 270., 180., *phases)):
        if phase not in clear_phases:
            continue
        checks = jaw_insertion_checks(yaw_parts, {}, without_magnet, yaw_clock_deg=phase)
        trials.append({"yaw_clock_deg": phase, "jaws": checks})
        if not any(row["intersections"] for row in checks.values()):
            break
    else:
        static_hardware = {name: shape for name, shape in without_magnet.items() if name not in READHEAD_SUBASSEMBLY}
        static_hardware["restored_cap_screw"] = original_cap_screw
        installed = radial_shadow(yaw_parts, (0.,), static_hardware)[0]["intersections"]
        checks = jaw_insertion_checks(yaw_parts, {}, static_hardware)
        if installed or any(row["intersections"] for row in checks.values()):
            raise ValueError("The Yaw static tooling also interferes with the restored bearing-cap hardware")
        trials.append({"yaw_clock_deg": 0., "jaws": checks, "readhead_removed": True, "original_cap_screw_restored": True})
    pitch_insert = jaw_insertion_checks({}, pitch_parts, with_magnet)
    new_fixed = indexed_shapes({name: leg[name] for name in sorted(UPDATE_PARTS - {FOOT_NAME})})
    pitch_clamp = compound(list(pitch_parts.values()))
    pitch_foot = bounding_check(pose_pitch(pitch_clamp, 0.), indexed_shapes({FOOT_NAME: leg[FOOT_NAME]}))
    pitch_motion = [{"pitch_deg": float(angle), "intersections": bounding_check(pose_pitch(pitch_clamp, float(angle)), new_fixed)}
                    for angle in np.linspace(-120., 120., 97)]
    new_parts = {name: leg[name] for name in sorted(UPDATE_PARTS)}
    fixture_indexes = indexed_shapes(stand)
    stand_contacts = {name: hits for name, shape in new_parts.items() if (hits := bounding_check(shape, fixture_indexes))}
    pitch_hits = [row for row in pitch_motion if row["intersections"]]
    if stand_contacts or pitch_foot or pitch_hits:
        raise ValueError(f"R18 updates interfere with the R14 fixtures: {stand_contacts}, {pitch_foot}, {pitch_hits}")
    if any(row["intersections"] for row in pitch_insert.values()):
        raise ValueError(f"Neutral Pitch fixture installation intersects the R18 assembly: {pitch_insert}")
    return {"yaw_installed": yaw_installed, "yaw_magnet_subassembly_removed": yaw_removed, "yaw_insertion_trials": trials,
            "yaw_fixture_installation_clock_deg": trials[-1]["yaw_clock_deg"],
            "yaw_fixture_readhead_removal_required": trials[-1].get("readhead_removed", False),
            "pitch_insertion_at_zero": pitch_insert, "pitch_clamp_to_foot": pitch_foot, "pitch_97_samples_vs_updated_parts": pitch_motion,
            "stand_to_updated_parts": stand_contacts}


def export_part(output: Path, path: Path, frame: str, shape: TopoDS_Shape, operation: str) -> dict:
    require_one_solid(shape, path.stem)
    target = output / path
    target.parent.mkdir(parents=True, exist_ok=True)
    write_step(target, [shape])
    restored = read_servo(target)[0]
    require_one_solid(restored, path.stem)
    if not BRepCheck_Analyzer(restored).IsValid() or not np.allclose(signature(restored), signature(shape), atol=1e-4, rtol=1e-8):
        raise ValueError(f"STEP round-trip failed for {path}")
    bounds = inventory_part(path.stem, 1, frame, restored).box
    return {"part": path.stem, "operation": operation, "frame": frame, "step": path.as_posix(),
            "nominal_bbox_xyz_mm": (2 * (bounds.half - 1e-6)).tolist(), "step_sha256": hashlib.sha256(target.read_bytes()).hexdigest()}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in (*ARGUMENTS, "r14-dir"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    r14_path = args.r14_dir / "r14_dual_axis_bench.json"
    r14 = json.loads(r14_path.read_bytes())
    if r14["r13_sha256"] != hashlib.sha256((args.r13_dir / "r13_slip_ring_mount.json").read_bytes()).hexdigest():
        raise ValueError("The archived fixture must match the R13 hardware")
    robot, r3, r7 = input_reports(args.urdf, args.r3_report, args.r7_report, args.motor_step, args.pitch_step)
    inventory, _ = make_inventory(args, robot, r3, r7)
    aliases = pitch_component_names(inventory, args.r10_dir, args.r11_dir)
    neutral = forward(robot, np.zeros(len(robot.active)))
    yaw_frame = robot.active[0].name
    pitch_frame = robot.active[1].child
    local = frame_at(neutral, yaw_frame)
    native = {aliases.get(part.name, part.name): part for part in inventory
              if part.leg == 1 and aliases.get(part.name) != "pitch_servo"}
    leg = {part.name: to_frame(part.shape, frame_at(neutral, part.frame), local) for part in inventory if part.leg == 1}
    stand, _ = bench_base(r3)
    foot = tuple(r14["bench_wire_clip_stand_xy_mm"])
    stand["base"] = combine(stand["base"], axial(1.65, -50.02, BENCH_BASE_TOP + 0.02, foot), cut=True)
    stand["wire_clip_stand"] = read_servo(args.r14_dir / "r14_bench_wire_clip_stand.step")[0]
    r12 = json.loads((args.r12_dir / "r12_yaw_retention.json").read_bytes())
    r17 = json.loads((args.r17_dir / "r17_yaw_encoder.json").read_bytes())
    cap_clock = r12["layouts"][0]["cradle_outer"]["clock_deg"]
    screws = stationary_parts(native["cradle_outer"].shape, 1, cap_clock)
    cap_screw = screws[r17["mounting"][0]["replaces"].removeprefix("cradle_outer_")]
    yaw_parts, pitch_parts = yaw_lever(), pitch_stem_clamp()
    checks = clearance(leg, stand, yaw_parts, pitch_parts, cap_screw)

    parts = []
    for group, names in CUSTOM.items():
        for name in names:
            part = native[name]
            parts.append(export_part(args.output, Path(group) / f"{name}.step", part.frame, part.shape,
                                     STOCK_OPERATIONS.get(name, "fabricate")))
    for group, solids, frame in (("stand", stand, yaw_frame), ("yaw_load", yaw_parts, yaw_frame), ("pitch_load", pitch_parts, pitch_frame)):
        for name, shape in solids.items():
            if "_tool_screw_" not in name:
                parts.append(export_part(args.output, Path(group) / f"{name}.step", frame, shape, "fixture"))
    write_step(args.output / "leg_1_neutral_on_bench.step", list((leg | stand).values()))
    with (args.output / "first_article_parts.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(parts[0]))
        writer.writeheader()
        writer.writerows(parts)
    report = {"r14_report_sha256": hashlib.sha256(r14_path.read_bytes()).hexdigest(), "parts": parts, "fixture_checks": checks}
    (args.output / "r23_first_article.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"Verified {len(parts)} individual STEP files")


if __name__ == "__main__":
    main()
