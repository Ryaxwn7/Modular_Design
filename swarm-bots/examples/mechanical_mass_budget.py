"""Build a weighable mass and center-of-mass ledger for the R18 CAD assembly."""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import replace
from pathlib import Path

import numpy as np
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_assembly_motion import DEFAULT_YAW_DEG
from examples.mechanical_cad_screen import read_servo
from examples.mechanical_drive_lightening import AL_7075
from examples.mechanical_foot_datum import FOOT_NAME, make_inventory
from examples.mechanical_foot_phases import motion_paths
from examples.mechanical_integration import ALUMINUM, CARBON_TUBE, NYLON, STEEL, Part, inventory_part, mass_ledger
from examples.mechanical_packaging import input_reports
from examples.mechanical_pitch_interfaces import compound
from examples.mechanical_slip_ring_mount import SLEEVE_DENSITY
from examples.mechanical_yaw_carrier import shape_metrics
from examples.mechanical_yaw_encoder import FR4_DENSITY_G_MM3, MAGNET_DENSITY_G_MM3
from swarmbots.design_analysis.model import RobotModel

ARGUMENTS = ("urdf", "r3-report", "r7-report", "r10-dir", "r11-dir", "r12-dir", "r13-dir", "r15-dir", "r17-dir",
             "motor-step", "pitch-step", "output")
CRADLES = frozenset({"cradle_inner", "cradle_outer"})
NYLON_PARTS = frozenset({"chassis", "pitch_fork", "fixed_carrier", "stator_relief_clip",
                        "rotor_lead_clip", "bonded_hub", "reader_bracket"})
ALUMINUM_PARTS = frozenset({"motor_face_plate", "outboard_bearing_plate", "aluminum_hub", "lower_rim_retainer",
                           "upper_rim_retainer", "pitch_yoke"})
STEEL_PARTS = frozenset({"pinion", "toothed_ring", "inner_race_spacer", "flush_cap_screw", "pinion_blank", "driven_blank",
                         "pitch_drive_stub_shaft", "pitch_support_stub_shaft", "pitch_drive_key_sleeve",
                         "pitch_drive_cross_pin", "pitch_support_cross_pin", "pitch_gear_retaining_ring",
                         "yaw_socket_retaining_pin"})
STEEL_PREFIXES = ("pinion_support_post_", "rim_", "flange_", "carrier_screw_")
AUXILIARY_SHAPES = frozenset({"mmc118_rotor_nose", "rotor_wire_envelope", "stator_wire_envelope", "sensor_qfn",
                             "pcb_passives", "solder_tail", "pitch_drilled_horn"})
BEARING_ENVELOPES = frozenset({"drive_bearing", "support_bearing"})
R7_YAW_MAIN_BEARING_G = 0.99
R7_YAW_PINION_BEARING_G = 0.28
OPEN_COMPONENTS = ("final_docking_connector_replacing_datum_foot", "onboard_power", "controller_and_motor_drivers",
                   "robot_level_wiring_and_protection")


def pitch_component_names(parts: list[Part], r10_dir: Path, r11_dir: Path) -> dict[str, str]:
    """Recover identities in the unlabelled Pitch STEP through the archived part geometries."""
    references = {path.stem.removeprefix("r10_"): path for path in sorted(r10_dir.glob("r10_*.step"))
                  if path.stem not in {"r10_pitch_module", "r10_pinion_blank", "r10_pitch_yoke"}}
    references["pitch_yoke"] = r11_dir / "r11_pitch_yoke.step"
    unlabelled = {p.name: signature(p.shape) for p in parts if p.leg == 1 and p.name.startswith("pitch_upper_")}
    result = {}
    for name, path in references.items():
        reference = signature(read_servo(path)[0])
        candidates = [key for key, value in unlabelled.items() if np.allclose(value, reference, atol=1e-4, rtol=0)]
        if len(candidates) != 1:
            raise ValueError(f"Expected one Pitch STEP match for {name}, found {candidates}")
        result[name] = candidates[0]
        del unlabelled[candidates[0]]
    if not unlabelled:
        raise ValueError("The archived Pitch STEP has no remaining servo solids")
    return {source: component for component, source in result.items()} | dict.fromkeys(unlabelled, "pitch_servo")


def signature(shape: TopoDS_Shape) -> np.ndarray:
    volume_mm3, center_mm = shape_metrics(shape, 1.)
    return np.r_[volume_mm3, center_mm]


def part_mass(part: Part, density: float, basis: str | None = None) -> Part:
    grams, center = shape_metrics(part.shape, density)
    return replace(part, mass_g=grams, com_local_mm=np.asarray(center),
                   mass_basis=basis or f"CAD volume, {density * 1000:g} g/cm³")


def allowance(part: Part, grams: float, basis: str) -> Part:
    return replace(part, mass_g=grams, com_local_mm=part.box.center, mass_basis=basis)


def budget_parts(parts: list[Part], names: dict[str, str], archive: dict, *, aluminum: bool) -> list[Part]:
    rows = []
    densities = dict.fromkeys(NYLON_PARTS, NYLON) | dict.fromkeys(ALUMINUM_PARTS, ALUMINUM) | dict.fromkeys(STEEL_PARTS, STEEL)
    densities |= dict.fromkeys(CRADLES, ALUMINUM if aluminum else NYLON)
    densities |= {"flanged_spindle": AL_7075, "lower_tube": CARBON_TUBE, "diametric_ring": MAGNET_DENSITY_G_MM3,
                  "reader_pcb": FR4_DENSITY_G_MM3, "compliant_rotor_coupling": SLEEVE_DENSITY}
    allowances = {
        "upper_shaft_clip": (0.20, "R12 catalog estimate; clip envelope center"),
        "outboard_pinion_bearing": (R7_YAW_PINION_BEARING_G, "R7 MR63ZZ catalog estimate; full bearing"),
        "mmc118_body": (archive["slip_ring_and_leads_g_per_leg"], "R13 slip-ring capsule, trimmed leads and soft attachment allowance at capsule"),
        "plug_external_envelope": (0.25, "R16 plug allowance; envelope center"),
        "pigtail_envelope": (0.40, "R16 pigtail and fixation allowance; envelope center"),
        "reader_electronics_reserve": (archive["reader_electronics_g_per_leg"], "R17 electronics, leads and adhesive allowance at PCB"),
    }
    servo_pieces: dict[int, list[Part]] = {}
    for original in parts:
        part = replace(original, name=names.get(original.name, original.name))
        name = part.name
        if name in AUXILIARY_SHAPES or name.endswith("_inner_race"):
            continue
        if name == "pitch_servo":
            servo_pieces.setdefault(part.leg, []).append(part)
            continue
        if name == "yaw_motor":
            part = replace(part_mass(part, 1.), mass_g=9.50, mass_basis="Motor nominal mass; CAD centroid proxy")
        elif name.endswith("_outer_race"):
            grams = R7_YAW_MAIN_BEARING_G + archive["yaw_bearing_flange_g"] / 8
            part = allowance(part, grams, "R7 main bearing catalog estimate plus R12 flange allowance; both races counted once")
        elif name in BEARING_ENVELOPES:
            part = part_mass(part, STEEL, "Steel bearing envelope allowance; replace with complete bearing mass")
        elif name in allowances:
            part = allowance(part, *allowances[name])
        elif name in densities:
            part = part_mass(part, densities[name])
        elif name.startswith(STEEL_PREFIXES) or name.endswith("_cap") or "_cap_screw_" in name or "_cap_" in name or name.startswith("pitch_horn_"):
            part = part_mass(part, STEEL)
        elif name != FOOT_NAME:
            raise ValueError(f"Unclassified assembly part: {name}")
        rows.append(part)
        if name == "reader_pcb":
            rows.append(allowance(replace(part, name="reader_electronics_reserve"), *allowances["reader_electronics_reserve"]))
    for leg, pieces in servo_pieces.items():
        # One nominal assembly mass covers the motor's many exported solids and stock horn.
        servo = compound([part.shape for part in pieces])
        rows.append(inventory_part("pitch_servo", leg, pieces[0].frame, servo, mass_g=21.0))
    return sorted(rows, key=lambda part: (part.leg, part.name))


def archived_allowances(args: argparse.Namespace) -> dict:
    def load(path: Path) -> dict:
        return json.loads(path.read_text(encoding="utf-8"))

    r12 = load(args.r12_dir / "r12_yaw_retention.json")["mass"]
    r13 = load(args.r13_dir / "r13_slip_ring_mount.json")["mass"]
    r17 = load(args.r17_dir / "r17_yaw_encoder.json")["mass"]
    return {"yaw_bearing_flange_g": r12["additional_flanged_bearing_envelope_reserve_g"],
            "slip_ring_and_leads_g_per_leg": r13["stator_and_leads_reserve_g"] / 4,
            "reader_electronics_g_per_leg": r17["leads_copper_components_and_adhesive_reserve_g_per_leg"]}


def summarize(robot: RobotModel, parts: list[Part], paths: np.ndarray) -> dict:
    zero = mass_ledger(robot, parts, paths[0, 0])
    group_totals = dict.fromkeys(("chassis", "fixed_yaw", "rotating_yaw", "rotating_pitch"), 0.)
    frame_group = {robot.root: "chassis"}
    for yaw, pitch in zip(robot.active[::2], robot.active[1::2], strict=True):
        frame_group.update({yaw.name: "fixed_yaw", yaw.child: "rotating_yaw", pitch.name: "rotating_yaw", pitch.child: "rotating_pitch"})
    for part in zero["parts"]:
        part["group"] = frame_group[part["frame"]]
        group_totals[part["group"]] += part["mass_g"]
    sampled = []
    for index, path in enumerate(paths):
        pose = mass_ledger(robot, parts, path[1])
        sampled.append({"stage": index, "angles_deg": pose["angles_deg"], "com_mm": pose["subtotal_com_mm"]})
    return {"mass_g": zero["subtotal_g"], "neutral_com_mm": zero["subtotal_com_mm"], "group_mass_g": group_totals,
            "max_endpoint_com_offset_mm": float(np.linalg.norm([row["com_mm"] for row in sampled], axis=1).max()),
            "fold_path_endpoints": sampled, "parts": zero["parts"]}


def write_budget_csv(path: Path, nylon: dict, aluminum: dict) -> None:
    columns = ("leg", "part", "group", "nylon_variant_g", "aluminum_variant_g", "measured_g", "measurement_note",
               "basis_nylon", "basis_aluminum", "neutral_center_x_mm", "neutral_center_y_mm", "neutral_center_z_mm")
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for a, b in zip(nylon["parts"], aluminum["parts"], strict=True):
            center = dict(zip(columns[-3:], a["world_center_mm"], strict=True))
            writer.writerow({"leg": a["leg"], "part": a["part"], "group": a["group"], "nylon_variant_g": a["mass_g"],
                             "aluminum_variant_g": b["mass_g"], "basis_nylon": a["basis"], "basis_aluminum": b["basis"], **center})
        for name in OPEN_COMPONENTS:
            writer.writerow({"part": name, "group": "open", "measurement_note": "Subtract datum feet if replaced." if name == OPEN_COMPONENTS[0] else ""})


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ARGUMENTS:
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    robot, r3, r7 = input_reports(args.urdf, args.r3_report, args.r7_report, args.motor_step, args.pitch_step)
    parts, foot_design = make_inventory(args, robot, r3, r7)
    names = pitch_component_names(parts, args.r10_dir, args.r11_dir)
    allowances = archived_allowances(args)
    paths = np.asarray(motion_paths(robot, np.asarray(DEFAULT_YAW_DEG)))
    nylon = summarize(robot, budget_parts(parts, names, allowances, aluminum=False), paths)
    aluminum = summarize(robot, budget_parts(parts, names, allowances, aluminum=True), paths)
    report = {"modelled_geometry_count": len(parts), "open_components": OPEN_COMPONENTS,
              "previous_r18_budget_g": {name: foot_design["r17_mass_baseline"][key] + sum(p.mass_g for p in parts if p.name == FOOT_NAME)
                                       for name, key in (("nylon", "nylon_chassis_budget_g"), ("aluminum", "aluminum_cradles_budget_g"))},
              "nylon": nylon, "aluminum": aluminum}
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "r21_mass_budget.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    write_budget_csv(args.output / "r21_first_article_weighing.csv", nylon, aluminum)
    for name in ("nylon", "aluminum"):
        print(f"{name}: {report[name]['mass_g']:.3f} g, neutral COM {report[name]['neutral_com_mm']} mm")


if __name__ == "__main__":
    main()
