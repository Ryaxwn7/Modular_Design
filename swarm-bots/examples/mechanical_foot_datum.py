"""Make a loadable foot-datum sample within the R16 docking reservation."""

from __future__ import annotations

import argparse
import hashlib
import json
from itertools import combinations, product
from pathlib import Path

import numpy as np
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import read_servo, yaw_rotation
from examples.mechanical_drive_lightening import AL_7075
from examples.mechanical_dual_axis_bench import build_yaw_leg, load_archives
from examples.mechanical_integration import (
    CONTACT_TOL_MM3, STEM_CENTER_MM, STEM_OUTER_MM, STEM_WALL_MM, Part, frame_at,
    inventory_part, posed_box, posed_solid, require_one_solid,
)
from examples.mechanical_packaging import input_reports, load_r7
from examples.mechanical_single_leg import block, placed, shared_volume, volume, write_step
from examples.mechanical_thin_yaw import gap
from examples.mechanical_yaw_carrier import combine
from examples.mechanical_yaw_retention import archived_pitch_groups, axial, cone, gap_mm
from swarmbots.design_analysis.collision import FOLDED_POSE_DEG
from swarmbots.design_analysis.kinematics import ForwardResult, Poses, forward, sample_angles
from swarmbots.design_analysis.model import RobotModel

FOOT_RADIUS_MM = 6.85
FACE_RADIUS_MM = 6.50
KEY_WIDTH_MM = 2.20
ENGAGEMENT_MM = 7.0
FORK_INSERTION_START_MM = 8.0
FOOT_NAME = "datum_foot"


def make_foot(face_z: float, stem_end: float) -> tuple[TopoDS_Shape, TopoDS_Shape, TopoDS_Shape]:
    """Return the machining solid, external envelope, and inserted key."""
    plate = axial(FOOT_RADIUS_MM, stem_end + .25, face_z - .35)
    rear = cone(6.60, FOOT_RADIUS_MM, stem_end, stem_end + .25, (0., 0.))
    front = cone(FOOT_RADIUS_MM, FACE_RADIUS_MM, face_z - .35, face_z, (0., 0.))
    pad = combine(combine(plate, rear), front)
    key = block(np.array([*STEM_CENTER_MM, stem_end - ENGAGEMENT_MM / 2 + .025]),
                np.array([KEY_WIDTH_MM / 2, KEY_WIDTH_MM / 2, ENGAGEMENT_MM / 2 + .025]))
    foot = combine(pad, key)
    require_one_solid(foot, "foot-datum sample")
    return foot, pad, key


def certify_foot_geometry(model: RobotModel, lower: dict[str, TopoDS_Shape]) -> tuple[TopoDS_Shape, dict]:
    neutral = forward(model, np.zeros(len(model.active)))
    offsets = [frame_at(neutral, pitch.child).rotation.T @ (
        neutral.connectors.position[leg] - frame_at(neutral, pitch.child).position
    ) * 1000 for leg, pitch in enumerate(model.active[1::2])]
    if not np.allclose(offsets, offsets[0], atol=1e-6, rtol=0) or not np.allclose(offsets[0][:2], 0., atol=1e-6):
        raise ValueError("The common tip requires a centered axial docking datum")
    face_z = float(offsets[0][2])
    stem = lower["lower_tube"]
    stem_box = inventory_part("lower_tube", 1, "", stem).box
    stem_end = float(stem_box.center[2] + stem_box.half[2] - 1e-6)
    foot, envelope, key = make_foot(face_z, stem_end)
    pad_outside = abs(volume(envelope) - shared_volume(envelope, lower["dock_reservation"]))
    tube_bore_width = np.array(STEM_OUTER_MM) - 2 * STEM_WALL_MM
    bore = block(np.array([*STEM_CENTER_MM, stem_end - ENGAGEMENT_MM / 2]), np.r_[tube_bore_width / 2, ENGAGEMENT_MM / 2])
    inserted_key_mm3 = KEY_WIDTH_MM**2 * ENGAGEMENT_MM
    key_outside = abs(inserted_key_mm3 - shared_volume(key, bore))
    if max(pad_outside, key_outside) > CONTACT_TOL_MM3:
        raise ValueError("The foot leaves the archived pad or tube bore envelopes")
    for shift in np.linspace(0., FORK_INSERTION_START_MM, 33):
        shape = placed(foot, np.eye(3), np.array([0., 0., shift]))
        if any(shared_volume(shape, obstacle) > CONTACT_TOL_MM3
               for name, obstacle in lower.items() if name != "dock_reservation"):
            raise ValueError(f"Foot insertion interferes at offset {shift} mm")
    force = 8.0
    bending = force * (face_z - stem_end + ENGAGEMENT_MM / 2 + np.linalg.norm(STEM_CENTER_MM))
    return foot, {
        "lower_frame_datum_xyz_mm": offsets[0].tolist(), "face_z_mm": face_z, "stem_end_z_mm": stem_end,
        "pad_extrusion_mm": face_z - stem_end, "reference_face_diameter_mm": 2 * FACE_RADIUS_MM,
        "maximum_pad_diameter_mm": 2 * FOOT_RADIUS_MM, "key_width_mm": KEY_WIDTH_MM,
        "key_other_clearance_per_side_mm": ((tube_bore_width - KEY_WIDTH_MM) / 2).tolist(),
        "nominal_pad_outside_reservation_mm3": pad_outside, "nominal_key_outside_bore_mm3": key_outside,
        "installation_samples": 33, "external_force_assumption_n": force,
        "illustrative_key_combined_moment_nmm": bending,
        "illustrative_elastic_bending_mpa": bending / (KEY_WIDTH_MM**3 / 6),
    }


def make_inventory(args: argparse.Namespace, model: RobotModel, r3: dict, r7: dict, *,
                   chassis_members_out: list[Part] | None = None) -> tuple[list[Part], dict]:
    _, r12, r13 = load_archives(args.r11_dir, args.r12_dir, args.r13_dir)
    encoder_path = args.r17_dir / "r17_yaw_encoder.json"
    encoders = json.loads(encoder_path.read_text(encoding="utf-8"))
    stock, chassis_members = load_r7(model, r3, r7, args.motor_step, args.pitch_step)
    if chassis_members_out is not None:
        chassis_members_out.extend(chassis_members)
    upper, distal = archived_pitch_groups(args.pitch_step, args.r10_dir, args.r11_dir)
    lower = dict(distal)
    foot, spec = certify_foot_geometry(model, lower)
    del lower["dock_reservation"]
    names = ("reader_bracket", "flush_cap_screw", "reader_pcb", "sensor_qfn", "pcb_passives", "solder_tail")
    reader = {name: read_servo(args.r17_dir / f"r17_{name}.step")[0] for name in names}
    rotor = {name: read_servo(args.r17_dir / f"r17_{name}.step")[0] for name in ("diametric_ring", "bonded_hub")}
    cable = {name: read_servo(args.r15_dir / f"r15_{name}.step")[0]
             for name in ("pigtail_envelope", "plug_external_envelope")}
    chassis = read_servo(args.r7_report.with_name("r7_chassis.step"))[0]
    inventory = [inventory_part("chassis", 0, model.root, chassis)]
    for leg, (yaw, pitch, mount) in enumerate(zip(model.active[::2], model.active[1::2], encoders["mounting"], strict=True), 1):
        if mount["leg"] != leg or mount["trials"][-1]["hits"]:
            raise ValueError("An encoder mounting position was not verified for this leg")
        base = {p.name: p.shape for p in stock if p.leg == leg and p.frame in (yaw.name, yaw.child)}
        drive = build_yaw_leg(base, args.r11_dir, args.r12_dir, args.r13_dir, r12, r13, leg)
        inventory.extend(inventory_part(name, leg, yaw.child if name in drive.rotating else yaw.name, shape)
                         for name, shape in drive.solids.items() if name != mount["replaces"])
        reader_rotation = yaw_rotation(np.deg2rad(mount["reader_phase_deg"]))
        inventory.extend(inventory_part(name, leg, yaw.name, placed(shape, reader_rotation, np.zeros(3)))
                         for name, shape in reader.items())
        inventory.extend(inventory_part(name, leg, yaw.child, shape) for name, shape in (cable | rotor).items())
        inventory.extend(inventory_part(name, leg, pitch.name, shape) for name, shape in upper)
        inventory.extend(inventory_part(name, leg, pitch.child, shape) for name, shape in lower.items())
        inventory.append(inventory_part(FOOT_NAME, leg, pitch.child, foot, density=AL_7075))
        print(f"R18 leg {leg} assembled", flush=True)
    spec["r17_report_sha256"] = hashlib.sha256(encoder_path.read_bytes()).hexdigest()
    spec["r17_mass_baseline"] = encoders["mass"]
    return inventory, spec


def approach_halfspaces(model: RobotModel, parts: list[Part], home: ForwardResult) -> list[dict]:
    """Certify the axial approach of two neutral machines at arbitrary opposed twist."""
    rows = []
    for index, dock in enumerate(model.docks, 1):
        port = frame_at(home, dock.child)
        outward = port.rotation[:, 2]
        protrusions = []
        for part in parts:
            box = posed_box(part, frame_at(home, part.frame))
            extent = (box.center - port.position * 1000) @ outward + abs(outward @ box.axes) @ box.half
            protrusions.append((float(extent), part))
        intended = [v for v, p in protrusions if p.name == FOOT_NAME and p.leg == index]
        blocking, feature = max(((v, p) for v, p in protrusions if p.name != FOOT_NAME or p.leg != index),
                                key=lambda row: row[0])
        if not np.allclose(intended, [0.], atol=1e-5, rtol=0) or blocking >= 0.:
            raise ValueError(f"Port {index} does not admit the neutral axial approach")
        rows.append({"port": index, "clearance_behind_own_face_mm": -blocking, "next_part": feature.name,
                     "next_part_leg": feature.leg})
    return rows


def foot_sweep(model: RobotModel, parts: list[Part]) -> dict:
    """Probe whole-robot poses against the new foot, with exact solids for all box candidates."""
    fold = np.deg2rad(FOLDED_POSE_DEG)
    perturbations = np.deg2rad(.75) * np.vstack((np.eye(8), -np.eye(8)))
    random, bounds = sample_angles(model, 512, 82)
    endpoints = np.zeros((16, 8))
    endpoints[:, 1::2] = list(product(*bounds[1::2]))
    angles = np.vstack((np.zeros(8), fold, fold + perturbations, endpoints, random))
    poses = forward(model, angles)
    boxes = [posed_box(part, frame_at(poses, part.frame)) for part in parts]
    checks, contacts = 0, []
    for i, j in combinations(range(len(parts)), 2):
        a, b = parts[i], parts[j]
        if FOOT_NAME not in {a.name, b.name} or a.leg == b.leg:
            continue
        first, second = boxes[i], boxes[j]
        extents = abs(first.axes) @ first.half + abs(second.axes) @ second.half
        candidates = np.flatnonzero(np.all(abs(first.center - second.center) <= extents + 1e-6, axis=1))
        for entry in candidates:
            def pose(part: Part) -> Poses:
                pose_ = frame_at(poses, part.frame)
                return Poses(pose_.position[entry], pose_.rotation[entry])

            pa, pb = pose(a), pose(b)
            if gap(posed_box(a, pa), posed_box(b, pb)) > 1e-6:
                continue
            sa, sb = posed_solid(a, pa), posed_solid(b, pb)
            checks += 1
            common = shared_volume(sa, sb)
            if common > CONTACT_TOL_MM3:
                contacts.append({"sample": int(entry), "parts": [[a.leg, a.name], [b.leg, b.name]],
                                 "intersection_mm3": common, "joints_deg": np.rad2deg(angles[entry]).tolist()})
    history = forward(model, fold)
    critical = [(a, b) for a, b in combinations(parts, 2)
                if {a.leg, b.leg} == {1, 4} and FOOT_NAME in {a.name, b.name}
                and a.frame in {joint.child for joint in model.active[1::2]}
                and b.frame in {joint.child for joint in model.active[1::2]}]
    measured = [(gap_mm(posed_solid(a, frame_at(history, a.frame)), posed_solid(b, frame_at(history, b.frame))),
                 [a.leg, a.name, b.leg, b.name]) for a, b in critical]
    distance, pair = min(measured)
    return {"sample_count": len(angles), "solid_checks": checks, "positive_intersections": contacts,
            "historical_fold_nearest_distal_foot_pair": pair, "historical_fold_gap_mm": distance}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "r10-dir", "r11-dir", "r12-dir", "r13-dir", "r15-dir", "r17-dir",
                 "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    model, r3, r7 = input_reports(args.urdf, args.r3_report, args.r7_report, args.motor_step, args.pitch_step)
    parts, design = make_inventory(args, model, r3, r7)
    home = forward(model, np.zeros(len(model.active)))
    approach = approach_halfspaces(model, parts, home)
    sweep = foot_sweep(model, parts)
    feet = [part for part in parts if part.name == FOOT_NAME]
    mass = sum(part.mass_g for part in feet)
    baseline = design.pop("r17_mass_baseline")
    report = {"design": design, "same_leg_installation": "nominal dry fit", "axial_approach_per_port": approach,
              "nominal_dock_radii_mm": (np.linalg.norm(home.connectors.position, axis=-1) * 1000).tolist(),
              "foot_pose_screen": sweep, "mass": {
                  "foot_mass_g": feet[0].mass_g, "four_feet_g": mass, "nylon_cradles_g": baseline["nylon_chassis_budget_g"] + mass,
                  "aluminum_cradles_g": baseline["aluminum_cradles_budget_g"] + mass,
              }, "physical_measurements": "pending"}
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "r18_foot_datum.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    write_step(args.output / "r18_datum_foot.step", [feet[0].shape])
    write_step(args.output / "r18_four_leg_datum_assembly.step", [posed_solid(p, frame_at(home, p.frame)) for p in parts])


if __name__ == "__main__":
    main()
