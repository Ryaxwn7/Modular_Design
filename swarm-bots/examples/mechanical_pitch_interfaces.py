"""Check a doweled CF12-6 horn drive and captive-flange Pitch bearing seats."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Builder
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Compound, TopoDS_Shape

from examples.mechanical_chassis import check_neutral
from examples.mechanical_integration import (
    ALUMINUM,
    CONTACT_TOL_MM3,
    NYLON,
    STEEL,
    assembly_contacts,
    fixed_mount_sweep,
    frame_at,
    inventory_part,
    mass_ledger,
    own_pitch_sweep,
    require_one_solid,
)
from examples.mechanical_packaging import input_reports, load_r7
from examples.mechanical_pitch_retention import (
    BACKLASH,
    GEAR_AXES,
    GEAR_CENTER,
    GEAR_FACE,
    GEAR_SHOULDER,
    MODULE,
    REPLACED,
    TEETH,
    Y_AXIS,
    lateral_cylinder_envelope,
    torque_parts,
    wire_gear,
)
from examples.mechanical_pitch_support import PART_NAMES, make_parts
from examples.mechanical_single_leg import annulus, cylinder, placed, shared_volume, write_step
from examples.mechanical_yaw_bench import extrude, outline
from examples.mechanical_yaw_carrier import combine, shape_metrics
from swarmbots.design_analysis.collision import FOLDED_POSE_DEG
from swarmbots.design_analysis.kinematics import ForwardResult, forward
from swarmbots.design_analysis.model import RobotModel

HORN_FACE = 14.30
HORN_PLATE_END = 15.40
PIN_RADIUS = 0.75
PIN_X = 4.25
PILOT_Z = GEAR_CENTER
SCREW_SEAT = 16.60
FLANGE_WIDTH = 0.60
RETAINER_WIDTH = 0.55
FLANGE_POCKET = 0.62
BEARING_SEATS = (("drive", 19.25, 22.25, 5.0, 8.63, 6.4, 1, 6.55, -2.15),
                 ("support", -15.30, -17.30, 4.0, 6.95, 5.8, -1, 5.55, -1.65))


def along_y(radius: float, first: float, last: float, x: float = 0.0, z: float = 0.0) -> TopoDS_Shape:
    return cylinder((x, min(first, last), z), Y_AXIS, radius, abs(last - first))


def compound(shapes: list[TopoDS_Shape]) -> TopoDS_Shape:
    builder = BRep_Builder()
    result = TopoDS_Compound()
    builder.MakeCompound(result)
    for shape in shapes:
        builder.Add(result, shape)
    return result


def horn_mount_centers(horn: TopoDS_Shape) -> set[tuple[float, float]]:
    centers = set()
    faces = TopExp_Explorer(horn, TopAbs_FACE)
    while faces.More():
        surface = BRepAdaptor_Surface(TopoDS.Face_s(faces.Current()))
        if surface.GetType() == GeomAbs_Cylinder:
            face = surface.Cylinder()
            if abs(face.Radius() - 0.8) < 1e-5:
                x, _, z = face.Axis().Location().Coord()
                centers.add((round(x, 4), round(z, 4)))
        faces.Next()
    return centers


def drill_horn(servo: TopoDS_Shape) -> tuple[TopoDS_Shape, TopoDS_Shape, list[tuple[float, float]]]:
    solids = TopExp_Explorer(servo, TopAbs_SOLID)
    fixed = []
    horns = []
    while solids.More():
        solid = solids.Current()
        centers = horn_mount_centers(solid)
        if len(centers) == 8 and (6.0, PILOT_Z) in centers:
            bounds = Bnd_Box()
            BRepBndLib.AddOptimal_s(solid, bounds, False, False)
            if abs(bounds.Get()[4] - HORN_FACE) < 1e-5:
                horns.append((solid, centers))
                solids.Next()
                continue
        fixed.append(solid)
        solids.Next()
    if len(horns) != 1:
        raise ValueError("Expected one positive-Y CF12-6 horn at the reviewed mounting datum")
    horn, centers = horns[0]
    for x in (-PIN_X, PIN_X):
        horn = combine(horn, along_y(0.77, 11.40, HORN_FACE + 0.01, x, PILOT_Z), cut=True)
    return compound(fixed), horn, sorted(centers)


def driver_parts(servo: TopoDS_Shape) -> tuple[dict[str, TopoDS_Shape], list[tuple[float, float]]]:
    bare_servo, horn, factory_holes = drill_horn(servo)
    raw = extrude(outline(TEETH, 0, BACKLASH, module=MODULE), GEAR_FACE[0], GEAR_FACE[1] - GEAR_FACE[0])
    gear = placed(raw, GEAR_AXES, np.array([0., 0., PILOT_Z]))
    gear = combine(gear, along_y(3.45, HORN_PLATE_END - 0.02, GEAR_FACE[0] + 0.02, z=PILOT_Z))
    gear = combine(gear, along_y(5.35, HORN_FACE, HORN_PLATE_END, z=PILOT_Z))
    gear = combine(gear, along_y(2.58, HORN_FACE - 0.01, 15.25, z=PILOT_Z), cut=True)
    gear = combine(gear, along_y(1.40, 15.22, SCREW_SEAT + 0.01, z=PILOT_Z), cut=True)
    gear = combine(gear, along_y(2.35, SCREW_SEAT, GEAR_FACE[1] + 0.01, z=PILOT_Z), cut=True)
    pins = {}
    for label, x in (("left", -PIN_X), ("right", PIN_X)):
        gear = combine(gear, along_y(PIN_RADIUS, HORN_FACE - 0.01, HORN_PLATE_END + 0.01, x, PILOT_Z), cut=True)
        pins[f"pitch_horn_{label}_pin"] = along_y(PIN_RADIUS, 12.40, HORN_PLATE_END, x, PILOT_Z)
    # The smooth screw envelope seats on the counterbore. The OEM STEP already includes the shaft bore.
    screw = combine(along_y(1.25, SCREW_SEAT - 6, SCREW_SEAT + 0.01, z=PILOT_Z),
                    along_y(2.25, SCREW_SEAT, SCREW_SEAT + 2.50, z=PILOT_Z))
    return {"pitch_servo": bare_servo, "pitch_drilled_horn": horn, "pinion_blank": gear,
            "pitch_horn_screw": screw, **pins}, factory_holes


def bearing_retention(yoke: TopoDS_Shape) -> tuple[TopoDS_Shape, dict[str, TopoDS_Shape]]:
    parts = {}
    for label, inner, outer, radius, _, _, sign, screw_x, screw_z in BEARING_SEATS:
        flange = radius + 0.60
        cap_outer = flange + 0.10
        cap_inner = radius + 0.12
        cap_face = inner - sign * RETAINER_WIDTH
        cap = along_y(cap_outer, cap_face, inner)
        for side, x in (("left", -screw_x), ("right", screw_x)):
            yoke = combine(yoke, along_y(1.61, inner, outer, x, screw_z))
            cap = combine(cap, along_y(1.60, cap_face, inner, x, screw_z))
            yoke = combine(yoke, along_y(0.80, inner - sign * 0.02, inner + sign * 1.97, x, screw_z), cut=True)
            cap = combine(cap, along_y(0.86, cap_face - sign * 0.01, inner + sign * 0.01, x, screw_z), cut=True)
            screw = combine(along_y(0.80, cap_face - sign * 0.01, cap_face + sign * 2.50, x, screw_z),
                            along_y(1.50, cap_face, cap_face - sign * 1.60, x, screw_z))
            parts[f"pitch_{label}_cap_{side}_screw"] = screw
        yoke = combine(yoke, along_y(flange + 0.05, inner - sign * 0.02, inner + sign * FLANGE_POCKET), cut=True)
        # Preserve the existing bearing mouth beneath the added screw bosses.
        yoke = combine(yoke, along_y(radius, inner, outer + sign * 0.01), cut=True)
        cap = combine(cap, along_y(cap_inner, cap_face - sign * 0.02, inner + sign * 0.02), cut=True)
        if sign == 1:
            cap = combine(cap, along_y(5.15, cap_face - 0.01, inner + 0.01, z=PILOT_Z), cut=True)
        parts[f"pitch_{label}_cap"] = cap
        bearing = combine(along_y(radius, inner, outer), along_y(flange, inner, inner + sign * FLANGE_WIDTH))
        parts[f"{label}_bearing"] = combine(bearing, along_y(2.50, inner - sign * 0.02, outer + sign * 0.02), cut=True)
    return yoke, parts


def volume_checks(shapes: dict[str, TopoDS_Shape], paths: list[tuple[str, TopoDS_Shape, tuple[str, ...]]]) -> dict:
    report = {}
    for label, envelope, names in paths:
        overlap = {name: shared_volume(envelope, shapes[name]) for name in names}
        report[label] = {"intersection_mm3": overlap,
                         "passes": all(value <= CONTACT_TOL_MM3 for value in overlap.values())}
    return report


def local_checks(shapes: dict[str, TopoDS_Shape]) -> dict:
    fixed_and_lower = ("pitch_yoke", "pitch_servo", "pitch_fork", "driven_blank", "pitch_drive_stub_shaft",
                       "pitch_gear_retaining_ring", "drive_bearing", "support_bearing", "pitch_drive_key_sleeve",
                       "pitch_drive_cap", "pitch_support_cap")
    plate = annulus((0, HORN_FACE, PILOT_Z), Y_AXIS, 5.35, 2.58, HORN_PLATE_END - HORN_FACE)
    plate = combine(plate, annulus((0, 15.25, PILOT_Z), Y_AXIS, 2.59, 1.40, HORN_PLATE_END - 15.25))
    installed_early = ("pitch_yoke", "pitch_fork", "drive_bearing", "support_bearing", "pitch_drive_cap", "pitch_support_cap",
                       "pitch_drive_cap_left_screw", "pitch_drive_cap_right_screw", "pitch_support_cap_left_screw",
                       "pitch_support_cap_right_screw")
    # Approach above the cap screws, lower to the shaft axis, then seat through the cap bore.
    gear_install_offset = 0.8
    gear_entry_faces = (GEAR_FACE[0] - gear_install_offset, GEAR_SHOULDER - gear_install_offset)
    entry_height = 8.0
    gear_entry = placed(lateral_cylinder_envelope(5.0, gear_entry_faces, 30), np.eye(3), np.array([0., 0., entry_height]))
    rotate_to_z = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]])
    gear_lowering = placed(lateral_cylinder_envelope(5.0, gear_entry_faces, entry_height), rotate_to_z, np.zeros(3))
    gear_seating = combine(along_y(5.0, GEAR_FACE[0] - gear_install_offset, GEAR_FACE[1]),
                           along_y(3.1, GEAR_FACE[1] - 0.02, GEAR_SHOULDER))
    paths = [
        ("stock_horn_face_rotation", along_y(8.00, 11.80, HORN_FACE, z=PILOT_Z),
         tuple(name for name in fixed_and_lower if name != "pitch_servo")),
        ("horn_dowel_plate_rotation", plate, fixed_and_lower),
        ("pinion_neck_rotation", along_y(3.45, HORN_PLATE_END, GEAR_FACE[0], z=PILOT_Z), fixed_and_lower),
        ("pinion_od_at_bearing_retainers", along_y(5.00, *GEAR_FACE, z=PILOT_Z),
         ("pitch_drive_cap", "pitch_drive_cap_left_screw", "pitch_drive_cap_right_screw")),
        ("driven_gear_side_approach_above_screws", gear_entry, installed_early),
        ("driven_gear_lowered_to_axis", gear_lowering, installed_early),
        ("driven_gear_axial_seating", gear_seating, installed_early),
    ]
    for label, inner, _, radius, _, _, sign, screw_x, screw_z in BEARING_SEATS:
        cap_face = inner - sign * RETAINER_WIDTH
        clearance = ("pitch_yoke", "pitch_fork")
        last = inner + sign * FLANGE_WIDTH
        paths.append((f"{label}_flange_insertion", along_y(radius + 0.60, inner - sign * 4.0, last), clearance))
        for side, x in (("left", -screw_x), ("right", screw_x)):
            paths.append((f"{label}_{side}_driver_before_servo", along_y(1.30, cap_face - sign * 8.0,
                          cap_face - sign * 1.60, x, screw_z), ("pitch_yoke", "pitch_fork", f"pitch_{label}_cap")))
    return volume_checks(shapes, paths)


def fastener_access(shapes: dict[str, TopoDS_Shape]) -> dict:
    fixed = ("pitch_yoke", "pitch_servo", "pinion_blank", "pitch_drilled_horn", "pitch_drive_cap", "pitch_support_cap")
    moving = ("pitch_fork", "pitch_drive_stub_shaft", "pitch_support_stub_shaft", "pitch_drive_key_sleeve",
              "pitch_drive_cross_pin", "pitch_support_cross_pin", "driven_blank", "pitch_gear_retaining_ring")
    head_path = along_y(2.25, SCREW_SEAT, 32.0, z=PILOT_Z)
    clear_angles = []
    for angle in range(-120, 121, 5):
        cosine, sine = np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))
        rotation = np.array([[cosine, 0, sine], [0, 1, 0], [-sine, 0, cosine]])
        if all(shared_volume(head_path, placed(shapes[name], rotation, np.zeros(3))) <= CONTACT_TOL_MM3 for name in moving):
            clear_angles.append(angle)
    row = volume_checks(shapes, [("fixed", head_path, fixed)])["fixed"]
    return {"center_screw_head_access_pitch_deg": clear_angles, "fixed_path": row,
            "passes": bool(clear_angles) and row["passes"]}


def flange_stops(shapes: dict[str, TopoDS_Shape]) -> dict:
    result = {}
    for name, _, _, _, shoulder, inner_ring, sign, _, _ in BEARING_SEATS:
        bearing = shapes[f"{name}_bearing"]
        cap = shapes[f"pitch_{name}_cap"]
        rows = []
        for shift in (-0.05, -0.03, -0.02, 0.0, 0.02, 0.03, 0.05):
            offset = placed(bearing, np.eye(3), np.array([0., sign * shift, 0.]))
            rows.append({"shift_away_from_cap_mm": shift, "cap_overlap_mm3": shared_volume(offset, cap),
                         "housing_overlap_mm3": shared_volume(offset, shapes["pitch_yoke"])})
        result[name] = {"outer_ring_reference_diameter_mm": shoulder, "inner_ring_reference_diameter_mm": inner_ring,
                        "verification": rows}
    return result


def mass_change(robot: RobotModel, neutral: ForwardResult, shapes: dict[str, TopoDS_Shape],
                baseline_shapes: dict[str, TopoDS_Shape], baseline: dict, bearing_reserve: float) -> dict:
    accounted = {name: shape_metrics(shape, ALUMINUM if name == "pitch_yoke" else STEEL)
                 for name, shape in shapes.items() if name not in {"pitch_servo", "pitch_drilled_horn"}}
    replaced = {name: shape_metrics(baseline_shapes[name], density)
                for name, density in (("pitch_yoke", ALUMINUM), ("pinion_blank", STEEL))}
    delta_g, delta_moment = 0.0, np.zeros(3)
    new_bearings = 0.0
    for name, (mass, center) in accounted.items():
        if name in {"drive_bearing", "support_bearing"}:
            new_bearings += mass
            continue
        before_mass, before_center = replaced.get(name, (0.0, np.zeros(3)))
        change = mass - before_mass
        local_moment = mass * np.asarray(center) - before_mass * np.asarray(before_center)
        for pitch in robot.active[1::2]:
            pose = frame_at(neutral, pitch.name)
            delta_moment += pose.rotation @ local_moment + change * pose.position * 1000
            delta_g += change
    subtotal = baseline["subtotal_g"] + delta_g
    center = (baseline["subtotal_g"] * np.asarray(baseline["subtotal_com_mm"]) + delta_moment) / subtotal
    after_reserves = baseline["after_bearing_reserves_g"] + delta_g + 4 * new_bearings - bearing_reserve
    return {"added_mass_g": delta_g, "subtotal_g": subtotal, "subtotal_com_mm": center.tolist(),
            "yoke_delta_per_leg_g": accounted["pitch_yoke"][0] - replaced["pitch_yoke"][0],
            "pinion_delta_per_leg_g": accounted["pinion_blank"][0] - replaced["pinion_blank"][0],
            "new_per_leg_part_masses_g": {name: p[0] for name, p in accounted.items() if name not in replaced},
            "after_bearing_reserves_g": after_reserves, "left_to_300_g": 300 - after_reserves}


def analyze(urdf: Path, r3_report: Path, r7_report: Path, r9_report: Path, motor_step: Path,
            pitch_step: Path, output: Path, local_only: bool) -> None:
    robot, r3, r7 = input_reports(urdf, r3_report, r7_report, motor_step, pitch_step)
    r9 = json.loads(r9_report.read_text(encoding="utf-8"))
    initial, chassis = load_r7(robot, r3, r7, motor_step, pitch_step)
    r8, bearing_reserve = make_parts(robot, initial, pitch_step)
    old = [p for p in initial if p.name not in PART_NAMES] + r8
    context = {p.name: p.shape for p in old if p.leg == 1}
    r9_torque = torque_parts(context["pitch_fork"])
    pinion, driven, _ = wire_gear()
    r9_torque.update(pinion_blank=pinion, driven_blank=driven)
    shapes, holes = driver_parts(context["pitch_servo"])
    yoke, retention = bearing_retention(context["pitch_yoke"])
    shapes.update(retention, pitch_yoke=yoke)
    for name, shape in shapes.items():
        if name != "pitch_servo":
            require_one_solid(shape, name)
    local = context | r9_torque | shapes
    paths = local_checks(local)
    output.mkdir(parents=True, exist_ok=True)
    write_step(output / "r10_pitch_module.step", list(local[name] for name in dict.fromkeys((*r9_torque, *shapes))))
    for name, shape in shapes.items():
        if name != "pitch_servo":
            write_step(output / f"r10_{name}.step", [shape])

    zero = np.zeros(8)
    neutral = forward(robot, zero)
    mass = mass_change(robot, neutral, shapes, context | {"pinion_blank": pinion}, r9["known_mass"], bearing_reserve)
    report = {"r9_sha256": hashlib.sha256(r9_report.read_bytes()).hexdigest(), "factory_horn_holes_mm": holes,
              "local_paths": paths, "center_screw_access": fastener_access(local), "bearing_outer_ring_stops": flange_stops(local),
              "mass": mass}
    if not local_only:
        add_names = shapes.keys() | r9_torque.keys()
        replaced = REPLACED | set(shapes)
        additions = []
        stock_interface = compound([local[name] for name in ("pitch_servo", "pitch_drilled_horn", "pitch_horn_screw")])
        for leg, pitch in enumerate(robot.active[1::2], 1):
            for name in sorted(add_names):
                moving = name in r9_torque and name != "pinion_blank"
                frame = pitch.child if moving else pitch.name
                density = NYLON if name == "pitch_fork" else ALUMINUM if name == "pitch_yoke" else STEEL
                # CAD of the mating output and stock horn includes intentional overlapping interface geometry.
                if name in {"pitch_drilled_horn", "pitch_horn_screw"}:
                    continue
                collision_shape = stock_interface if name == "pitch_servo" else local[name]
                additions.append(inventory_part(name, leg, frame, collision_shape,
                                                density=None if name == "pitch_servo" else density,
                                                mass_g=21 if name == "pitch_servo" else None))
        drives = [part for part in old if part.name not in replaced] + additions
        fixed = [part for part in drives if part.frame in {joint.name for joint in robot.active[::2]}] + chassis
        report.update(neutral=assembly_contacts(drives, neutral), own_pitch=own_pitch_sweep(robot, drives),
                      chassis_neutral=check_neutral(chassis, additions, neutral),
                      fixed_sweep=fixed_mount_sweep(robot, additions, fixed_parts=fixed),
                      historical_fold=assembly_contacts(drives, forward(robot, np.deg2rad(FOLDED_POSE_DEG)), cross_leg_only=True),
                      drive_pose_mass=mass_ledger(robot, drives, zero))
    (output / "r10_pitch_interfaces.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "r9-report", "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--local-only", action="store_true", help="Only check the single-leg assembly paths")
    args = parser.parse_args()
    analyze(args.urdf, args.r3_report, args.r7_report, args.r9_report, args.motor_step, args.pitch_step,
            args.output, args.local_only)


if __name__ == "__main__":
    main()
