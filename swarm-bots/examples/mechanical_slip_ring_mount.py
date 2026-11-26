"""Fit a removable MMC118 cartridge, torque coupling and lead restraints around R12."""

from __future__ import annotations

import argparse
import hashlib
import json
from itertools import combinations
from pathlib import Path

import numpy as np
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe
from OCP.GC import GC_MakeArcOfCircle
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_Ax2, gp_Circ, gp_Dir, gp_Pnt

from examples.mechanical_cad_screen import read_servo, yaw_rotation
from examples.mechanical_chassis import SLIP_RING_FACE_MM, SLIP_RING_LENGTH_MM
from examples.mechanical_integration import NYLON, STEEL, Part, frame_at, inventory_part, require_one_solid
from examples.mechanical_packaging import input_reports, load_r7
from examples.mechanical_pitch_transfer import pitch_module
from examples.mechanical_single_leg import annulus, block, cylinder, placed, shared_volume, write_step
from examples.mechanical_yaw_retention import (
    BOTTOM_FACE, BOTTOM_TRAVEL, CAP_SCREW_RADIUS, CAP_WIDTH, axial, bounding_check,
    gap_mm, indexed_shapes, pitch_motion_retention, points, sleeve,
)
from examples.mechanical_yaw_carrier import combine, shape_metrics
from swarmbots.design_analysis.kinematics import ForwardResult, Poses, forward
from swarmbots.design_analysis.model import RobotModel

SLIP_RING_SHIFT = 0.40
ROTOR_FACE = SLIP_RING_FACE_MM + SLIP_RING_SHIFT
STATOR_END = ROTOR_FACE - SLIP_RING_LENGTH_MM
CLAMP_LAND = (-14.35, -11.55)
CAP_BOTTOM = BOTTOM_FACE - BOTTOM_TRAVEL - CAP_WIDTH
TAB_THICKNESS = 1.0
BUNDLE_RADIUS = 1.10
STATOR_BUNDLE_RADIUS = 0.85
ROTOR_END = ROTOR_FACE + 2.0
SHAFT_TO_PITCH_MM = 20.60
SLEEVE_DENSITY = 0.00120
STATOR_BEND_RADIUS = 3.0
ROTOR_BEND_RADIUS = 3.6
STATOR_ROUTES = ((180., 4.50), (0., 3.75), (260., 2.50), (100., 2.50))


def direction(clock: float) -> np.ndarray:
    return np.array([np.cos(np.deg2rad(clock)), np.sin(np.deg2rad(clock)), 0.])


def rod(first: np.ndarray, last: np.ndarray, radius: float) -> TopoDS_Shape:
    displacement = last - first
    length = np.linalg.norm(displacement)
    return cylinder(tuple(first), tuple(displacement / length), radius, float(length))


def bend(start_z: float, arc_z: float, radius: float, out: float, clock: float, bundle: float) -> TopoDS_Shape:
    radial = direction(clock)
    sign = np.sign(arc_z - start_z)
    tangent = np.array([0., 0., sign])
    start = np.array([0., 0., start_z])
    arc_start = np.array([0., 0., arc_z])
    middle = arc_start + radius * (radial * (1 - np.sqrt(0.5)) + tangent * np.sqrt(0.5))
    arc_end = arc_start + radius * (radial + tangent)
    tip = arc_end + out * radial
    spine = BRepBuilderAPI_MakeWire()
    spine.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(*start), gp_Pnt(*arc_start)).Edge())
    arc = GC_MakeArcOfCircle(gp_Pnt(*arc_start), gp_Pnt(*middle), gp_Pnt(*arc_end)).Value()
    spine.Add(BRepBuilderAPI_MakeEdge(arc).Edge())
    spine.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(*arc_end), gp_Pnt(*tip)).Edge())
    rim = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(*start), gp_Dir(*tangent)), bundle)).Edge()
    face = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(rim).Wire()).Face()
    sweep = BRepOffsetAPI_MakePipe(spine.Wire(), face)
    if not sweep.IsDone():
        raise RuntimeError("Wire envelope sweep failed")
    return sweep.Shape()


def mount_parts(clock: float, fastener_clock: float, *, bend_radius: float = STATOR_BEND_RADIUS,
                initial_straight: float = 0.08, core_relief: bool = False) -> dict[str, TopoDS_Shape]:
    land = sleeve(3.62, 3.065, *CLAMP_LAND)
    hardware = {}
    for index, xy in enumerate(points(CAP_SCREW_RADIUS, (fastener_clock, fastener_clock + 180.)), 1):
        tab_floor = CAP_BOTTOM - TAB_THICKNESS
        tab = axial(1.55, tab_floor, CAP_BOTTOM, xy)
        lead = np.array([*xy, CAP_BOTTOM - 0.50])
        to_collar = np.array([0.39 * xy[0], 0.39 * xy[1], -12.55])
        land = combine(combine(land, tab), rod(lead, to_collar, 0.73))
        # Keep the diagonal rib out of the head and screwdriver approach.
        land = combine(land, axial(1.62, tab_floor - 3.0, tab_floor, xy), cut=True)
        # The 1 mm tab plus 4 mm screw preserves R12's installed thread depth.
        hardware[f"carrier_screw_{index}"] = combine(axial(1.50, tab_floor - 1., tab_floor, xy),
                                                     axial(0.80, tab_floor - 0.005, tab_floor + 4., xy))
    land = combine(land, axial(0.88, CAP_BOTTOM - 1.90, CAP_BOTTOM + 0.34,
                              points(CAP_SCREW_RADIUS, (fastener_clock,))[0]), cut=True)
    land = combine(land, axial(0.88, CAP_BOTTOM - 1.90, CAP_BOTTOM + 0.34,
                              points(CAP_SCREW_RADIUS, (fastener_clock + 180.,))[0]), cut=True)
    land = combine(land, axial(3.065, -14.40, -10.74), cut=True)
    radial = direction(clock)
    exit_z = STATOR_END - initial_straight - bend_radius
    clip_center = bend_radius + (1.25 if bend_radius <= 3.0 else 1.65)
    rise = np.array([0., 0., 1.])
    clamp = annulus(tuple((clip_center - 0.6) * radial + exit_z * rise), tuple(radial), 1.38, 0.93, 1.20)
    wire = bend(STATOR_END, STATOR_END - initial_straight, bend_radius, 3.30, clock, STATOR_BUNDLE_RADIUS)
    if core_relief:
        # Leg 1 passes the central chassis ring. Support this clip from the underside of that ring.
        xy = tuple(clip_center * radial[:2])
        hardware["stator_relief_clip"] = combine(clamp, axial(0.78, exit_z + 1.0, -23.75, xy))
        carrier = land
    else:
        first = 3.53 * radial + np.array([0., 0., -13.60])
        waypoint = 3.61 * radial + np.array([0., 0., -21.5])
        last = clip_center * radial + (exit_z + 1.12) * rise
        rail = combine(combine(rod(first, waypoint, 0.52), rod(waypoint, last, 0.52)), clamp)
        rail = combine(rail, axial(3.04, STATOR_END - 0.01, -10.70), cut=True)
        carrier = combine(land, combine(rail, wire, cut=True))
    return {"fixed_carrier": carrier, "stator_wire_envelope": wire, **hardware}


def rotor_parts(clock: float, arc_z: float) -> dict[str, TopoDS_Shape]:
    adapter = sleeve(2.47, 1.16, -9.93 + SLIP_RING_SHIFT, -8.43 + SLIP_RING_SHIFT)
    wire = bend(ROTOR_END, arc_z, ROTOR_BEND_RADIUS, 3.20, clock, BUNDLE_RADIUS)
    z = arc_z + ROTOR_BEND_RADIUS
    mount = block(np.array([5.55, 0., (17.10 + z + 1.30) / 2]), np.array([1.15, 1.43, (z + 1.30 - 17.10) / 2]))
    mount = combine(mount, cylinder((4.36, 0., z), (1, 0, 0), 1.17, 2.40), cut=True)
    mount = combine(mount, block(np.array([5.55, 0., z + 0.90]), np.array([1.20, 0.54, 0.90])), cut=True)
    mount = placed(mount, yaw_rotation(np.deg2rad(clock)), np.zeros(3))
    return {"compliant_rotor_coupling": adapter, "rotor_wire_envelope": wire, "rotor_lead_clip": mount}


def to_frame(shape: TopoDS_Shape, origin: Poses, destination: Poses) -> TopoDS_Shape:
    rotation = destination.rotation.T @ origin.rotation
    offset = destination.rotation.T @ (origin.position - destination.position) * 1000
    return placed(shape, rotation, offset)


def rotor_route(spindle: TopoDS_Shape, pitch_step: Path, r11_dir: Path, r9_dir: Path) -> tuple[dict, dict]:
    yoke = placed(read_servo(r11_dir / "r11_pitch_yoke.step")[0], np.eye(3), np.array([0., 0., SHAFT_TO_PITCH_MM]))
    upper, _, _ = pitch_module(*read_servo(pitch_step), 9)
    servo = placed(upper[0].shape, np.eye(3), np.array([0., 0., SHAFT_TO_PITCH_MM]))
    fork = read_servo(r9_dir / "r9_pitch_fork.step")[0]
    base_obstacles = indexed_shapes({"pitch_yoke": yoke, "pitch_servo": servo, "yaw_spindle": spindle})
    trials = []
    for arc_z in (14.75, 14.50, 15.00, 15.25):
        for clock in (0., 180., 90., 270., 45., 135., 225., 315.):
            group = rotor_parts(clock, arc_z)
            hits = {k: bounding_check(s, base_obstacles) for k, s in group.items()}
            trials.append({"clock_deg": clock, "arc_start_z_mm": arc_z, "intersections": {k: v for k, v in hits.items() if v}})
            if any(hits.values()):
                continue
            moving_envelopes = indexed_shapes({k: placed(s, np.eye(3), np.array([0., 0., -SHAFT_TO_PITCH_MM]))
                                                 for k, s in group.items() if k in {"rotor_wire_envelope", "rotor_lead_clip"}})
            fork_hits = []
            for degrees in np.linspace(-120., 120., 97):
                angle = np.deg2rad(degrees)
                rotation = np.array([[np.cos(angle), 0., np.sin(angle)], [0., 1., 0.], [-np.sin(angle), 0., np.cos(angle)]])
                impacts = bounding_check(placed(fork, rotation, np.zeros(3)), moving_envelopes)
                if impacts:
                    fork_hits.append({"pitch_deg": float(degrees), "intersections": impacts})
            if not fork_hits:
                return group, {"clock_deg": clock, "arc_start_z_mm": arc_z, "pitch_fork_samples": 97,
                               "minimum_wire_to_shaft_mm": gap_mm(group["rotor_wire_envelope"], spindle),
                               "trials": trials}
            trials[-1]["fork_intersections"] = fork_hits
    raise ValueError(f"No rotor lead exit cleared the shaft, servo and fork: {trials}")


def stator_layout(robot: RobotModel, neutral: ForwardResult, parts: list[Part], chassis: list[Part],
                  r12_dir: Path, r12: dict) -> tuple[list, list]:
    yaws = [frame_at(neutral, j.name) for j in robot.active[::2]]
    known = [(f"{part.leg}_{part.name}", part.shape, frame_at(neutral, part.frame)) for part in parts + chassis
             if part.name not in {"cradle_inner", "cradle_outer", "stator_lead_reservation"}]
    for index, frame in enumerate(yaws, 1):
        for name in ("cradle_inner_cradle", "cradle_inner_cap", "cradle_outer_cradle", "cradle_outer_cap"):
            known.append((f"{index}_{name}", read_servo(r12_dir / f"r12_leg{index}_{name}.step")[0], frame))
    accepted, attempts = [], []
    for leg, (yaw, (clock, bend_radius)) in enumerate(zip(yaws, STATOR_ROUTES, strict=True), 1):
        obstacles = {name: to_frame(shape, pose, yaw) for name, shape, pose in known}
        for other, group in enumerate(accepted):
            obstacles.update({f"{other+1}_r13_{k}": to_frame(s, yaws[other], yaw) for k, s in group.items()})
        target = indexed_shapes(obstacles)
        clock_screws = r12["layouts"][leg - 1]["cradle_inner"]["clock_deg"]
        group = mount_parts(clock, clock_screws, bend_radius=bend_radius, core_relief=leg == 1)
        hits = {k: bounding_check(s, target) for k, s in group.items()}
        row = {"clock_deg": clock, "bend_radius_mm": bend_radius, "intersections": {k: v for k, v in hits.items() if v}}
        if any(hits.values()):
            raise ValueError(f"Fixed carrier and stator route interference on leg {leg}: {row}")
        accepted.append(group)
        attempts.append([row])
    return accepted, attempts


def stator_space_sensitivity(robot: RobotModel, neutral: ForwardResult) -> list[dict]:
    frames = [frame_at(neutral, joint.name) for joint in robot.active[::2]]
    body = axial(3.0, STATOR_END, ROTOR_FACE)
    capsules = [placed(body, f.rotation, f.position * 1000) for f in frames]
    core = sleeve(7.50, 3.25, 2.0, 6.0)
    rows = []
    for trial in (0.08, 0.20, 0.35, 0.50, 0.65, 0.80):
        wires = []
        for frame, (clock, radius) in zip(frames, STATOR_ROUTES, strict=True):
            curve = bend(STATOR_END, STATOR_END - trial, radius, 3.30, clock, STATOR_BUNDLE_RADIUS)
            wires.append(placed(curve, frame.rotation, frame.position * 1000))
        wire_gap = min(gap_mm(a, b) for a, b in combinations(wires, 2))
        solid_gap = min(gap_mm(wire, shape) for i, wire in enumerate(wires)
                        for shape in (*capsules[:i], *capsules[i+1:], core))
        rows.append({"straight_at_exit_mm": trial, "minimum_wire_pair_gap_mm": wire_gap,
                     "minimum_gap_to_other_capsule_or_center_ring_mm": solid_gap})
    return rows


def mass(robot: RobotModel, neutral: ForwardResult, stators: list, rotor: dict, r12: dict) -> dict:
    accounted_delta = 0.
    lead_and_capsule_reserve = 0.
    delta_moment = np.zeros(3)
    allocation = []
    for index, (joint, stator) in enumerate(zip(robot.active[::2], stators, strict=True), 1):
        contributions = {}
        for feature, shape in (stator | rotor).items():
            if feature.endswith("_wire_envelope"):
                continue
            density = STEEL if feature.startswith("carrier_screw") else SLEEVE_DENSITY if feature == "compliant_rotor_coupling" else NYLON
            part_g, center = shape_metrics(shape, density)
            moment = part_g * np.asarray(center)
            dmass = part_g
            if feature.startswith("carrier_screw"):
                # R12's screw preserves the upper tip plane. The extra millimeter is at the seating end.
                head_weight = np.pi * 1.5**2 * STEEL
                stem_weight = np.pi * 0.8**2 * 3.0 * STEEL
                dmass -= head_weight + stem_weight
                moment -= np.array([(head_weight + stem_weight) * center[0], (head_weight + stem_weight) * center[1],
                                    head_weight * (CAP_BOTTOM - 0.5) + stem_weight * (CAP_BOTTOM + 1.5)])
            pose = frame_at(neutral, joint.name if feature in stator else joint.child)
            delta_moment += dmass * pose.position * 1000 + pose.rotation @ moment
            accounted_delta += dmass
            contributions[feature] = dmass
        shaft_reduction = np.pi * (4.0**2 - 2.5**2) * SLIP_RING_SHIFT * 0.00280
        shaft_pose = frame_at(neutral, joint.child)
        delta_moment -= shaft_reduction * (shaft_pose.position * 1000 +
                                          shaft_pose.rotation @ [0., 0., -10. + SLIP_RING_SHIFT / 2])
        accounted_delta -= shaft_reduction
        contributions["yaw_spindle_trim"] = -shaft_reduction
        # Capsule excluding cut leads, trimmed copper and jacket, and soft inserts/adhesive allowance.
        lead_and_capsule_reserve += 1.50 + 6 * (80 + 60) * (0.0320 * 0.00896 + 0.25 * 0.00215) + 0.10
        allocation.append({"leg": index, "hardware_delta_g": contributions})
    subtotal = r12["subtotal_g"] + accounted_delta
    com = (r12["subtotal_g"] * np.asarray(r12["known_neutral_com_mm"]) + delta_moment) / subtotal
    total = r12["after_bearing_reserves_g"] + accounted_delta + lead_and_capsule_reserve
    return {"new_hardware_g": accounted_delta, "stator_and_leads_reserve_g": lead_and_capsule_reserve,
            "subtotal_g": subtotal, "neutral_com_mm": com.tolist(), "after_reserves_g": total,
            "left_to_300_g": 300 - total, "per_leg": allocation,
            "with_aluminum_cradles_after_reserves_g": total + r12["with_aluminum_cradles_after_reserves_g"] - r12["after_bearing_reserves_g"]}


def bench_screens() -> dict:
    drag_nmm = 25.0
    overlap_mm = min(1.5, 2.0 - ((-9.93) - SLIP_RING_FACE_MM) - 0.12)
    return {"coupling": {"drag_screen_nm": drag_nmm / 1000, "minimum_nose_overlap_mm_at_0p12_axial_shift": overlap_mm,
                         "average_rotor_joint_shear_mpa": drag_nmm / (2 * np.pi * 1.15**2 * overlap_mm),
                         "average_stator_joint_shear_mpa": drag_nmm / (2 * np.pi * 3.0**2 * (CLAMP_LAND[1] - CLAMP_LAND[0])),
                         "bare_axial_gap_mm": 0.35, "gap_at_axial_screen_mm": 0.35 - 0.12},
            "wire_current_screen": {"trimmed_lead_length_each_track_mm": 80 + 60, "gauge_awg": 32,
                                    "copper_ohm_at_20c": 0.01724 * 0.140 / 0.0320,
                                    "lead_only_drop_at_2a_v": 2 * 0.01724 * 0.140 / 0.0320,
                                    "highest_track_current_at_1p5a_for_pm20pct_ohms_a": 0.90,
                                    "highest_track_current_at_2a_for_pm20pct_ohms_a": 1.20}}


def analyze(urdf: Path, r3_report: Path, r7_report: Path, r9_dir: Path, r11_dir: Path, r12_dir: Path,
            motor_step: Path, pitch_step: Path, output: Path, r10_dir: Path | None = None) -> None:
    robot, r3, r7 = input_reports(urdf, r3_report, r7_report, motor_step, pitch_step)
    reference = r12_dir / "r12_yaw_retention.json"
    r12 = json.loads(reference.read_text(encoding="utf-8"))
    neutral = forward(robot, np.zeros(8))
    spindle = read_servo(r12_dir / "r12_flanged_spindle.step")[0]
    spindle = combine(spindle, axial(4.02, -10.02, -10.0 + SLIP_RING_SHIFT), cut=True)
    rotating, rotor_report = rotor_route(spindle, pitch_step, r11_dir, r9_dir)
    print("Rotor wire route checked", flush=True)
    parts, chassis = load_r7(robot, r3, r7, motor_step, pitch_step)
    parts = [inventory_part(part.name, part.leg, part.frame, placed(part.shape, np.eye(3), np.array([0., 0., SLIP_RING_SHIFT])))
             if part.name.startswith("mmc118_") else part for part in parts]
    stators, attempts = stator_layout(robot, neutral, parts, chassis, r12_dir, r12)
    output.mkdir(parents=True, exist_ok=True)
    groups = []
    reports = []
    for leg, yaw in enumerate(robot.active[::2], 1):
        pose = frame_at(neutral, yaw.name)
        groups.append({name: placed(shape, pose.rotation, pose.position * 1000) for name, shape in stators[leg - 1].items()})
        for name, shape in stators[leg - 1].items():
            require_one_solid(shape, name)
            if name in {"fixed_carrier", "stator_relief_clip"}:
                write_step(output / f"r13_{name}_leg{leg}.step", [shape])
    for name, shape in rotating.items():
        require_one_solid(shape, name)
    for a, b in combinations(range(4), 2):
        k = "stator_wire_envelope"
        reports.append({"legs": [a+1, b+1], "wire_gap_mm": gap_mm(groups[a][k], groups[b][k])})
    slide = axial(3.0, STATOR_END - 10., ROTOR_FACE)
    body = axial(3.0, STATOR_END, ROTOR_FACE)
    nose = axial(1.15, ROTOR_FACE, ROTOR_END)
    installed = [{"leg": n, "detached_axial_insertion_overlap_mm3": shared_volume(slide, group["fixed_carrier"]),
                  "body_to_carrier_nominal_gap_mm": gap_mm(body, group["fixed_carrier"]),
                  "stator_wire_to_its_carrier_overlap_mm3": shared_volume(group["stator_wire_envelope"], group["fixed_carrier"]),
                  "carrier_screw_head_overlap_mm3": {key: shared_volume(group[key], group["fixed_carrier"])
                                                       for key in ("carrier_screw_1", "carrier_screw_2")}}
                 for n, group in enumerate(stators, 1)]
    axial_checks = []
    for dz in (-0.12, 0., 0.12):
        shift = np.array([0., 0., dz])
        shifted_spindle = placed(spindle, np.eye(3), shift)
        shifted_coupler = placed(rotating["compliant_rotor_coupling"], np.eye(3), shift)
        axial_checks.append({"shaft_shift_mm": dz,
                             "body_to_shaft_gap_mm": gap_mm(body, shifted_spindle),
                             "nose_to_shaft_gap_mm": gap_mm(nose, shifted_spindle),
                             "coupler_to_body_overlap_mm3": shared_volume(shifted_coupler, body)})
    write_step(output / "r13_yaw_spindle.step", [spindle])
    for name in ("compliant_rotor_coupling", "rotor_lead_clip"):
        write_step(output / f"r13_{name}.step", [rotating[name]])
    write_step(output / "r13_single_leg_lead_hardware.step", [*stators[0].values(), *rotating.values(), spindle,
               *(p.shape for p in parts if p.leg == 1 and p.name in {"mmc118_body", "mmc118_rotor_nose"})])
    write_step(output / "r13_four_stator_harnesses.step", [shape for group in groups for shape in group.values()])
    report = {"r12_sha256": hashlib.sha256(reference.read_bytes()).hexdigest(), "rotor_route": rotor_report,
              "slip_ring_axial_shift_mm": SLIP_RING_SHIFT, "shaft_lead_end_z_mm": -10.0 + SLIP_RING_SHIFT,
              "stator_clock_tests": attempts, "stator_wire_separations": reports, "carrier_installation": installed,
              "slip_ring_to_spindle_axial_sweep": axial_checks,
              "stator_straight_length_sensitivity": stator_space_sensitivity(robot, neutral),
              "mass": mass(robot, neutral, stators, rotating, r12["mass"]), **bench_screens()}
    if r10_dir is not None:
        fixed_parts = [inventory_part(name, leg, yaw.name, shape)
                       for leg, (yaw, group) in enumerate(zip(robot.active[::2], stators, strict=True), 1)
                       for name, shape in group.items()]
        report["pitch_sweep_vs_stator_hardware"] = pitch_motion_retention(robot, pitch_step, r10_dir, r11_dir,
                                                                        fixed_parts=fixed_parts)
    (output / "r13_slip_ring_mount.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "r9-dir", "r11-dir", "r12-dir", "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--r10-dir", type=Path, help="Check the full R11 Pitch groups against the fixed stator hardware")
    args = parser.parse_args()
    analyze(args.urdf, args.r3_report, args.r7_report, args.r9_dir, args.r11_dir, args.r12_dir,
            args.motor_step, args.pitch_step, args.output, args.r10_dir)


if __name__ == "__main__":
    main()
