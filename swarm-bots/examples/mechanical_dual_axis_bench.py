"""Integrate the R13 single leg and check bench-only static load adapters."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from dataclasses import dataclass
from itertools import combinations, product
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import read_servo, yaw_rotation
from examples.mechanical_integration import CONTACT_TOL_MM3, PITCH_GEARS, YAW_GEARS, require_one_solid
from examples.mechanical_packaging import input_reports, load_r7
from examples.mechanical_pitch_interfaces import compound
from examples.mechanical_single_leg import block, cylinder, placed, shared_volume, write_step
from examples.mechanical_slip_ring_mount import SHAFT_TO_PITCH_MM, mount_parts, rotor_parts, rod
from examples.mechanical_yaw_bench import mounting_parts
from examples.mechanical_yaw_driveline import Mount, Trial, drivetrain, placed_boxes
from examples.mechanical_yaw_retention import (
    archived_pitch_groups, axial, bearing_inner, bounding_check, indexed_shapes, sleeve, stationary_parts,
)
from examples.mechanical_yaw_retention import rotor_parts as yaw_rotor_parts
from examples.mechanical_yaw_carrier import combine

LOAD_ARM_MM = 50.0
LOAD_LEVELS_NM = (0.05, 0.10, 0.18, 0.26, 0.35)
YAW_Z_SPAN = (8.50, 10.00)
BENCH_BASE_TOP = -45.0
PITCH_OFFSET = np.array([0., 0., SHAFT_TO_PITCH_MM])


def shape_cut_half(shape: TopoDS_Shape, axis: int, center: float, sign: int) -> TopoDS_Shape:
    location, box_half = np.zeros(3), np.full(3, 75.0)
    location[axis] = center + sign * (75.0 + 0.10)
    operation = BRepAlgoAPI_Common(shape, block(location, box_half))
    if not operation.IsDone():
        raise RuntimeError("Could not split the removable fixture")
    return operation.Shape()


def yaw_lever() -> dict[str, TopoDS_Shape]:
    z0, z1 = YAW_Z_SPAN
    arm = combine(sleeve(6.55, 4.035, z0, z1), block(np.array([28.5, 0., (z0 + z1) / 2]), np.array([24.5, 4., (z1 - z0) / 2])))
    arm = combine(arm, axial(1.65, z0 - 0.02, z1 + 0.02, (LOAD_ARM_MM, 0.0)), cut=True)
    screw_z = 9.00
    for sign in (-1, 1):
        y = sign * 8.30
        tab = block(np.array([0., y, 9.25]), np.array([3.1, 1.85, 1.10]))
        rib = block(np.array([0., sign * 7.05, 9.25]), np.array([3.1, 1.25, 0.75]))
        arm = combine(combine(arm, rib), tab)
        hole = cylinder((-3.12, y, screw_z), (1, 0, 0), 0.86, 6.24)
        arm = combine(arm, hole, cut=True)
    shapes = {"yaw_load_arm": shape_cut_half(arm, 0, 0., 1),
              "yaw_load_arm_rear_jaw": shape_cut_half(arm, 0, 0., -1)}
    for index, y in enumerate((-8.30, 8.30), 1):
        bolt = cylinder((-2.90, y, screw_z), (1, 0, 0), 0.80, 6.01)
        head = cylinder((3.10, y, screw_z), (1, 0, 0), 1.50, 1.60)
        shapes[f"yaw_tool_screw_{index}"] = combine(bolt, head)
    return shapes


def pitch_stem_clamp() -> dict[str, TopoDS_Shape]:
    x, y = -2.0, -3.25
    hole_x = -9.0
    hole_z = float(np.sqrt(LOAD_ARM_MM**2 - hole_x**2))
    clamp = block(np.array([x, y, 47.8]), np.array([5.75, 3.60, 3.0]))
    ear = block(np.array([hole_x, 1.40, hole_z]), np.array([2.80, 1.80, 2.20]))
    clamp = combine(clamp, ear)
    pocket = block(np.array([x, y, 47.8]), np.array([2.06, 2.06, 3.02]))
    clamp = combine(clamp, pocket, cut=True)
    eye = cylinder((hole_x, -0.55, hole_z), (0, 1, 0), 1.60, 3.78)
    clamp = combine(clamp, eye, cut=True)
    for bolt_x in (x - 4.35, x + 4.35):
        clearance = cylinder((bolt_x, y - 3.62, 47.5), (0, 1, 0), 1.08, 8.15)
        clamp = combine(clamp, clearance, cut=True)
    shapes = {"pitch_load_eye": shape_cut_half(clamp, 1, y, 1),
              "pitch_stem_clamp_rear_jaw": shape_cut_half(clamp, 1, y, -1)}
    for index, bolt_x in enumerate((x - 4.35, x + 4.35), 1):
        bolt = cylinder((bolt_x, -6.86, 47.5), (0, 1, 0), 1.0, 8.01)
        head = cylinder((bolt_x, -8.85, 47.5), (0, 1, 0), 1.90, 2.0)
        shapes[f"pitch_tool_screw_{index}"] = combine(bolt, head)
    return shapes


def pose_pitch(shape: TopoDS_Shape, degrees: float) -> TopoDS_Shape:
    s, c = np.sin(np.deg2rad(degrees)), np.cos(np.deg2rad(degrees))
    return placed(shape, np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]]), PITCH_OFFSET)


def load_archives(r11_dir: Path, r12_dir: Path, r13_dir: Path) -> tuple[dict, dict, dict]:
    files = [folder / f"r{stage}_{name}.json" for stage, folder, name in (
        (11, r11_dir, "drive_lightening"), (12, r12_dir, "yaw_retention"), (13, r13_dir, "slip_ring_mount"))]
    reports = tuple(json.loads(p.read_text(encoding="utf-8")) for p in files)
    if reports[2]["r12_sha256"] != hashlib.sha256(files[1].read_bytes()).hexdigest():
        raise ValueError("R13 must use the same R12 retention report")
    if any(c["positive_intersection_samples"] for c in reports[2]["pitch_sweep_vs_stator_hardware"]["checks"]):
        raise ValueError("R13 stator layout needs a clear recorded CAD sweep")
    return reports


@dataclass(frozen=True)
class YawLeg:
    solids: dict[str, TopoDS_Shape]
    rotating: frozenset[str]
    stator: dict[str, TopoDS_Shape]


def build_yaw_leg(base: dict[str, TopoDS_Shape], r11_dir: Path, r12_dir: Path,
                  r13_dir: Path, r12: dict, r13: dict, leg: int = 1) -> YawLeg:
    group = {key: shape for key, shape in base.items() if key not in {
        "inner_bearing", "outer_bearing", "cradle_inner", "cradle_outer", "mmc118_body",
        "mmc118_rotor_nose", "stator_lead_reservation", "aluminum_hub", "flanged_spindle",
    }}
    turning = yaw_rotor_parts(read_servo(r11_dir / "r11_yaw_spindle.step")[0], base["aluminum_hub"])
    turning["flanged_spindle"] = read_servo(r13_dir / "r13_yaw_spindle.step")[0]
    turning["aluminum_hub"] = read_servo(r12_dir / "r12_aluminum_hub.step")[0]
    group.update(turning)
    rotating = set(turning) | {"toothed_ring", "lower_rim_retainer", "upper_rim_retainer", "mmc118_rotor_nose"}
    layout = r12["layouts"][leg - 1]
    for name, sign in (("cradle_inner", -1), ("cradle_outer", 1)):
        clock = layout[name]["clock_deg"]
        current = stationary_parts(base[name], sign, clock)
        for label in ("cap", "cradle"):
            current[label] = read_servo(r12_dir / f"r12_leg{leg}_{name}_{label}.step")[0]
        if sign == -1:
            current = {k: s for k, s in current.items() if not k.startswith("cap_screw")}
        for key, shape in current.items():
            label = name if key == "cradle" else f"{name}_{key}"
            group[label] = shape
        race_name = f"{name}_inner_race"
        group[race_name] = bearing_inner(sign)
        rotating.add(race_name)
    lead = r13["stator_clock_tests"][leg - 1][0]
    lower_clock = layout["cradle_inner"]["clock_deg"]
    fixed = mount_parts(lead["clock_deg"], lower_clock, bend_radius=lead["bend_radius_mm"], core_relief=leg == 1)
    for key in fixed.keys() & {"fixed_carrier", "stator_relief_clip"}:
        fixed[key] = read_servo(r13_dir / f"r13_{key}_leg{leg}.step")[0]
    group.update(fixed)
    rotor_spec = r13["rotor_route"]
    rotor = rotor_parts(rotor_spec["clock_deg"], rotor_spec["arc_start_z_mm"])
    group.update(rotor)
    rotating.update(rotor)
    for key in ("mmc118_body", "mmc118_rotor_nose"):
        group[key] = placed(base[key], np.eye(3), np.array([0., 0., r13["slip_ring_axial_shift_mm"]]))
    return YawLeg(group, frozenset(rotating), fixed)


def leg_yaw_parts(base: dict[str, TopoDS_Shape], r11_dir: Path, r12_dir: Path,
                  r13_dir: Path, r12: dict, r13: dict) -> tuple[dict, dict]:
    group = build_yaw_leg(base, r11_dir, r12_dir, r13_dir, r12, r13)
    return group.solids, group.stator


def bench_base(r3: dict) -> tuple[dict[str, TopoDS_Shape], TopoDS_Shape]:
    selected = r3["candidate_combined"]
    trial = Trial(*(selected[k] for k in ("teeth", "module", "plane_mm", "mesh")))
    row = r3["combined_detail"]["mounts"][0]
    frame = SimpleNamespace(rotation=np.eye(3), position=np.zeros(3))
    mount = Mount(placed_boxes(drivetrain(trial, row["side"]), frame, row["azimuth_deg"]),
                  row["side"], row["azimuth_deg"], 0., 0.)
    fixture, _ = mounting_parts(trial.plane_mm, mount)
    keep = {name: shape for name, shape in fixture.items() if name == "base" or name.startswith(("motor_post", "cradle_post"))}
    return keep, fixture["torque_arm_50mm"]


def fit_wire_clip_stand(fixture: dict[str, TopoDS_Shape], leg: dict[str, TopoDS_Shape],
                       clock: float, bend_radius: float) -> tuple[TopoDS_Shape, tuple[float, float]]:
    clip_center = (bend_radius + 1.65) * (yaw_rotation(np.deg2rad(clock)) @ [1., 0., 0.])
    attachment = clip_center + np.array([0., 0., -23.75])
    start = attachment + np.array([0., 0., 0.65])
    target = indexed_shapes(leg | fixture)
    for x, y in ((-14., 5.), (-13., -6.), (-18., -4.), (8., 10.), (-17., 13.), (-12., 0.)):
        post = cylinder((x, y, BENCH_BASE_TOP), (0, 0, 1), 2., -23.1 - BENCH_BASE_TOP)
        tab = rod(start, np.array([x, y, -23.1]), 0.62)
        boss = axial(1.05, -23.75, -22.43, tuple(attachment[:2]))
        stand = combine(combine(post, tab), boss)
        if not bounding_check(stand, target):
            stand = combine(stand, axial(1.25, BENCH_BASE_TOP - 0.02, BENCH_BASE_TOP + 4.5, (x, y)), cut=True)
            require_one_solid(stand, "bench wire-clip stand")
            return stand, (x, y)
    raise ValueError("No independent bench mount clears the stator-wire exit")


def contacts(parts: dict[str, TopoDS_Shape], *, exclusions: tuple[frozenset[str], ...] = ()) -> dict:
    indexed = indexed_shapes(parts)
    intersections = []
    count = 0
    for (a, s, u), (b, t, v) in combinations(indexed, 2):
        if frozenset((a, b)) in exclusions or np.any(np.abs(u.center - v.center) > u.half + v.half + 1e-6):
            continue
        count += 1
        hit = shared_volume(s, t)
        if hit > CONTACT_TOL_MM3:
            intersections.append({"parts": [a, b], "volume_mm3": hit})
    return {"entity_pairs": count, "intersections": intersections}


def radial_shadow(tool: dict[str, TopoDS_Shape], angles: tuple[float, ...], obstacles: dict[str, TopoDS_Shape]) -> list[dict]:
    target = indexed_shapes(obstacles)
    results = []
    shape = compound(list(tool.values()))
    for angle in angles:
        spun = placed(shape, yaw_rotation(np.deg2rad(angle)), np.zeros(3))
        hits = bounding_check(spun, target)
        results.append({"yaw_clock_deg": angle, "intersections": hits})
    return results


def jaw_insertion_checks(yaw_tool: dict, pitch_tool: dict, obstacles: dict[str, TopoDS_Shape], *, yaw_clock_deg: float = 0.) -> dict:
    target = indexed_shapes(obstacles)
    rows = {}
    jaws = []
    if yaw_tool:
        rotation = yaw_rotation(np.deg2rad(yaw_clock_deg))
        travel = rotation[:, 0]
        jaws.extend((("yaw_front", placed(yaw_tool["yaw_load_arm"], rotation, np.zeros(3)), travel),
                     ("yaw_rear", placed(yaw_tool["yaw_load_arm_rear_jaw"], rotation, np.zeros(3)), -travel)))
    if pitch_tool:
        jaws.extend((("pitch_front", pose_pitch(pitch_tool["pitch_load_eye"], 0), [0., 1., 0.]),
                     ("pitch_rear", pose_pitch(pitch_tool["pitch_stem_clamp_rear_jaw"], 0), [0., -1., 0.])))
    for name, shape, vector in jaws:
        hits = []
        for distance in np.linspace(0., 12., 25):
            shifted = placed(shape, np.eye(3), distance * np.asarray(vector))
            overlap = bounding_check(shifted, target)
            if overlap:
                hits.append({"offset_mm": float(distance), "intersections": overlap})
        rows[name] = {"samples": 25, "intersections": hits}
    return rows


def write_record_sheet(output: Path) -> None:
    fields = ["case_id", "axis", "test_mode", "direction", "target_torque_nm", "nominal_50mm_force_n",
              "actual_torque_nm", "duration_s", "output_rpm", "yaw_supply_v", "yaw_mean_a", "yaw_peak_a",
              "pitch_supply_v", "pitch_at_connector_v", "pitch_mean_a", "pitch_peak_a", "ambient_c",
              "yaw_case_c", "pitch_case_c", "pitch_output_deg", "yaw_output_deg", "backlash_deg",
              "positive_track_1_a", "positive_track_2_a", "return_track_1_a", "return_track_2_a",
              "bus_requests", "bus_errors", "fixture_drift_mm", "status", "notes"]
    rows = []
    for axis, direction, torque in product(("yaw", "pitch"), ("positive", "negative"), LOAD_LEVELS_NM):
        for mode in ("static", "dynamic"):
            rows.append({"case_id": f"{axis}_{mode}_{direction}_{int(round(torque * 100)):02d}", "axis": axis,
                         "test_mode": mode, "direction": direction, "target_torque_nm": torque,
                         "nominal_50mm_force_n": round(torque * 1000 / LOAD_ARM_MM, 3) if mode == "static" else "",
                         "status": "pending"})
    for mode in ("bus_direct_stationary", "bus_slip_ring_stationary"):
        rows.append({"case_id": mode, "axis": "combined", "test_mode": mode, "status": "pending"})
    for direction in ("positive", "negative"):
        rows.append({"case_id": f"combined_slip_ring_{direction}", "axis": "combined",
                     "test_mode": "dual_axis_1mbaud", "direction": direction, "status": "pending"})
    with (output / "r14_bench_measurement_template.csv").open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def analyze(urdf: Path, r3_report: Path, r7_report: Path, r10_dir: Path, r11_dir: Path, r12_dir: Path, r13_dir: Path,
            motor_step: Path, pitch_step: Path, output: Path) -> None:
    robot, r3, r7 = input_reports(urdf, r3_report, r7_report, motor_step, pitch_step)
    _, r12, r13 = load_archives(r11_dir, r12_dir, r13_dir)
    all_parts, _ = load_r7(robot, r3, r7, motor_step, pitch_step)
    joint = robot.active[0]
    base_parts = {part.name: part.shape for part in all_parts if part.leg == 1 and part.frame in {joint.name, joint.child}}
    yaw_shapes, stator = leg_yaw_parts(base_parts, r11_dir, r12_dir, r13_dir, r12, r13)
    base, old_lever = bench_base(r3)
    upper, lower = archived_pitch_groups(pitch_step, r10_dir, r11_dir)
    upper_fixed = {"pitch_upper_assembly": compound([pose_pitch(s, 0) for name, s in upper if name != "pinion_blank"])}
    pinions = {name: pose_pitch(s, 0) for name, s in upper if name == "pinion_blank"}
    lower_neutral = {name: pose_pitch(s, 0) for name, s in lower}
    leg = yaw_shapes | upper_fixed | pinions | lower_neutral
    lead = r13["stator_clock_tests"][0][0]
    stand, foot = fit_wire_clip_stand(base, leg, lead["clock_deg"], lead["bend_radius_mm"])
    base["base"] = combine(base["base"], axial(1.65, -50.02, BENCH_BASE_TOP + 0.02, foot), cut=True)
    base["wire_clip_stand"] = stand
    neutral = contacts(leg | base, exclusions=(PITCH_GEARS, YAW_GEARS))
    yaw_tool, pitch_tool = yaw_lever(), pitch_stem_clamp()
    for name, item in (yaw_tool | pitch_tool).items():
        require_one_solid(item, name)
    old_hits = bounding_check(old_lever, indexed_shapes(leg))
    yaw_checks = radial_shadow(yaw_tool, tuple(np.arange(0., 360., 10.)), leg | base)
    insertion = jaw_insertion_checks(yaw_tool, pitch_tool, leg | base)
    pitch_tool_to_own_assembly = bounding_check(compound(list(pitch_tool.values())), indexed_shapes(dict(lower)))
    pitch_fixture_checks = []
    fixed_targets = indexed_shapes(yaw_shapes | upper_fixed | pinions | base)
    for theta in np.linspace(-120., 120., 97):
        moving = compound([pose_pitch(shape, float(theta)) for shape in pitch_tool.values()])
        hits = bounding_check(moving, fixed_targets)
        if hits:
            pitch_fixture_checks.append({"pitch_deg": float(theta), "intersections": hits})
    reliable_phases = [row["yaw_clock_deg"] for row in yaw_checks if not row["intersections"]]

    output.mkdir(parents=True, exist_ok=True)
    write_step(output / "r14_single_leg_neutral.step", list(leg.values()))
    write_step(output / "r14_bench_setup.step", list((leg | base).values()))
    write_step(output / "r14_fixture_placement.step", [*base.values(), *yaw_tool.values(),
               *(pose_pitch(s, 0) for s in pitch_tool.values())])
    for name, shape in (yaw_tool | pitch_tool | {"bench_wire_clip_stand": stand}).items():
        write_step(output / f"r14_{name}.step", [shape])
    write_record_sheet(output)

    report = {"r13_sha256": hashlib.sha256((r13_dir / "r13_slip_ring_mount.json").read_bytes()).hexdigest(),
              "neutral_assembly": neutral, "r5_arm_intersects_r13_leg": old_hits,
              "yaw_tool_internal_fit": contacts(yaw_tool), "pitch_tool_internal_fit": contacts(pitch_tool),
              "unfastened_fixture_side_insertion": insertion,
              "yaw_static_clock_checks_at_neutral_pitch": yaw_checks, "yaw_clear_clocks_deg": reliable_phases,
              "pitch_clamp_installed_against_lower_leg": pitch_tool_to_own_assembly,
              "pitch_clamp_intersections_against_fixed_over_97_samples": pitch_fixture_checks,
              "bench_wire_clip_stand_xy_mm": foot, "stator_fixture_item_names": list(stator),
              "lever_length_mm": LOAD_ARM_MM, "load_steps": [{"torque_nm": torque, "force_n": torque * 1000 / LOAD_ARM_MM}
                                                          for torque in LOAD_LEVELS_NM],
              "measurement_status": "pending_physical_prototype", "mass_from_r13": r13["mass"]}
    (output / "r14_dual_axis_bench.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "r10-dir", "r11-dir", "r12-dir", "r13-dir", "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    analyze(args.urdf, args.r3_report, args.r7_report, args.r10_dir, args.r11_dir, args.r12_dir, args.r13_dir,
            args.motor_step, args.pitch_step, args.output)


if __name__ == "__main__":
    main()
