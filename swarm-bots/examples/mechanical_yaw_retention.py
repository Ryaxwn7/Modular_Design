"""CAD study of positive Yaw axial retention and gear attachment on the R11 shaft."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_drive_lightening import AL_7075, AXIS_Z, gap_mm, mass_update, replace_pitch_solids
from examples.mechanical_integration import (
    ALUMINUM, CONTACT_TOL_MM3, NYLON, STEEL, Box, Part, assembly_contacts, distal_parts, fixed_mount_sweep, frame_at,
    inventory_part, require_one_solid,
)
from examples.mechanical_packaging import input_reports, load_r7
from examples.mechanical_pitch_transfer import pitch_module
from examples.mechanical_single_leg import annulus, cylinder, placed, shared_volume, volume, write_step
from examples.mechanical_yaw_carrier import combine
from swarmbots.design_analysis.kinematics import ForwardResult, forward
from swarmbots.design_analysis.model import RobotModel

TOP_FACE = 5.25
BOTTOM_FACE = -9.25
FLANGE_RADIUS = 6.80
TOP_POCKET = 0.82
BOTTOM_TRAVEL = 0.18
CAP_WIDTH = 0.55
CAP_SCREW_RADIUS = 7.82
CLIP_FACE = 7.00
GROOVE = (6.95, 7.85)
FLANGE_FACE = -5.25


def axial(radius: float, low: float, high: float, xy: tuple[float, float] = (0., 0.)) -> TopoDS_Shape:
    return cylinder((*xy, low), AXIS_Z, radius, high - low)


def sleeve(outer: float, inner: float, low: float, high: float,
           xy: tuple[float, float] = (0., 0.)) -> TopoDS_Shape:
    return annulus((*xy, low), AXIS_Z, outer, inner, high - low)


def cone(lower: float, upper: float, low: float, high: float, xy: tuple[float, float]) -> TopoDS_Shape:
    return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(*xy, low), gp_Dir(*AXIS_Z)), lower, upper, high - low).Shape()


def points(radius: float, angles_deg: tuple[float, ...]) -> list[tuple[float, float]]:
    return [(float(radius * np.cos(angle)), float(radius * np.sin(angle))) for angle in np.deg2rad(angles_deg)]


def nut_envelope(xy: tuple[float, float], low: float, high: float) -> TopoDS_Shape:
    # Across flats 3.2 mm. Circumscribed envelope lets the hex be clocked freely.
    return sleeve(3.2 / np.sqrt(3), 0.80, low, high, xy)


def rotor_parts(spindle: TopoDS_Shape, hub: TopoDS_Shape) -> dict[str, TopoDS_Shape]:
    spindle = combine(spindle, sleeve(4.44, 2.50, -5.75, FLANGE_FACE + 0.02))
    spindle = combine(spindle, sleeve(4.44, 2.50, 0.92, 1.71))
    spindle = combine(spindle, sleeve(7.28, 2.50, FLANGE_FACE, -3.75), cut=False)
    spindle = combine(spindle, sleeve(4.03, 3.80, *GROOVE), cut=True)
    result = {}
    for index, xy in enumerate(points(5.6, (0., 90., 180., 270.)), 1):
        spindle = combine(spindle, axial(0.90, FLANGE_FACE - 0.01, -3.74, xy), cut=True)
        spindle = combine(spindle, cone(1.53, 0.90, FLANGE_FACE - 0.01, FLANGE_FACE + 0.65, xy), cut=True)
        screw = combine(cone(1.50, 0.80, FLANGE_FACE, FLANGE_FACE + 0.70, xy),
                        axial(0.80, FLANGE_FACE + 0.695, FLANGE_FACE + 4.0, xy))
        result[f"flange_screw_{index}"] = screw
    for index, xy in enumerate(points(5.2, (22.5, 202.5)), 1):
        spindle = combine(spindle, axial(0.62, FLANGE_FACE - 0.01, -3.74, xy), cut=True)
        hub = combine(hub, axial(0.60, -3.76, -2.23, xy), cut=True)
        result[f"flange_pin_{index}"] = axial(0.60, FLANGE_FACE, FLANGE_FACE + 3.0, xy)
    for index, xy in enumerate(points(10., (0., 90., 180., 270.)), 1):
        result[f"rim_screw_{index}"] = combine(axial(1.50, -5.50, -4.50, xy), axial(0.80, -4.505, 1.50, xy))
        result[f"rim_washer_{index}"] = sleeve(1.20, 0.82, -4.50, -4.35, xy)
        result[f"rim_nut_{index}"] = nut_envelope(xy, 0.35, 1.35)
    # Use the catalog mass separately. This circular envelope covers the clip including its lugs.
    return {**result, "flanged_spindle": spindle, "aluminum_hub": hub,
            "inner_race_spacer": sleeve(4.44, 4.02, TOP_FACE, GROOVE[0]),
            "upper_shaft_clip": sleeve(7.0, 3.80, CLIP_FACE, CLIP_FACE + 0.8)}


def bearing_outer(sign: int) -> TopoDS_Shape:
    if sign == 1:
        return combine(sleeve(6., 5.62, 1.75, TOP_FACE), sleeve(FLANGE_RADIUS, 6.0, TOP_FACE - 0.80, TOP_FACE))
    return combine(sleeve(6., 5.62, BOTTOM_FACE, -5.75), sleeve(FLANGE_RADIUS, 6.0, BOTTOM_FACE, BOTTOM_FACE + 0.80))


def bearing_inner(sign: int) -> TopoDS_Shape:
    low, high = (1.75, TOP_FACE) if sign == 1 else (BOTTOM_FACE, -5.75)
    return sleeve(4.55, 4., low, high)


def stationary_parts(cradle: TopoDS_Shape, sign: int, clock: float) -> dict[str, TopoDS_Shape]:
    face = TOP_FACE if sign == 1 else BOTTOM_FACE - BOTTOM_TRAVEL
    side = (face, face + sign * CAP_WIDTH)
    low, high = sorted(side)
    cap = sleeve(6.98, 6.06, low, high)
    screws = {}
    for index, xy in enumerate(points(CAP_SCREW_RADIUS, (clock, clock + 180.)), 1):
        boss_low, boss_high = sorted((face, face - sign * 2.75))
        cradle = combine(cradle, axial(1.56, boss_low, boss_high, xy))
        cap = combine(cap, axial(1.55, low, high, xy))
        cradle = combine(cradle, axial(0.80, *sorted((face + sign * 0.01, face - sign * 2.58)), xy), cut=True)
        cap = combine(cap, axial(0.88, low - 0.01, high + 0.01, xy), cut=True)
        end = face + sign * CAP_WIDTH
        screws[f"cap_screw_{index}"] = combine(axial(1.50, *sorted((end, end + sign)), xy),
                                              axial(0.80, *sorted((end + sign * 0.005, end - sign * 3.0)), xy))
    flange_range = ((TOP_FACE - TOP_POCKET, TOP_FACE + 0.01) if sign == 1 else
                    (face - 0.01, BOTTOM_FACE + 0.80 + BOTTOM_TRAVEL))
    cradle = combine(cradle, axial(FLANGE_RADIUS + 0.045, *flange_range), cut=True)
    return {**screws, "cradle": cradle, "cap": cap, "outer_race": bearing_outer(sign)}


def indexed_shapes(shapes: dict[str, TopoDS_Shape]) -> list[tuple[str, TopoDS_Shape, Box]]:
    return [(name, shape, inventory_part(name, 1, "", shape).box) for name, shape in shapes.items()]


def bounding_check(new: TopoDS_Shape, obstacles: list[tuple[str, TopoDS_Shape, Box]]) -> dict[str, float]:
    bounds = inventory_part("candidate", 1, "", new).box
    overlaps = {}
    for name, shape, other in obstacles:
        if np.any(np.abs(other.center - bounds.center) > other.half + bounds.half + 1e-6):
            continue
        overlap = shared_volume(new, shape)
        if overlap > CONTACT_TOL_MM3:
            overlaps[name] = overlap
    return overlaps


def retention_checks(top: dict[str, TopoDS_Shape], bottom: dict[str, TopoDS_Shape],
                     rotor: dict[str, TopoDS_Shape], local: dict[str, TopoDS_Shape]) -> dict:
    rows = {}
    for sign, stack in ((1, top), (-1, bottom)):
        domain = (-0.21, -0.18, 0., 0.18, 0.21) if sign == -1 else (-0.03, -0.02, 0., 0.02, 0.03)
        samples = []
        for shift in domain:
            race = placed(stack["outer_race"], np.eye(3), np.array([0., 0., shift]))
            samples.append({"shift_z_mm": shift, "housing_mm3": shared_volume(race, stack["cradle"]),
                            "cap_mm3": shared_volume(race, stack["cap"])})
        rows["upper" if sign == 1 else "lower"] = samples

    inner = bearing_inner(1)
    radially_fixed_neighbors = {f"{location}_{k}": shape for location, stack in (("upper", top), ("lower", bottom))
                                for k, shape in stack.items()}
    fixed = radially_fixed_neighbors | {k: v for k, v in local.items()
                                     if k not in {"cradle_inner", "cradle_outer", "inner_bearing", "outer_bearing",
                                                  "flanged_spindle", "aluminum_hub", "toothed_ring",
                                                  "lower_rim_retainer", "upper_rim_retainer"}}
    rim_sweep = sleeve(11.50, 8.50, -5.50, -4.35)
    nut_sweep = sleeve(11.85, 8.15, 0.35, 1.50)
    moving_checks = {}
    fixed_index = indexed_shapes(fixed)
    for name, shape in (("lower_rim_fasteners", rim_sweep), ("upper_rim_fasteners", nut_sweep),
                        ("shaft_clip", rotor["upper_shaft_clip"]), ("inner_race_spacer", rotor["inner_race_spacer"])):
        moving_checks[name] = [bounding_check(placed(shape, np.eye(3), np.array([0., 0., d])), fixed_index)
                               for d in (-0.12, 0., 0.12)]
    fastener_targets = indexed_shapes({k: rotor[k] for k in ("flanged_spindle", "aluminum_hub")})
    fasteners = {name: bounding_check(shape, fastener_targets)
                 for name, shape in rotor.items() if name.startswith(("flange_screw", "flange_pin"))}
    shaft_axial = []
    for delta in (-0.12, -0.05, 0., 0.04, 0.12):
        # Shim follows the inner ring; the clip is evaluated at its centered groove position.
        spindle = placed(rotor["flanged_spindle"], np.eye(3), np.array([0., 0., delta]))
        clip = placed(rotor["upper_shaft_clip"], np.eye(3), np.array([0., 0., delta]))
        shaft_axial.append({"shift_z_mm": delta, "shoulder_with_inner_race_mm3": shared_volume(spindle, inner),
                            "clip_with_inner_shim_mm3": shared_volume(clip, rotor["inner_race_spacer"])})
    fixed_mounts = [item for item in fixed_index if not item[0].endswith(("_outer_race", "_cradle"))]
    assembly = {}
    for name, sign, face in (("upper", 1, TOP_FACE), ("lower", -1, BOTTOM_FACE)):
        outer_insertion = sleeve(FLANGE_RADIUS, 4.0, *sorted((face, face + sign * 4.0)))
        obstacles = [item for item in fixed_mounts if not item[0].startswith((f"{name}_cap", "mmc118_", "stator_lead"))]
        assembly[f"{name}_bearing_external_insertion"] = bounding_check(outer_insertion, obstacles)
    clip_tool = axial(7.80, CLIP_FACE, 12.0)
    assembly["upper_clip_before_mounting_pitch_yoke"] = bounding_check(clip_tool, fixed_index)
    return {"outer_race_axial_samples": rows, "rotating_features_vs_neighbors_at_axial_extremes": moving_checks,
            "spacer_inner_seat_mm": gap_mm(rotor["inner_race_spacer"], inner),
            "clip_open_bore_mm3": shared_volume(rotor["upper_shaft_clip"], axial(2.50, -11.0, 17.2)),
            "flange_fasteners_installed_overlap_mm3": fasteners, "fixed_inner_ring_shaft_axial_samples": shaft_axial,
            "installation_paths_overlap_mm3": assembly}


def merge_mass(robot: RobotModel, neutral: ForwardResult, mass: dict, rotor: dict, layouts: list) -> None:
    stationary_delta, clip_total, aluminum_delta = 0., 0., 0.
    extra_moment = np.zeros(3)
    flange_reserve = len(layouts) * 2 * np.pi * (FLANGE_RADIUS**2 - 6.0**2) * 0.80 * STEEL
    clip_center = inventory_part("catalog_clip", 1, "", rotor["upper_shaft_clip"], mass_g=0.20).com_local_mm
    for yaw, (layout, old) in zip(robot.active[::2], layouts, strict=True):
        fixed_pose = frame_at(neutral, yaw.name)
        rotor_pose = frame_at(neutral, yaw.child)
        clip_total += 0.20
        extra_moment += 0.20 * (rotor_pose.position * 1000 + rotor_pose.rotation @ clip_center)
        for key, (_, stack, _) in layout.items():
            aluminum_delta += volume(stack["cradle"]) * (ALUMINUM - NYLON)
            for name, shape in stack.items():
                if name == "outer_race":
                    continue
                density = NYLON if name == "cradle" else STEEL
                row = inventory_part(name, 1, "", shape, density=density)
                before = inventory_part(name, 1, "", old[key], density=NYLON) if name == "cradle" else None
                change = row.mass_g - (0. if before is None else before.mass_g)
                moment = row.mass_g * row.com_local_mm - (0. if before is None else before.mass_g * before.com_local_mm)
                stationary_delta += change
                extra_moment += change * fixed_pose.position * 1000 + fixed_pose.rotation @ moment
    previous_subtotal = mass["subtotal_g"]
    known_added = stationary_delta + clip_total
    mass["known_neutral_com_mm"] = ((previous_subtotal * np.asarray(mass["known_neutral_com_mm"]) + extra_moment)
                                    / (previous_subtotal + known_added)).tolist()
    mass["rotating_shape_changes_g"] = mass["delta_g"]
    # The stationary additions and concentric clips have the same world moment at the folded pose.
    mass["folded_delta_mass_moment_g_mm"] = (np.asarray(mass["folded_delta_mass_moment_g_mm"]) + extra_moment).tolist()
    mass["subtotal_g"] += known_added
    mass["delta_g"] += known_added
    mass["stationary_changes_g"] = stationary_delta
    mass["catalog_clips_g"] = clip_total
    mass["additional_flanged_bearing_envelope_reserve_g"] = flange_reserve
    mass["after_bearing_reserves_g"] += known_added + flange_reserve
    mass["left_to_300_g"] = 300 - mass["after_bearing_reserves_g"]
    mass["with_aluminum_cradles_after_reserves_g"] = mass["after_bearing_reserves_g"] + aluminum_delta


def rotor_sweeps() -> dict[str, TopoDS_Shape]:
    return {"flange": sleeve(7.28, 4.0, FLANGE_FACE - 0.12, -3.75 + 0.12),
            "rim_outboard": sleeve(11.85, 8.15, 0.35 - 0.12, 1.50 + 0.12),
            "rim_inboard": sleeve(11.5, 8.5, -5.50 - 0.12, -4.35 + 0.12),
            "shaft_clip": sleeve(7.0, 3.80, CLIP_FACE - 0.12, CLIP_FACE + 0.92)}


def added_hardware_envelopes(robot: RobotModel) -> list[Part]:
    # Bound every new housing boss, cover and screw independent of its clock position.
    shapes = {"upper_cap_and_bosses": sleeve(9.38, 6.0, TOP_FACE - 2.75, TOP_FACE + CAP_WIDTH + 1.0),
              "lower_cap_and_bosses": sleeve(9.38, 6.0, BOTTOM_FACE - BOTTOM_TRAVEL - CAP_WIDTH - 1.0,
                                            BOTTOM_FACE - BOTTOM_TRAVEL + 2.75),
              "upper_inner_spacer": sleeve(4.44, 4.0, TOP_FACE - 0.12, GROOVE[0] + 0.12),
              "upper_inner_shoulder": sleeve(4.44, 4.0, 0.80, 1.83),
              "lower_inner_shoulder": sleeve(4.44, 4.0, -5.87, -5.11)}
    shapes.update(rotor_sweeps())
    return [inventory_part(name, leg, yaw.name, shape) for leg, yaw in enumerate(robot.active[::2], 1)
            for name, shape in shapes.items()]


def archived_pitch_groups(pitch_step: Path, r10_dir: Path, r11_dir: Path,
                          ) -> tuple[list[tuple[str, TopoDS_Shape]], list[tuple[str, TopoDS_Shape]]]:
    r10_path = r10_dir / "r10_pitch_interfaces.json"
    r10 = json.loads(r10_path.read_text(encoding="utf-8"))
    r11 = json.loads((r11_dir / "r11_drive_lightening.json").read_text(encoding="utf-8"))
    if hashlib.sha256(r10_path.read_bytes()).hexdigest() != r11["r10_sha256"]:
        raise ValueError("Pitch sweep requires the R10 baseline used by R11")
    old_names = ("pitch_yoke", "pinion_blank")
    new_names = ("pitch_yoke", "pitch_pinion")
    pairs = [(read_servo(r10_dir / f"r10_{old}.step")[0], read_servo(r11_dir / f"r11_{new}.step")[0])
             for old, new in zip(old_names, new_names, strict=True)]
    solids = replace_pitch_solids(r10_dir, pairs)
    lower_names = {"pitch_fork", "pitch_drive_stub_shaft", "pitch_support_stub_shaft", "pitch_drive_key_sleeve",
                   "pitch_drive_cross_pin", "pitch_support_cross_pin", "pitch_gear_retaining_ring", "driven_blank"}
    baseline = {p["part"]: p["mass_g"] / (NYLON if p["part"] == "pitch_fork" else STEEL)
                for p in r10["drive_pose_mass"]["parts"] if p["leg"] == 1 and p["part"] in lower_names}
    signatures = [(shape, volume(shape)) for shape in solids]
    pinion_volume = volume(pairs[1][1])
    upper = [("pinion_blank" if np.isclose(size, pinion_volume, rtol=0, atol=1e-5) else f"pitch_upper_{i}", shape)
             for i, (shape, size) in enumerate(signatures) if not any(
        np.isclose(size, expected, rtol=0, atol=1e-4) for expected in baseline.values())]
    lower = []
    for name, size in baseline.items():
        matches = [shape for shape, actual in signatures if np.isclose(actual, size, rtol=0, atol=1e-4)]
        if len(matches) != 1:
            raise ValueError(f"Expected one archived Pitch part for {name}")
        lower.append((name, matches[0]))
    _, prior_lower, _ = pitch_module(*read_servo(pitch_step), 9)
    dock = prior_lower[-1]
    _, stem = distal_parts(prior_lower[0].shape, prior_lower[1].shape, float(dock.box.center[2] - dock.box.half[2]))
    lower.extend((("lower_tube", stem), ("dock_reservation", dock.shape)))
    upper.append(("yaw_socket_retaining_pin", read_servo(r11_dir / "r11_yaw_socket_retaining_pin.step")[0]))
    return upper, lower


def pitch_motion_retention(robot: RobotModel, pitch_step: Path, r10_dir: Path, r11_dir: Path,
                           *, fixed_parts: list[Part] | None = None) -> dict:
    upper, lower = archived_pitch_groups(pitch_step, r10_dir, r11_dir)
    moving = []
    for leg, pitch in enumerate(robot.active[1::2], 1):
        for group, frame in ((upper, pitch.name), (lower, pitch.child)):
            moving.extend(inventory_part(name, leg, frame, shape) for name, shape in group)
    obstacles = added_hardware_envelopes(robot) if fixed_parts is None else fixed_parts
    return fixed_mount_sweep(robot, moving, fixed_parts=obstacles)


def analyze(urdf: Path, r3_report: Path, r7_report: Path, r11_dir: Path, motor_step: Path,
            pitch_step: Path, output: Path, r10_dir: Path | None = None) -> None:
    robot, r3, r7 = input_reports(urdf, r3_report, r7_report, motor_step, pitch_step)
    r11 = json.loads((r11_dir / "r11_drive_lightening.json").read_text(encoding="utf-8"))
    parts, chassis = load_r7(robot, r3, r7, motor_step, pitch_step)
    spindle = read_servo(r11_dir / "r11_yaw_spindle.step")[0]
    neutral = forward(robot, np.zeros(len(robot.active)))
    local = {part.name: part.shape for part in parts if part.leg == 1 and part.frame in
             {robot.active[0].name, robot.active[0].child}}
    rotor = rotor_parts(spindle, local["aluminum_hub"])
    world_parts = [(part, frame_at(neutral, part.frame)) for part in parts + chassis]
    layouts = []
    rotating_clearance = []
    for leg, yaw in enumerate(robot.active[::2], 1):
        basis = frame_at(neutral, yaw.name)
        obstacles = {}
        for part, pose in world_parts:
            if part.leg == leg and part.name in {"inner_bearing", "outer_bearing", "cradle_inner", "cradle_outer",
                                                "flanged_spindle", "aluminum_hub"}:
                continue
            name = f"{part.leg}_{part.name}"
            obstacles[name] = placed(part.shape, basis.rotation.T @ pose.rotation,
                                     basis.rotation.T @ (pose.position - basis.position) * 1000)
        obstacle_index = indexed_shapes(obstacles)
        rotor_contacts = {key: bounding_check(shape, [item for item in obstacle_index
                         if item[0] not in {f"{leg}_toothed_ring", f"{leg}_lower_rim_retainer", f"{leg}_upper_rim_retainer"}])
                          for key, shape in rotor_sweeps().items()}
        rotating_clearance.append(rotor_contacts)
        own = {p.name: p.shape for p in parts if p.leg == leg and p.name in {"cradle_inner", "cradle_outer"}}
        selected = {}
        for sign, name in ((1, "cradle_outer"), (-1, "cradle_inner")):
            trials = []
            for clock in range(0, 180, 15):
                stack = stationary_parts(own[name], sign, clock)
                added = {**{k: s for k, s in stack.items() if k != "outer_race"},
                         "cradle": combine(stack["cradle"], own[name], cut=True)}
                hit = {k: bounding_check(shape, obstacle_index) for k, shape in added.items()}
                trials.append({"clock_deg": clock, "overlap_mm3": {k: v for k, v in hit.items() if v}})
                if not any(hit.values()):
                    selected[name] = (clock, stack, trials)
                    break
            else:
                raise ValueError(f"No cap clock passes on leg {leg}, {name}: {trials}")
        layouts.append((selected, own))
    upper = layouts[0][0]["cradle_outer"][1]
    lower = layouts[0][0]["cradle_inner"][1]
    report = retention_checks(upper, lower, rotor, local)
    changes = [(n, "yaw", s, ALUMINUM if n == "aluminum_hub" else STEEL,
                (spindle if n == "flanged_spindle" else local["aluminum_hub"]) if n in {"flanged_spindle", "aluminum_hub"} else None,
                AL_7075 if n == "flanged_spindle" else ALUMINUM) for n, s in rotor.items()]
    changes = [(n, f, s, AL_7075 if n == "flanged_spindle" else d, old, d0)
               for n, f, s, d, old, d0 in changes if n != "upper_shaft_clip"]
    baseline = r11["mass"]
    mass = mass_update(robot, baseline | {"subtotal_com_mm": baseline["known_neutral_com_mm"]}, changes)
    merge_mass(robot, neutral, mass, rotor, layouts)
    report.update(layouts=[{k: {"clock_deg": value[0], "neutral_trials": value[2]} for k, value in layout.items()}
                           for layout, _ in layouts], mass=mass, four_leg_rotor_clearance_at_neutral=rotating_clearance)
    report["new_hardware_cross_leg_envelopes"] = assembly_contacts(added_hardware_envelopes(robot), neutral, cross_leg_only=True)
    if r10_dir is not None:
        report["pitch_sweep_vs_new_yaw_hardware_envelopes"] = pitch_motion_retention(robot, pitch_step, r10_dir, r11_dir)
    output.mkdir(parents=True, exist_ok=True)
    for name, shape in rotor.items():
        require_one_solid(shape, name)
        if name in {"flanged_spindle", "aluminum_hub", "inner_race_spacer"}:
            write_step(output / f"r12_{name}.step", [shape])
    for index, (layout, _) in enumerate(layouts, 1):
        stationary = []
        for key, (_, stack, _) in layout.items():
            for name in ("cap", "cradle"):
                require_one_solid(stack[name], name)
                write_step(output / f"r12_leg{index}_{key}_{name}.step", [stack[name]])
            stationary.extend(stack.values())
        if index == 1:
            write_step(output / "r12_yaw_stack.step", [*rotor.values(), *stationary, bearing_inner(1), bearing_inner(-1),
                       *(local[name] for name in ("toothed_ring", "lower_rim_retainer", "upper_rim_retainer",
                                                 "mmc118_body", "mmc118_rotor_nose", "stator_lead_reservation"))])
    (output / "r12_yaw_retention.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "r11-dir", "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--r10-dir", type=Path, help="Include the R11 Pitch motion check against added Yaw hardware")
    args = parser.parse_args()
    analyze(args.urdf, args.r3_report, args.r7_report, args.r11_dir, args.motor_step, args.pitch_step, args.output, args.r10_dir)


if __name__ == "__main__":
    main()
