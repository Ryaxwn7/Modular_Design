"""Place the R5 Yaw transmission and R2 Pitch assemblies on the four-leg robot."""

from __future__ import annotations

import argparse
import hashlib
import json
from dataclasses import dataclass
from itertools import combinations, product
from pathlib import Path

import numpy as np
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.Bnd import Bnd_Box
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_pitch_transfer import pitch_module
from examples.mechanical_single_leg import annulus, block, cylinder, placed, shared_volume, write_step
from examples.mechanical_thin_yaw import Box, gap, transform
from examples.mechanical_yaw_bench import (
    BACKLASH,
    COMPACT_SUPPORT_BEARING_Z_MM,
    COMPACT_SUPPORT_FLOOR_MM,
    OUTBOARD_BEARING_WIDTH_MM,
    SLIP_RING_RECESS_MM,
    couple_driven_parts,
    mounting_parts,
    outline,
    ring_and_pinion,
)
from examples.mechanical_yaw_carrier import BRIDGES, cassette, combine, gear_parts, shape_metrics
from examples.mechanical_yaw_driveline import Mount, Trial, drivetrain, feature_shape, motor_in_mount, placed_boxes, reservations
from swarmbots.design_analysis.collision import FOLDED_POSE_DEG
from swarmbots.design_analysis.kinematics import ForwardResult, Poses, forward
from swarmbots.design_analysis.model import RobotModel

STEEL = 0.00785
ALUMINUM = 0.00270
NYLON = 0.00105
CARBON_TUBE = 0.00155
PITCH_GEARS = frozenset({"pinion_blank", "driven_blank"})
YAW_GEARS = frozenset({"pinion", "toothed_ring"})
CONTACT_TOL_MM3 = 1e-5
SPINDLE_SHORTENING_MM = 3.5
CROSSBAR_Z_MM = 35.75
CROSSBAR_X_MM = -2.0
CROSSBAR_RELIEF_TOP_MM = 35.30
STEM_CENTER_MM = (-2.0, -3.25)
STEM_OUTER_MM = (4.0, 4.0)
STEM_WALL_MM = 0.8
PINION_POST_RADII_MM = (1.65, 1.10)


@dataclass(frozen=True)
class Part:
    name: str
    leg: int
    frame: str
    shape: TopoDS_Shape
    box: Box
    mass_g: float | None
    com_local_mm: np.ndarray
    mass_basis: str


def inventory_part(name: str, leg: int, frame: str, shape: TopoDS_Shape, *,
                   density: float | None = None, mass_g: float | None = None) -> Part:
    bounds = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, bounds, False, False)
    limits = np.array(bounds.Get()).reshape(2, 3)
    box = Box(name, limits.mean(axis=0), np.eye(3), (limits[1] - limits[0]) / 2 + 1e-6)
    if density is not None:
        mass_g, center = shape_metrics(shape, density)
        basis = f"CAD volume, {density * 1000:g} g/cm³"
    elif mass_g is not None:
        _, center = shape_metrics(shape, 1)
        basis = "catalog mass; volume centroid used for placement"
    else:
        center = box.center
        basis = "geometry reservation; mass open"
    return Part(name, leg, frame, shape, box, mass_g, np.asarray(center), basis)


def pitch_yoke(carrier: TopoDS_Shape, seats: tuple[tuple[float, float, float], ...] = (
    (-16.1, 0.8, 4.0), (19.25, 1.5, 4.0),
)) -> TopoDS_Shape:
    """Join the original servo plate, both bearing seats and the hollow Yaw spindle socket."""
    axial = (0, 0, 1)
    lateral = (0, 1, 0)
    bridge = block(np.array([0, 2.325, -8.75]), np.array([3.75, 18.425, 1.25]))
    socket = cylinder((0, 0, -10), axial, 6, 6.5)
    bridge = combine(bridge, socket)
    for start_y, thickness, radius in seats:
        riser = block(np.array([0, start_y + thickness / 2, -5.8]), np.array([3.25, thickness / 2, 3.0]))
        side = cylinder((0, start_y, 0), lateral, radius + 1.0, thickness)
        bridge = combine(combine(bridge, riser), side)
        bridge = combine(bridge, cylinder((0, start_y - 0.01, 0), lateral, radius, thickness + 0.02), cut=True)
    bridge = combine(bridge, cylinder((0, 0, -10.01), axial, 4.0, 6.52), cut=True)
    servo_tab = block(np.array([0, 12.3, -4.5]), np.array([5.0, 1, 4.0]))
    return combine(combine(bridge, servo_tab), carrier)


def distal_parts(drive_ear: TopoDS_Shape, support_ear: TopoDS_Shape,
                 foot_end: float) -> tuple[TopoDS_Shape, TopoDS_Shape]:
    """Retain both bearing ears and the dock datum while moving the crossbar and tube out of the folded overlap."""
    crossbar = block(np.array([CROSSBAR_X_MM, 2.375, CROSSBAR_Z_MM]), np.array([3, 21.475, 1.5]))
    # Relieve the inboard face where the upper yoke and servo corners pass during Pitch.
    relief = block(np.array([CROSSBAR_X_MM, 1.0, CROSSBAR_RELIEF_TOP_MM - 1]), np.array([3.1, 14.5, 1]))
    crossbar = combine(crossbar, relief, cut=True)
    dock_relief = block(np.array([0.675, 5.25, CROSSBAR_Z_MM + 0.5]), np.array([0.425, 3.75, 2.0]))
    crossbar = combine(crossbar, dock_relief, cut=True)
    top = CROSSBAR_Z_MM + 0.5
    for y, ear in ((22.35, drive_ear), (-17.6, support_ear)):
        rib = block(np.array([0, y, (top + 3.5) / 2]), np.array([4, 1.5, (top - 3.5) / 2]))
        crossbar = combine(crossbar, combine(rib, ear))

    socket_bottom = CROSSBAR_Z_MM + 0.3
    stem_half = np.array(STEM_OUTER_MM) / 2
    stem_center = np.array([*STEM_CENTER_MM, (socket_bottom + foot_end) / 2])
    stem_depth = (foot_end - socket_bottom) / 2
    stem = block(stem_center, np.r_[stem_half, stem_depth])
    core = block(stem_center, np.r_[stem_half - STEM_WALL_MM, stem_depth + 0.01])
    socket = block(stem_center, np.r_[stem_half + 0.05, stem_depth])
    return combine(crossbar, socket, cut=True), combine(stem, core, cut=True)


def require_one_solid(shape: TopoDS_Shape, label: str) -> None:
    solid = TopExp_Explorer(shape, TopAbs_SOLID)
    if not BRepCheck_Analyzer(shape).IsValid() or not solid.More():
        raise RuntimeError(f"Invalid {label}")
    solid.Next()
    if solid.More():
        raise RuntimeError(f"{label} must be a single connected solid")


def build_parts(robot: RobotModel, r3: dict, motor_file: Path, pitch_file: Path) -> list[Part]:
    neutral = forward(robot, np.zeros(len(robot.active)))
    identity = Poses(np.zeros(3), np.eye(3))
    selected = r3["candidate_combined"]
    trial = Trial(*(selected[key] for key in ("teeth", "module", "plane_mm", "mesh")))
    plane = trial.plane_mm
    motor, _, _ = read_servo(motor_file)
    servo, center, half = read_servo(pitch_file)
    upper, lower, _ = pitch_module(servo, center, half, 9)
    driver_teeth, driven_teeth = outline(14, 0.30, BACKLASH), outline(70, -0.30, BACKLASH)
    _, hub, _ = gear_parts(plane, trial)
    carrier = next(part.shape for part in upper if part.box.name == "carrier")
    yoke = pitch_yoke(carrier)
    dock = lower[-1].box
    fork, stem = distal_parts(lower[0].shape, lower[1].shape, float(dock.center[2] - dock.half[2]))
    for shape, label in ((yoke, "Pitch yoke"), (fork, "Pitch fork"), (stem, "Carbon stem")):
        require_one_solid(shape, label)
    parts = []
    for leg, (yaw, pitch, route, placement) in enumerate(zip(
        robot.active[::2], robot.active[1::2], BRIDGES, r3["combined_detail"]["mounts"], strict=True,
    ), 1):
        mount = Mount(placed_boxes(drivetrain(trial, placement["side"]), identity, placement["azimuth_deg"]),
                      placement["side"], placement["azimuth_deg"], 0, 0)
        upper_length = np.linalg.norm(neutral.joints[pitch.name].position - neutral.joints[yaw.name].position) * 1000
        spindle, inner, outer, slip = [feature_shape(part) for part in reservations(
            plane, float(upper_length) - SPINDLE_SHORTENING_MM,
        )]
        slip = placed(slip, np.eye(3), np.array([0, 0, -SLIP_RING_RECESS_MM]))
        ring, pinion = ring_and_pinion(plane, driver_teeth, driven_teeth, mount)
        driven = couple_driven_parts(ring, hub, spindle, plane)
        _, (cradle_inner, cradle_outer) = cassette(identity, plane, route)
        fixture, _ = mounting_parts(plane, mount, pinion_post_radius=PINION_POST_RADII_MM[0],
                                    pinion_post_bore_radius=PINION_POST_RADII_MM[1], compact_support=True)
        require_one_solid(fixture["outboard_bearing_plate"], "compact pinion support")
        axle = mount.boxes[1].center[:2]
        bearing = annulus((*axle, COMPACT_SUPPORT_BEARING_Z_MM), (0, 0, 1), 3.0, 1.5, OUTBOARD_BEARING_WIDTH_MM)
        for name, solid, density in (
            ("cradle_inner", cradle_inner, NYLON), ("cradle_outer", cradle_outer, NYLON),
            ("motor_face_plate", fixture["motor_face_plate"], ALUMINUM),
            ("outboard_bearing_plate", fixture["outboard_bearing_plate"], ALUMINUM),
            ("pinion_support_post_1", fixture["pinion_post_1"], STEEL),
            ("pinion_support_post_2", fixture["pinion_post_2"], STEEL),
            ("pinion", pinion, STEEL), ("inner_bearing", inner, None), ("outer_bearing", outer, None),
            ("outboard_pinion_bearing", bearing, None), ("slip_ring", slip, None),
        ):
            parts.append(inventory_part(name, leg, yaw.name, solid, density=density))
        parts.append(inventory_part("yaw_motor", leg, yaw.name, motor_in_mount(motor, mount), mass_g=9.5))
        for name, solid in driven.items():
            density = STEEL if name in {"toothed_ring", "flanged_spindle"} else ALUMINUM
            parts.append(inventory_part(name, leg, yaw.child, solid, density=density))
        for feature in upper:
            name = feature.box.name
            if name in {"carrier", "carrier_web"}:
                continue
            parts.append(inventory_part(name, leg, pitch.name, feature.shape, density=STEEL if name in PITCH_GEARS else None,
                                        mass_g=21.0 if name == "pitch_servo" else None))
        parts.append(inventory_part("pitch_yoke", leg, pitch.name, yoke, density=ALUMINUM))
        for name, solid, density in (("pitch_fork", fork, NYLON), ("lower_tube", stem, CARBON_TUBE),
                                     ("dock_reservation", lower[-1].shape, None)):
            parts.append(inventory_part(name, leg, pitch.child, solid, density=density))
    return parts


def frame_at(state: ForwardResult, frame: str) -> Poses:
    return state.joints[frame] if frame in state.joints else state.links[frame]


def posed_box(part: Part, pose: Poses) -> Box:
    return transform(part.box, pose.rotation, pose.position * 1000)


def posed_solid(part: Part, pose: Poses) -> TopoDS_Shape:
    return placed(part.shape, pose.rotation, pose.position * 1000)


def pair_name(a: Part, b: Part) -> dict:
    return {"first_leg": a.leg, "first_part": a.name, "second_leg": b.leg, "second_part": b.name}


def assembly_contacts(parts: list[Part], state: ForwardResult, cross_leg_only: bool = False) -> dict:
    solids = [posed_solid(part, frame_at(state, part.frame)) for part in parts]
    boxes = [posed_box(part, frame_at(state, part.frame)) for part in parts]
    contacts = []
    exclusions = []
    checked = 0
    for i, j in combinations(range(len(parts)), 2):
        first, second = parts[i], parts[j]
        if cross_leg_only and first.leg == second.leg:
            continue
        if first.leg == second.leg and frozenset((first.name, second.name)) in (PITCH_GEARS, YAW_GEARS):
            exclusions.append(pair_name(first, second))
            continue
        box_gap = float(gap(boxes[i], boxes[j]))
        if box_gap > 1e-6:
            continue
        checked += 1
        intersection = shared_volume(solids[i], solids[j])
        if intersection > CONTACT_TOL_MM3:
            contacts.append({**pair_name(first, second), "intersection_mm3": intersection})
    return {"part_occurrences": len(solids), "pairs_checked_with_solid_boolean": checked,
            "gear_mesh_exclusions": exclusions, "intersections": contacts}


def fixed_mount_sweep(robot: RobotModel, parts: list[Part], *, fixed_parts: list[Part] | None = None,
                      step_deg: int = 5, yaw_only: bool = False) -> dict:
    """Check full one-leg angle grids against the new Yaw supports and slip-ring reservations."""
    fixed_names = {"motor_face_plate", "outboard_bearing_plate", "outboard_pinion_bearing", "slip_ring",
                   "pinion_support_post_1", "pinion_support_post_2"}
    neutral = forward(robot, np.zeros(8))
    if fixed_parts is None:
        fixed_parts = [part for part in parts if part.name in fixed_names]
    fixed = [(part, posed_box(part, frame_at(neutral, part.frame)), posed_solid(part, frame_at(neutral, part.frame)))
             for part in fixed_parts]
    rows = []
    for leg, (yaw, pitch) in enumerate(zip(robot.active[::2], robot.active[1::2], strict=True), 1):
        pitch_count = int(np.ceil(round(float(np.rad2deg(pitch.limits[1] - pitch.limits[0])), 9) / step_deg)) + 1
        pitch_angles = [0.] if yaw_only else np.linspace(*pitch.limits, pitch_count)
        grid = list(product(np.deg2rad(np.arange(0, 360, step_deg)), pitch_angles))
        sweep = np.zeros((len(grid), 8))
        sweep[:, 2 * leg - 2:2 * leg] = grid
        poses = forward(robot, sweep)
        frames = {yaw.child} if yaw_only else {pitch.name, pitch.child}
        moving = [part for part in parts if part.leg == leg and part.frame in frames]
        for feature in moving:
            pose = frame_at(poses, feature.frame)
            moving_box = posed_box(feature, pose)
            shapes = {}
            for stationary, fixed_box, fixed_solid in fixed:
                separations = gap(fixed_box, moving_box)
                worst = int(separations.argmin())
                candidates = np.flatnonzero(separations <= 1e-6)
                row = {**pair_name(feature, stationary), "minimum_sample_box_gap_mm": float(separations[worst]),
                       "box_gap_pose_yaw_pitch_deg": np.rad2deg(sweep[worst, 2 * leg - 2:2 * leg]).tolist(),
                       "samples_checked_with_solid_boolean": len(candidates), "positive_intersection_samples": 0}
                max_overlap = 0.0
                for sample in candidates:
                    if sample not in shapes:
                        shapes[sample] = posed_solid(feature, Poses(pose.position[sample], pose.rotation[sample]))
                    overlap = shared_volume(shapes[sample], fixed_solid)
                    if overlap > CONTACT_TOL_MM3:
                        row["positive_intersection_samples"] += 1
                    if overlap > max_overlap and overlap > CONTACT_TOL_MM3:
                        max_overlap = overlap
                        row["largest_intersection_mm3"] = overlap
                        row["overlap_pose_yaw_pitch_deg"] = np.rad2deg(sweep[sample, 2 * leg - 2:2 * leg]).tolist()
                rows.append(row)
    return {"samples_per_leg": len(grid), "checks": rows}


def own_pitch_sweep(robot: RobotModel, parts: list[Part]) -> dict:
    pitch = robot.active[1]
    sweep = np.zeros((97, 8))
    sweep[:, 1] = np.linspace(*pitch.limits, len(sweep))
    base = forward(robot, sweep[0])
    fixed = [(p, posed_box(p, frame_at(base, p.frame)), posed_solid(p, frame_at(base, p.frame)))
             for p in parts if p.leg == 1 and p.frame == pitch.name]
    moving = [part for part in parts if part.leg == 1 and part.frame == pitch.child]
    contacts = []
    checked = 0
    for angles in sweep:
        state = forward(robot, angles)
        for part, (fixed_part, fixed_box, fixed_solid) in product(moving, fixed):
            if frozenset((part.name, fixed_part.name)) == PITCH_GEARS:
                continue
            pose = frame_at(state, part.frame)
            if gap(fixed_box, posed_box(part, pose)) > 1e-6:
                continue
            checked += 1
            overlap = shared_volume(fixed_solid, posed_solid(part, pose))
            if overlap > CONTACT_TOL_MM3:
                contacts.append({"part": part.name, "with": fixed_part.name, "angle_deg": float(np.rad2deg(angles[1])),
                                 "intersection_mm3": overlap})
    return {"pitch_samples": len(sweep), "pairs_checked_with_solid_boolean": checked, "intersections": contacts,
            "scope": "Same-leg Pitch moving parts against the upper assembly. Gear mesh is checked separately."}


def fold_neighborhood(robot: RobotModel, parts: list[Part], folded: np.ndarray) -> list[dict]:
    pairs = product(*(tuple(part for part in parts if part.frame == robot.active[index].child) for index in (1, 7)))
    pairs = tuple(pairs)
    results = []
    for joint, offset in [(0, 0.0), *product((0, 1, 6, 7), (-1.0, -0.5, 0.5, 1.0))]:
        angles = folded.copy()
        angles[joint] += np.deg2rad(offset)
        state = forward(robot, angles)
        minimum = np.inf
        witness = None
        overlaps = []
        for first, second in pairs:
            a = posed_solid(first, frame_at(state, first.frame))
            b = posed_solid(second, frame_at(state, second.frame))
            distance = BRepExtrema_DistShapeShape(a, b)
            if not distance.IsDone():
                raise RuntimeError("Fold clearance distance did not converge")
            value = distance.Value()
            if value < minimum:
                minimum, witness = value, pair_name(first, second)
            if value <= 1e-6:
                overlap = shared_volume(a, b)
                if overlap > CONTACT_TOL_MM3:
                    overlaps.append({**pair_name(first, second), "intersection_mm3": overlap})
        results.append({"changed_joint": robot.active[joint].name if offset else None,
                        "offset_deg": offset, "minimum_distance_mm": minimum, "closest_pair": witness,
                        "intersections": overlaps})
    return results


def mass_ledger(robot: RobotModel, parts: list[Part], pose: np.ndarray) -> dict:
    state = forward(robot, pose)
    rows = []
    for part in parts:
        transform_ = frame_at(state, part.frame)
        center = transform_.position * 1000 + transform_.rotation @ part.com_local_mm
        rows.append({"leg": part.leg, "part": part.name, "frame": part.frame, "mass_g": part.mass_g,
                     "basis": part.mass_basis, "world_center_mm": center.tolist()})
    masses = np.array([r["mass_g"] for r in rows if r["mass_g"] is not None])
    centers = np.array([r["world_center_mm"] for r in rows if r["mass_g"] is not None])
    subtotal = float(masses.sum())
    return {"angles_deg": np.rad2deg(pose).tolist(), "subtotal_g": subtotal, "target_balance_g": 300 - subtotal,
            "subtotal_com_mm": (masses @ centers / subtotal).tolist(), "parts": rows}


def analyze(urdf: Path, r3_report: Path, motor_step: Path, pitch_step: Path, output: Path, export_step: bool) -> dict:
    r3 = json.loads(r3_report.read_text(encoding="utf-8"))
    for path, label in ((urdf, "urdf"), (motor_step, "motor_step"), (pitch_step, "pitch_step")):
        if hashlib.sha256(path.read_bytes()).hexdigest() != r3[f"{label}_sha256"]:
            raise ValueError(f"Mismatched input for R3: {path.name}")
    robot = RobotModel(urdf.read_bytes())
    zero = np.zeros(8)
    neutral = forward(robot, zero)
    folded = np.deg2rad(np.asarray(FOLDED_POSE_DEG))
    parts = build_parts(robot, r3, motor_step, pitch_step)
    ledger = mass_ledger(robot, parts, zero)
    result = {
        "source_sha256": {label: hashlib.sha256(path.read_bytes()).hexdigest() for label, path in (
            ("urdf", urdf), ("r3_report", r3_report), ("yaw_motor_step", motor_step), ("pitch_servo_step", pitch_step))},
        "URDF_joint_datums": {"continuous_yaw_axes": [j.axis.tolist() for j in robot.active[::2] if j.kind == "continuous"],
                              "pitch_limits_deg": [np.rad2deg(j.limits).tolist() for j in robot.active[1::2]],
                              "neutral_dock_radii_mm": (np.linalg.norm(neutral.connectors.position, axis=-1) * 1000).tolist()},
        "neutral_contacts": assembly_contacts(parts, neutral),
        "single_leg_new_mount_sweep": fixed_mount_sweep(robot, parts),
        "own_pitch_sweep": own_pitch_sweep(robot, parts),
        "historical_fold_cross_leg_contacts": assembly_contacts(parts, forward(robot, folded), cross_leg_only=True),
        "fold_neighborhood_distal_contacts": fold_neighborhood(robot, parts, folded),
        "revision_mm": {"yaw_spindle_shortened": SPINDLE_SHORTENING_MM, "fork_crossbar_axial": CROSSBAR_Z_MM,
                        "fork_crossbar_lateral_x": CROSSBAR_X_MM,
                        "crossbar_relief_top_z": CROSSBAR_RELIEF_TOP_MM,
                        "carbon_stem_center_xy": STEM_CENTER_MM, "carbon_stem_outer_section": STEM_OUTER_MM,
                        "carbon_stem_wall": STEM_WALL_MM,
                        "pinion_support_post_od_id": [2 * radius for radius in PINION_POST_RADII_MM],
                        "compact_pinion_support_floor_z": COMPACT_SUPPORT_FLOOR_MM,
                        "compact_pinion_bearing_floor_z": COMPACT_SUPPORT_BEARING_Z_MM},
        "mass_ledger": {"neutral": ledger, "historical_fold": mass_ledger(robot, parts, folded),
                        "missing_chassis_items": ["common motor and outboard bearing support", "main chassis",
                                                  "battery", "output angle encoders", "control and power boards",
                                                  "wiring and fasteners", "Pitch shafts and spindle clamp hardware"]},
        "scope": "R5 Yaw and R2 Pitch assemblies, their mass estimates, geometry reservations and sampled fit. "
                 "Unbudgeted systems are listed separately from the CAD subtotal.",
    }
    output.mkdir(parents=True, exist_ok=True)
    (output / "r6_integration.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    if export_step:
        write_step(output / "r6_neutral_four_legs.step", [posed_solid(p, frame_at(neutral, p.frame)) for p in parts])
        for part in parts:
            if part.leg == 1 and part.name in {"flanged_spindle", "pitch_yoke", "pitch_fork", "lower_tube",
                                               "outboard_bearing_plate"}:
                write_step(output / f"r6_{part.name}.step", [part.shape])
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--export-step", action="store_true")
    args = parser.parse_args()
    analyze(args.urdf, args.r3_report, args.motor_step, args.pitch_step, args.output, args.export_step)


if __name__ == "__main__":
    main()
