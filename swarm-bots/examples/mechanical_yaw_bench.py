"""Build an isolated Yaw load fixture and verify the provisional involute tooth profiles."""

from __future__ import annotations

import argparse
import hashlib
import json
from itertools import combinations, product
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_Pnt, gp_Vec
from shapely import affinity
from shapely.geometry import Polygon

from examples.mechanical_cad_screen import read_servo, yaw_rotation
from examples.mechanical_single_leg import annulus, block, cylinder, placed, shared_volume, write_step
from examples.mechanical_yaw_carrier import BRIDGES, cassette, combine, gear_parts
from examples.mechanical_yaw_driveline import Mount, Trial, drivetrain, feature_shape, motor_in_mount, placed_boxes, reservations

MODULE = 0.4
ALPHA = np.deg2rad(20)
BACKLASH = 0.06
GEAR_WIDTH = 3.5
SLIP_RING_RECESS_MM = 1.5
COMPACT_SUPPORT_FLOOR_MM = 0.7
COMPACT_SUPPORT_BEARING_Z_MM = 1.35
OUTBOARD_BEARING_WIDTH_MM = 2.5


def polar(radius: float, angles: np.ndarray) -> np.ndarray:
    return radius * np.column_stack((np.cos(angles), np.sin(angles)))


def outline(teeth: int, shift: float, backlash: float, *, module: float = MODULE) -> np.ndarray:
    """Closed ideal involute polygon. The below-base segment reserves room for a cutter fillet."""
    pitch_r = module * teeth / 2
    base_r = pitch_r * np.cos(ALPHA)
    tip = module * (teeth / 2 + 1 + shift)
    root = module * (teeth / 2 - 1.25 + shift)
    involute_r = np.linspace(max(root, base_r), tip, 18)
    pressure = np.arccos(np.clip(base_r / involute_r, 0, 1))
    half_angle = np.pi / (2 * teeth) + 2 * shift * np.tan(ALPHA) / teeth - backlash / (4 * pitch_r)
    flank = half_angle + np.tan(ALPHA) - ALPHA - (np.tan(pressure) - pressure)
    one = [
        polar(root, np.linspace(-np.pi / teeth, -flank[0], 5, endpoint=False)),
        polar(root, np.array([-flank[0]])),
        np.column_stack((involute_r * np.cos(flank), -involute_r * np.sin(flank))),
        polar(tip, np.linspace(-flank[-1], flank[-1], 7)[1:-1]),
        np.column_stack((involute_r * np.cos(flank), involute_r * np.sin(flank)))[::-1],
        polar(root, np.linspace(flank[0], np.pi / teeth, 5, endpoint=False)),
    ]
    polygon = np.concatenate(one)
    polygon = polygon[np.r_[True, np.linalg.norm(np.diff(polygon, axis=0), axis=1) > 1e-8]]
    result = [polygon @ yaw_rotation(np.array(k * 2 * np.pi / teeth))[:2, :2].T for k in range(teeth)]
    return np.concatenate(result)


def extrude(points: np.ndarray, bottom: float, thickness: float) -> TopoDS_Shape:
    wire = BRepBuilderAPI_MakePolygon()
    for x, y in points:
        wire.Add(gp_Pnt(x, y, bottom))
    wire.Close()
    face = BRepBuilderAPI_MakeFace(wire.Wire())
    if not face.IsDone():
        raise RuntimeError("Invalid gear outline")
    return BRepPrimAPI_MakePrism(face.Face(), gp_Vec(0, 0, thickness)).Shape()


def check_mesh(driver: np.ndarray, driven: np.ndarray, axis: float, *, teeth: tuple[int, int] = (14, 70)) -> list[dict]:
    a, b = Polygon(driver), Polygon(driven)
    if not a.is_valid or not b.is_valid:
        raise ValueError("Invalid involute profile")
    rows = []
    for distance in (axis - 0.03, axis, axis + 0.03):
        for clock in (-0.05, 0, 0.05):
            areas, gaps = [], []
            for offset in np.linspace(0, 360 / teeth[0], 145):
                pinion = affinity.rotate(a, offset, origin=(0, 0))
                wheel_angle = 180 / teeth[1] - offset * teeth[0] / teeth[1] + clock
                wheel = affinity.translate(affinity.rotate(b, wheel_angle, origin=(0, 0)), xoff=distance)
                areas.append(pinion.intersection(wheel).area)
                gaps.append(pinion.distance(wheel))
            rows.append({"axis_mm": distance, "driven_phase_offset_deg": clock, "samples": len(gaps),
                         "maximum_polygon_intersection_area_mm2": max(areas), "minimum_gap_mm": min(gaps)})
    return rows


def ring_and_pinion(plane: float, driver: np.ndarray, driven: np.ndarray,
                    mount: Mount) -> tuple[TopoDS_Shape, TopoDS_Shape]:
    bottom = plane - GEAR_WIDTH / 2
    disk = extrude(driven, bottom, GEAR_WIDTH)
    ring = combine(disk, cylinder((0, 0, bottom - 0.01), (0, 0, 1), 12.6, GEAR_WIDTH + 0.02), cut=True)
    raw = extrude(driver, bottom, GEAR_WIDTH)
    sleeve = cylinder((0, 0, -0.35), (0, 0, 1), 2.45, 1.65)
    journal = cylinder((0, 0, 1.14), (0, 0, 1), 1.5, 4.86)
    pinion = combine(combine(raw, sleeve), journal)
    axle = mount.boxes[1].center
    phi = np.arctan2(-axle[1], -axle[0])
    pinion = placed(pinion, yaw_rotation(np.array(phi)), np.r_[axle[:2], 0])
    ring = placed(ring, yaw_rotation(np.array(phi + np.pi / 70)), np.zeros(3))

    # Above z=-2.8 the measured D-flat faces the source +Y direction; below it use round relief.
    bore = cylinder((0, 0, -2.81), (0, 0, 1), 1.54, 3.86)
    flat = block(np.array([0, 1.54, -0.88]), np.array([2, 0.50, 2]))
    bore = combine(bore, flat, cut=True)
    bore_frame = mount.boxes[1].axes @ np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    pinion = combine(pinion, placed(bore, bore_frame, np.r_[axle[:2], 0]), cut=True)
    relief = cylinder((*axle[:2], bottom - 0.01), (0, 0, 1), 1.54, -2.80 - bottom + 0.02)
    pinion = combine(pinion, relief, cut=True)
    return ring, pinion


def compact_pinion_support(columns_xy: list[tuple[float, float]], screw_radius: float) -> TopoDS_Shape:
    floor = COMPACT_SUPPORT_FLOOR_MM
    bearing_z = COMPACT_SUPPORT_BEARING_Z_MM
    rib_height = 1.5
    top = bearing_z + OUTBOARD_BEARING_WIDTH_MM
    normal = (0, 0, 1)
    support = cylinder((0, 0, floor), normal, 3.75, top - floor)
    for x, y in columns_xy:
        rib = block(np.array([0, 0, floor + rib_height / 2]), np.array([np.hypot(x, y) / 2, 1.4, rib_height / 2]))
        rib = placed(rib, yaw_rotation(np.arctan2(y, x)), np.array([x / 2, y / 2, 0]))
        ear = cylinder((x, y, floor), normal, 1.75, rib_height)
        screw = cylinder((x, y, floor - 0.01), normal, screw_radius, rib_height + 0.02)
        support = combine(combine(combine(support, rib), ear), screw, cut=True)
    sleeve_relief = cylinder((0, 0, floor - 0.01), normal, 2.6, top - floor + 0.02)
    bearing_seat = cylinder((0, 0, bearing_z), normal, 3.0, OUTBOARD_BEARING_WIDTH_MM + 0.01)
    return combine(combine(support, sleeve_relief, cut=True), bearing_seat, cut=True)


def mounting_parts(plane: float, mount: Mount, *, pinion_post_radius: float = 2.3,
                   pinion_post_bore_radius: float = 1.3, compact_support: bool = False) -> tuple[dict[str, TopoDS_Shape], list]:
    parts = {}
    bolts = []
    base = block(np.array([0, 5, -47.5]), np.array([43, 34, 2.5]))
    for x, y in product((-35, 35), (-22, 31)):
        base = combine(base, cylinder((x, y, -50.01), (0, 0, 1), 1.65, 5.02), cut=True)
    for number, (azimuth, radius) in enumerate(BRIDGES[0], 1):
        projected = yaw_rotation(np.deg2rad(azimuth)) @ [radius, 0, 0]
        xy = projected[:2]
        top = plane - 7.25
        parts[f"cradle_post_{number}"] = annulus((*xy, -45), (0, 0, 1), 2.65, 1.1, top + 45)
        bolts.append(xy.tolist())
        base = combine(base, cylinder((*xy, -50.01), (0, 0, 1), 1.1, 5.02), cut=True)
    parts["base"] = base

    shaft_center = mount.boxes[1].center
    local_rotation = mount.boxes[1].axes
    motor_x = local_rotation[:, 1]  # source STEP mounting-hole axis
    motor_y = -local_rotation[:, 0]
    normal = np.array([0., 0., 1.])
    motor_frame = np.column_stack((motor_x, motor_y, normal))
    plate = block(np.array([-2.75, 0, -7]), np.array([9.25, 7, 1]))
    column_points = [(-9.2, -4.25), (-9.2, 4.25)]
    for x, y, radius in [(0, 0, 2.5), (-4.5, 0, .9), (4.5, 0, .9),
                        *[(x, y, 1.3) for x, y in column_points]]:
        plate = combine(plate, cylinder((x, y, -8.01), (0, 0, 1), radius, 2.02), cut=True)
    if compact_support:
        support = compact_pinion_support(column_points, pinion_post_bore_radius)
        support_bottom = COMPACT_SUPPORT_FLOOR_MM
    else:
        support = block(np.array([-4.0, 0, 4]), np.array([8, 7, 1.5]))
        support = combine(support, cylinder((0, 0, 2.49), (0, 0, 1), 3.0, 3.02), cut=True)
        for x, y in column_points:
            support = combine(support, cylinder((x, y, 2.49), (0, 0, 1), 1.3, 3.02), cut=True)
        support_bottom = 2.5
    for number, (x, y) in enumerate(column_points, 1):
        xy = shaft_center[:2] + x * motor_x[:2] + y * motor_y[:2]
        parts[f"motor_post_{number}"] = annulus((*xy, -45), (0, 0, 1), 2.3, 1.3, 37)
        parts[f"pinion_post_{number}"] = annulus(
            (*xy, -6), (0, 0, 1), pinion_post_radius, pinion_post_bore_radius, support_bottom + 6,
        )
        parts["base"] = combine(parts["base"], cylinder((*xy, -50.01), (0, 0, 1), 1.3, 5.02), cut=True)
    parts["motor_face_plate"] = placed(plate, motor_frame, np.r_[shaft_center[:2], 0])
    parts["outboard_bearing_plate"] = placed(support, motor_frame, np.r_[shaft_center[:2], 0])

    # The hub joins the 50 mm lever to the original 8 mm spindle. Force is applied tangent to the shaft.
    lever = combine(cylinder((0, 0, 16), (0, 0, 1), 6.5, 5),
                    block(np.array([26, 0, 18.5]), np.array([29, 3, 2.5])))
    for x, radius in ((0, 4.05), (50, 1.6)):
        lever = combine(lever, cylinder((x, 0, 15.99), (0, 0, 1), radius, 5.02), cut=True)
    lever = combine(lever, block(np.array([-6.75, 0, 18.5]), np.array([2.75, 4.5, 2.5])))
    lever = combine(lever, cylinder((0, 0, 15.99), (0, 0, 1), 4.05, 5.02), cut=True)
    lever = combine(lever, block(np.array([-7.25, 0, 18.5]), np.array([3.25, 0.30, 3])), cut=True)
    lever = combine(lever, cylinder((-7.5, -4.51, 18.5), (0, 1, 0), 1.15, 9.02), cut=True)
    parts["torque_arm_50mm"] = lever
    return parts, bolts


def couple_driven_parts(ring: TopoDS_Shape, hub: TopoDS_Shape, stem: TopoDS_Shape,
                         plane: float) -> dict[str, TopoDS_Shape]:
    """Positive-drive features that separate the rotor from the bearings during installation."""
    z0 = plane - GEAR_WIDTH / 2
    flange = annulus((0, 0, z0 - 1.5), (0, 0, 1), 7, 2.5, 1.5)
    flange = combine(stem, flange)
    lower = annulus((0, 0, z0 - 0.6), (0, 0, 1), 13.1, 8.8, 0.6)
    upper = annulus((0, 0, z0 + GEAR_WIDTH), (0, 0, 1), 13.1, 8.8, 0.6)
    for angle in np.deg2rad(np.arange(0, 360, 90)):
        spin = yaw_rotation(angle)
        dog = block(np.array([12.1, 0, plane]), np.array([0.80, 1.25, GEAR_WIDTH / 2]))
        pocket = block(np.array([12.1, 0, plane]), np.array([0.84, 1.29, GEAR_WIDTH / 2 + 0.01]))
        ring = combine(ring, placed(dog, spin, np.zeros(3)))
        hub = combine(hub, placed(pocket, spin, np.zeros(3)), cut=True)
        flange_xy = spin @ [5.6, 0, 0]
        axle_hole = cylinder((*flange_xy[:2], z0 - 1.51), (0, 0, 1), 0.90, GEAR_WIDTH + 1.52)
        flange, hub = combine(flange, axle_hole, cut=True), combine(hub, axle_hole, cut=True)
        retainer_xy = spin @ [10, 0, 0]
        retainer_hole = cylinder((*retainer_xy[:2], z0 - 0.61), (0, 0, 1), 0.90, GEAR_WIDTH + 1.22)
        hub = combine(hub, retainer_hole, cut=True)
        lower, upper = combine(lower, retainer_hole, cut=True), combine(upper, retainer_hole, cut=True)
    return {"toothed_ring": ring, "aluminum_hub": hub, "flanged_spindle": flange,
            "lower_rim_retainer": lower, "upper_rim_retainer": upper}


def analyze(motor_step: Path, report: Path, output: Path) -> dict:
    r3 = json.loads(report.read_text(encoding="utf-8"))
    digest = hashlib.sha256(motor_step.read_bytes()).hexdigest()
    if digest != r3["motor_step_sha256"]:
        raise ValueError("The bench requires the R3 Pololu motor revision")
    selected = r3["candidate_combined"]
    trial = Trial(*(selected[k] for k in ("teeth", "module", "plane_mm", "mesh")))
    placement = r3["combined_detail"]["mounts"][0]
    pivot = SimpleNamespace(rotation=np.eye(3), position=np.zeros(3))
    mount = Mount(placed_boxes(drivetrain(trial, placement["side"]), pivot, placement["azimuth_deg"]),
                  placement["side"], placement["azimuth_deg"], 0, 0)
    _, halves = cassette(pivot, trial.plane_mm, BRIDGES[0])
    source, _, _ = read_servo(motor_step)
    motor = motor_in_mount(source, mount)
    driver, driven = outline(14, 0.30, BACKLASH), outline(70, -0.30, BACKLASH)
    series = check_mesh(driver, driven, trial.distance)
    ring, pinion = ring_and_pinion(trial.plane_mm, driver, driven, mount)
    _, hub, _ = gear_parts(trial.plane_mm, trial)
    fixture, post_coords = mounting_parts(trial.plane_mm, mount)
    supports = [feature_shape(part) for part in reservations(trial.plane_mm, 20.6)]
    # Leave an axial wire transition without shortening the spindle through the inner bearing.
    supports[-1] = placed(supports[-1], np.eye(3), np.array([0, 0, -SLIP_RING_RECESS_MM]))
    driven_parts = couple_driven_parts(ring, hub, supports[0], trial.plane_mm)
    mechanism = {"pololu": motor, "cradle_inner": halves[0], "cradle_outer": halves[1],
                 "pinion": pinion, **driven_parts,
                 **dict(zip(("bearing_inner", "bearing_outer", "slip_ring"), supports[1:], strict=True))}
    axle = mount.boxes[1].center
    mechanism["outboard_bearing"] = annulus((*axle[:2], 2.5), (0, 0, 1), 3.0, 1.5, 2.5)
    overlap = []
    for (name, solid), (other, part) in product(fixture.items(), mechanism.items()):
        common = shared_volume(solid, part)
        if common > 1e-5:
            overlap.append({"fixture_part": name, "mechanism_part": other, "intersection_mm3": common})
    internal_clearances = {
        "pololu_to_pinion_mm3": shared_volume(motor, pinion),
        "pinion_to_outboard_bearing_mm3": shared_volume(pinion, mechanism["outboard_bearing"]),
    }
    drive_clearance = []
    for name, shape in driven_parts.items():
        for other, other_shape in mechanism.items():
            if other == name:
                continue
            value = shared_volume(shape, other_shape)
            if value > 1e-6:
                drive_clearance.append({"driven_part": name, "with": other, "intersection_mm3": value})
    fixture_overlap = []
    for (name, solid), (other, part) in combinations(fixture.items(), 2):
        value = shared_volume(solid, part)
        if value > 1e-6:
            fixture_overlap.append({"first": name, "second": other, "intersection_mm3": value})
    for part in [*driven_parts.values(), pinion, *fixture.values()]:
        if not BRepCheck_Analyzer(part).IsValid():
            raise RuntimeError("A bench part has invalid topology")
    output.mkdir(parents=True, exist_ok=True)
    write_step(output / "r5_yaw_bench_assembly.step", [*mechanism.values(), *fixture.values()])
    for name, part in [*fixture.items(), *driven_parts.items(), ("pinion", pinion)]:
        write_step(output / f"{name}.step", [part])
    result = {
        "source_motor_sha256": digest, "source_r3_report_sha256": hashlib.sha256(report.read_bytes()).hexdigest(),
        "fixture_against_mechanism_intersections": overlap, "pinion_interface": internal_clearances,
        "fixed_fixture_pair_intersections": fixture_overlap, "driven_part_intersections": drive_clearance,
        "tooth_mesh": series,
        "tooth_model": {"module_mm": MODULE, "backlash_target_mm": BACKLASH, "face_width_mm": GEAR_WIDTH,
                       "scope": "Ideal profile polygons. Nominal D-pocket and outboard journal; cutter fillets and fits open."},
        "mount_reference": {"cradle_post_xy_mm": post_coords, "lever_radius_mm": 50,
                            "slip_ring_recess_from_r3_mm": SLIP_RING_RECESS_MM,
                            "slip_ring_to_spindle_axial_gap_mm": SLIP_RING_RECESS_MM - 1.0},
        "torque_force_points": [{"target_nm": value, "tangent_force_n": value / 0.05}
                                for value in (0.05, 0.10, 0.18, 0.26, 0.35)],
        "scope": "Tethered single-Yaw prototype with outboard pinion support. Fasteners, encoder, shaft "
                 "retention, fits and endurance tests are still open.",
    }
    (output / "r5_bench.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("motor-step", "r3-report", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    analyze(args.motor_step, args.r3_report, args.output)


if __name__ == "__main__":
    main()
