"""Build a coaxial dynamometer adapter on the R23 Leg 1 bench assembly."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_dual_axis_bench import pose_pitch, shape_cut_half
from examples.mechanical_first_article import export_part
from examples.mechanical_integration import STEM_CENTER_MM, STEM_OUTER_MM, STEM_WALL_MM
from examples.mechanical_mass_budget import signature
from examples.mechanical_single_leg import block, cylinder, placed, shared_volume, write_step
from examples.mechanical_yaw_carrier import combine
from examples.mechanical_yaw_retention import axial, bounding_check, indexed_shapes

JAW_START = 44.80
JAW_END = 55.50
POCKET_START = 51.10
CLAMP_RADIUS = 12.0
FOOT_POCKET_RADIUS = 7.20
FLANGE_END = 59.50
SHAFT_END = 73.50
SHAFT_DIAMETER = 6.0
PITCH_SETUP_ERROR_DEG = 0.05
PITCH_FRAME = "leg_1_lower"


def jaw_and_drive() -> dict[str, TopoDS_Shape]:
    cage = axial(CLAMP_RADIUS, JAW_START, JAW_END)
    square_half = np.asarray(STEM_OUTER_MM) / 2 + .05
    tube_channel = block(np.array([*STEM_CENTER_MM, (JAW_START + POCKET_START) / 2]),
                         np.r_[square_half, (POCKET_START - JAW_START) / 2 + .02])
    cage = combine(cage, tube_channel, cut=True)
    cage = combine(cage, axial(FOOT_POCKET_RADIUS, POCKET_START, JAW_END + .02), cut=True)
    for y in (-8.0, 7.5):
        axis = cylinder((-CLAMP_RADIUS - .02, y, 47.60), (1, 0, 0), 1.40, 2 * CLAMP_RADIUS + .04)
        cage = combine(cage, axis, cut=True)
    drive = combine(axial(CLAMP_RADIUS, JAW_END, FLANGE_END), axial(SHAFT_DIAMETER / 2, FLANGE_END - .02, SHAFT_END))
    for x in (-8.9, 8.9):
        for y in (-2.2, 2.2):
            cage = combine(cage, axial(1.025, JAW_END - 3.50, JAW_END + .02, (x, y)), cut=True)
            drive = combine(drive, axial(1.35, JAW_END - .02, FLANGE_END + .02, (x, y)), cut=True)
    return {"jaw_negative_x": shape_cut_half(cage, 0, STEM_CENTER_MM[0], -1),
            "jaw_positive_x": shape_cut_half(cage, 0, STEM_CENTER_MM[0], 1), "coaxial_drive": drive}


def read_bench(path: Path, interface_solids: dict[str, TopoDS_Shape]) -> dict[str, TopoDS_Shape]:
    """Recognize interface solids in the export, where STEP solid names are absent."""
    interfaces = {name: signature(solid) for name, solid in interface_solids.items()}
    explorer = TopExp_Explorer(read_servo(path)[0], TopAbs_SOLID)
    solids = {}
    while explorer.More():
        shape = explorer.Current()
        properties = signature(shape)
        label = next((name for name, expected in interfaces.items() if np.allclose(properties, expected, rtol=0, atol=1e-4)),
                     f"bench_{len(solids)}")
        if label in solids:
            raise ValueError(f"Repeated interface in {path}: {label}")
        solids[label] = shape
        explorer.Next()
    if missing := interfaces.keys() - solids.keys():
        raise ValueError(f"The bench STEP does not contain the expected neutral interface solids: {sorted(missing)}")
    return solids


def verify_fit(parts: dict[str, TopoDS_Shape], bench: dict[str, TopoDS_Shape]) -> dict:
    mounted = {name: pose_pitch(shape, 0.) for name, shape in parts.items()}
    indexed = indexed_shapes(bench)
    fit_support = {name: hits for name, shape in mounted.items() if (hits := bounding_check(shape, indexed))}
    internal = {name: hits for name, shape in mounted.items()
                if (hits := bounding_check(shape, indexed_shapes({k: s for k, s in mounted.items() if k != name})))}
    if fit_support or internal:
        raise ValueError(f"Installed adapter interference: {fit_support}, {internal}")

    adapter_boxes = indexed_shapes(mounted)
    low_z = min(box.center[2] - box.half[2] for _, _, box in adapter_boxes)
    neighbor_z = max((box.center[2] + box.half[2], name) for name, _, box in indexed if name not in {"lower_tube", "datum_foot"})
    margin = float(low_z - neighbor_z[0])
    if margin <= 0:
        raise ValueError("An unrelated bench solid extends into the adapter's Yaw axial span")

    insertions = (("jaw_negative_x", np.array([-1., 0., 0.]), 16.), ("jaw_positive_x", np.array([1., 0., 0.]), 16.),
                  ("coaxial_drive", np.array([0., 0., 1.]), 12.))
    trials = {}
    for name, direction, travel in insertions:
        obstacles = indexed if name.startswith("jaw") else indexed + indexed_shapes({k: s for k, s in mounted.items() if k != name})
        offsets = np.linspace(0., travel, int(travel * 2) + 1)
        for offset in offsets:
            hits = bounding_check(placed(mounted[name], np.eye(3), direction * offset), obstacles)
            if hits:
                raise ValueError(f"Part {name} interferes at {offset:g} mm: {hits}")
        trials[name] = {"samples": len(offsets), "travel_mm": travel, "outward_direction": direction.tolist()}

    radial_runout_mm = SHAFT_END * np.sin(np.deg2rad(PITCH_SETUP_ERROR_DEG))
    return {"bench_solids": len(bench), "adapter_min_z_in_yaw_frame_mm": float(low_z),
            "other_solid_max_z_in_yaw_frame_mm": float(neighbor_z[0]), "other_solid": neighbor_z[1],
            "continuous_yaw_axial_clearance_mm_at_pitch_zero": margin, "insertion_checks": trials,
            "pitch_error_example_deg": PITCH_SETUP_ERROR_DEG, "coupling_tip_radial_motion_mm_at_example_error": float(radial_runout_mm)}


def load_screen(tube: TopoDS_Shape) -> dict:
    width = float(STEM_OUTER_MM[0])
    wall = STEM_WALL_MM
    median_cell_area = (width - wall)**2
    polar_approx = median_cell_area**2 * wall / (width - wall)
    tube_box = indexed_shapes({"tube": tube})[0][2]
    free_length = float(JAW_START - (tube_box.center[2] - tube_box.half[2]))
    rows = []
    for torque in (.05, .10, .18, .26, .35):
        newton_mm = torque * 1000
        rows.append({"torque_nm": torque, "round_stub_max_shear_mpa": float(16 * newton_mm / (np.pi * SHAFT_DIAMETER**3)),
                     "tube_thin_wall_mean_shear_mpa": newton_mm / (2 * median_cell_area * wall),
                     "tube_twist_deg_at_assumed_g_gpa": {modulus: float(np.rad2deg(newton_mm * free_length / (modulus * 1000 * polar_approx)))
                                                        for modulus in (3, 5, 10)}})
    return {"bench_tube_free_length_mm": free_length, "approximate_tube_torsional_constant_mm4": polar_approx, "load_steps": rows}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--first-article-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    root = args.first_article_dir
    sources = {"bench": root / "leg_1_neutral_on_bench.step", "tube": root / "foot/lower_tube.step", "foot": root / "foot/datum_foot.step"}
    tube, foot = (read_servo(sources[name])[0] for name in ("tube", "foot"))
    bench = read_bench(sources["bench"], {"lower_tube": pose_pitch(tube, 0.), "datum_foot": pose_pitch(foot, 0.)})
    parts = jaw_and_drive()
    fit = verify_fit(parts, bench)
    if shared_volume(parts["coaxial_drive"], foot) > 1e-5:
        raise ValueError("The coaxial driver must bear on the jaws, with the docking trial nested inside the cage")
    report = {"sources_sha256": {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in sources.items()},
              "fit": fit, "load_screen": load_screen(tube),
              "coupling_journal_mm": {"diameter": SHAFT_DIAMETER, "start_z": FLANGE_END, "tip_z": SHAFT_END},
              "parts": [export_part(args.output, Path(f"{name}.step"), PITCH_FRAME, shape, "fixture") for name, shape in parts.items()]}
    write_step(args.output / "adapter_with_foot_and_tube.step", [tube, foot, *parts.values()])
    (args.output / "r24_yaw_dynamic_adapter.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"Pitch zero, continuous Yaw axial clearance: {fit['continuous_yaw_axial_clearance_mm_at_pitch_zero']:.3f} mm")


if __name__ == "__main__":
    main()
