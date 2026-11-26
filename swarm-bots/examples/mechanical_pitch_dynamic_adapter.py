"""Make a substitute Pitch drive shaft that accepts a coaxial dynamometer."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_dual_axis_bench import pose_pitch
from examples.mechanical_first_article import export_part
from examples.mechanical_pitch_retention import DRIVE_FORK, DRIVE_PIN_Y, SHAFT_RADIUS, axial_cylinder, cross_pin, gear_retaining_ring
from examples.mechanical_single_leg import placed, shared_volume, volume, write_step
from examples.mechanical_yaw_carrier import combine
from examples.mechanical_yaw_dynamic_adapter import read_bench
from examples.mechanical_yaw_retention import bounding_check, indexed_shapes

PITCH_FRAME = "leg_1_lower"
CORE_END_MM = DRIVE_FORK[1]
DRIVE_END_MM = 42.0
COUPLING_START_MM = 28.0
COUPLING_DIAMETER_MM = 6.0


def drive_extension() -> TopoDS_Shape:
    neck = axial_cylinder(SHAFT_RADIUS, (CORE_END_MM, COUPLING_START_MM + .02))
    tip = axial_cylinder(COUPLING_DIAMETER_MM / 2, (COUPLING_START_MM, DRIVE_END_MM))
    return combine(neck, tip)


def validate_mount(bench: dict[str, TopoDS_Shape], original: TopoDS_Shape, extension: TopoDS_Shape, shaft: TopoDS_Shape) -> dict:
    baseline = volume(original)
    if abs(shared_volume(shaft, original) - baseline) > 1e-5 or abs(volume(shaft) - baseline - volume(extension)) > 1e-4:
        raise ValueError("Extending the shaft changed the original support, D-flat, or pin geometry")
    removed_shaft = {name: shape for name, shape in bench.items() if name != "drive_shaft"}
    mounted_extension = pose_pitch(extension, 0.)
    if hits := bounding_check(mounted_extension, indexed_shapes(removed_shaft)):
        raise ValueError(f"The full-turn extension intersects existing hardware: {hits}")

    # Both retention features are removed. The bearing, gear, sleeve and fork stay in place.
    release = ("drive_pin", "gear_retaining_ring")
    indexed = indexed_shapes({name: shape for name, shape in removed_shaft.items() if name not in release})
    candidate = pose_pitch(shaft, 0.)
    offsets = np.linspace(0., 12., 49)
    for offset in offsets:
        hits = bounding_check(placed(candidate, np.eye(3), np.array([0., offset, 0.])), indexed)
        if hits:
            raise ValueError(f"Shaft approach at +Y {offset:g} mm interferes with {hits}")
    return {"bench_solids": len(bench), "original_shaft_volume_mm3": baseline, "new_shaft_volume_mm3": volume(shaft),
            "extension_has_no_positive_intersections_for_any_pitch_angle": True,
            "yaw_alignment_deg": 0., "shaft_installation_pitch_deg": 0., "shaft_installation_travel_mm": float(offsets[-1]),
            "shaft_installation_samples": len(offsets), "hardware_removed_for_shaft_swap": release,
            "extension_axial_clearance_to_pin_center_mm": CORE_END_MM - DRIVE_PIN_Y}


def load_screen() -> dict:
    def nominal_shear(torque_nm: float, diameter: float) -> float:
        return float(16 * torque_nm * 1000 / (np.pi * diameter**3))

    return {"torque_nm": [.05, .26, .35],
            "plain_4p98_mm_section_tau_mpa": [nominal_shear(t, 2 * SHAFT_RADIUS) for t in (.05, .26, .35)],
            "plain_6_mm_section_tau_mpa": [nominal_shear(t, COUPLING_DIAMETER_MM) for t in (.05, .26, .35)],
            "cross_hole_diameter_mm": 1.52, "passive_alignment_must_retain_original_axial_float": True}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--first-article-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    root = args.first_article_dir
    inputs = {"bench": root / "leg_1_neutral_on_bench.step", "standard_shaft": root / "pitch/pitch_drive_stub_shaft.step",
              "drive_sleeve": root / "pitch/pitch_drive_key_sleeve.step", "driven_gear": root / "pitch/driven_blank.step"}
    original = read_servo(inputs["standard_shaft"])[0]
    pin = cross_pin(.75, DRIVE_PIN_Y)
    ring = gear_retaining_ring()
    bench = read_bench(inputs["bench"], {name: pose_pitch(shape, 0.) for name, shape in (
        ("drive_shaft", original), ("drive_pin", pin), ("gear_retaining_ring", ring),
    )})
    full_extension = drive_extension()
    shaft = combine(original, full_extension)
    geometry = validate_mount(bench, original, full_extension, shaft)
    report = {"sources_sha256": {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in inputs.items()},
              "geometry": geometry, "load_screen": load_screen(),
              "part": export_part(args.output, Path("pitch_dynamometer_shaft.step"), PITCH_FRAME, shaft, "fixture"),
              "coupling_journal_mm": {"diameter": COUPLING_DIAMETER_MM, "start_y": COUPLING_START_MM, "tip_y": DRIVE_END_MM}}
    write_step(args.output / "pitch_drive_reference.step",
               [shaft, pin, ring, read_servo(inputs["drive_sleeve"])[0], read_servo(inputs["driven_gear"])[0]])
    (args.output / "r25_pitch_dynamic_adapter.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"Pitch dynamometer shaft, {geometry['shaft_installation_samples']} insertion samples passed")


if __name__ == "__main__":
    main()
