"""Screen measured dynamometer alignment, axial float, and gear center distances."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from collections.abc import Iterable
from pathlib import Path

TORSION_CASES_NM = (0., .26, -.26, .35, -.35)
CENTER_TOLERANCE_MM = .03
COUPLING_FIELDS = ("combined_radial_mm", "combined_angular_deg", "combined_axial_mm")
ALIGNMENT_FIELDS = ("center_offset_at_journal_root_mm", "tilt_deg", "journal_orbit_mm", "inactive_axis_error_deg", "axial_offset_mm")
TRAVEL_FIELDS = ("lower_stop_mm", "neutral_mm", "upper_stop_mm")


def input_template() -> dict:
    return {axis: {"coupler": {"part_and_rating_reference": None, **dict.fromkeys(COUPLING_FIELDS)},
                   "alignment": dict.fromkeys(ALIGNMENT_FIELDS),
                   "axial_positions_before": dict.fromkeys(TRAVEL_FIELDS), "axial_positions_after": dict.fromkeys(TRAVEL_FIELDS),
                   "position_difference_uncertainty_mm": None,
                   "gear_center_distance": [{"torque_nm": torque, "distance_mm": None, "uncertainty_mm": None}
                                            for torque in TORSION_CASES_NM]}
            for axis in ("yaw", "pitch")}


def measured(row: dict, fields: tuple[str, ...], *, signed: tuple[str, ...] = ()) -> list[float] | None:
    values = [row.get(field) for field in fields]
    if any(value is None for value in values):
        return None
    for field, value in zip(fields, values, strict=True):
        if type(value) not in (int, float) or not math.isfinite(value) or (field not in signed and value < 0):
            raise ValueError(f"Invalid measurement for {field}: {value}")
    return values


def gear_distance(rows: list[dict], nominal_mm: float) -> dict:
    result = []
    for torque in TORSION_CASES_NM:
        candidates = [row for row in rows if row.get("torque_nm") == torque]
        if len(candidates) > 1:
            raise ValueError(f"Duplicate gear distance measurement at {torque:g} N·m")
        values = measured(candidates[0] if candidates else {}, ("distance_mm", "uncertainty_mm"))
        if values is None:
            result.append({"torque_nm": torque, "status": "pending"})
            continue
        distance, error = values
        remaining = CENTER_TOLERANCE_MM - abs(distance - nominal_mm) - error
        result.append({"torque_nm": torque, "remaining_mm": remaining, "status": "pass" if remaining >= -1e-12 else "fail"})
    return {"measurements": result, "status": combine_status(row["status"] for row in result)}


def combine_status(checks: Iterable[str]) -> str:
    states = set(checks)
    return "fail" if "fail" in states else "pending" if "pending" in states else "pass"


def check_axis(axis: dict, design: dict) -> dict:
    coupler = axis.get("coupler", {})
    limit = measured(coupler, COUPLING_FIELDS)
    setup = measured(axis.get("alignment", {}), ALIGNMENT_FIELDS, signed=("axial_offset_mm",))
    before = measured(axis.get("axial_positions_before", {}), TRAVEL_FIELDS, signed=TRAVEL_FIELDS)
    after = measured(axis.get("axial_positions_after", {}), TRAVEL_FIELDS, signed=TRAVEL_FIELDS)
    tolerance = measured(axis, ("position_difference_uncertainty_mm",))
    clearance: dict = {"status": "pending"}
    float_check: dict = {"status": "pending"}
    for positions in (before, after):
        if positions is not None and not positions[0] <= positions[1] <= positions[2]:
            raise ValueError("Axial lower stop, neutral, and upper stop must share a datum and be ordered")
    if before is not None and after is not None and tolerance is not None:
        differences = [b - a for a, b in zip(before, after, strict=True)]
        free_before, free_after = before[2] - before[0], after[2] - after[0]
        fail = min(free_before, free_after) <= 0 or max(map(abs, differences)) > tolerance[0] + 1e-12
        float_check = {"status": "fail" if fail else "pass", "datum_and_stop_changes_mm": differences,
                       "free_travel_before_mm": free_before, "free_travel_after_mm": free_after}
    if coupler.get("part_and_rating_reference") and limit is not None and setup is not None and before is not None:
        offset, tilt, orbit, inactive, axial = setup
        if tilt + inactive >= 90:
            raise ValueError("Expected a near-coaxial fixture")
        alpha, delta, total_angle = map(math.radians, (tilt, inactive, tilt + inactive))
        tip_transverse = design["tip_radius_mm"] * math.sin(delta)
        tip_axial = design["tip_radius_mm"] * (1. - math.cos(delta))
        float_excursion = max(before[1] - before[0], before[2] - before[1])
        radial = (offset + design["journal_length_mm"] * math.tan(alpha) + orbit + tip_transverse
                  + tip_axial * math.sin(alpha) + float_excursion * math.sin(total_angle))
        axial = abs(axial) + float_excursion + tip_axial + tip_transverse * math.sin(alpha) + orbit * math.sin(total_angle)
        demand = (radial, tilt + inactive, axial)
        remaining = [allowed - used for allowed, used in zip(limit, demand, strict=True)]
        clearance = {"status": "pass" if min(remaining) >= -1e-12 else "fail", "required_radial_angular_axial": demand,
                     "remaining_radial_angular_axial": remaining, "inactive_axis_tip_transverse_mm": tip_transverse}
    gears = gear_distance(axis.get("gear_center_distance", []), design["gear_center_mm"])
    return {"status": combine_status((clearance["status"], float_check["status"], gears["status"])),
            "coupling": clearance, "axial_float": float_check, "gear_center_distance": gears}


def stiffness_screen(design: dict) -> list[dict]:
    # For 20° spur gears the radial tooth force is the tangential force times tan(20°).
    radial_force = .35 * 1000 / design["gear_pitch_radius_mm"] * math.tan(math.radians(20.))
    rows = []
    for center_error in (0., .01, .02, .025):
        remaining = CENTER_TOLERANCE_MM - center_error - .005
        rows.append({"unloaded_center_error_mm": center_error, "measurement_uncertainty_mm": .005,
                     "tooth_separating_force_n_at_0p35_nm": radial_force,
                     "minimum_effective_radial_stiffness_n_per_mm": radial_force / remaining if remaining > 1e-12 else None})
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--yaw-adapter-report", type=Path, required=True)
    parser.add_argument("--pitch-adapter-report", type=Path, required=True)
    parser.add_argument("--measurements", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    sources = {"yaw": args.yaw_adapter_report.read_bytes(), "pitch": args.pitch_adapter_report.read_bytes()}
    yaw, pitch = (json.loads(sources[name])["coupling_journal_mm"] for name in ("yaw", "pitch"))
    designs = {"yaw": {"tip_radius_mm": yaw["tip_z"], "journal_length_mm": yaw["tip_z"] - yaw["start_z"],
                       "gear_center_mm": 16.8, "gear_pitch_radius_mm": 14.},
               "pitch": {"tip_radius_mm": pitch["tip_y"], "journal_length_mm": pitch["tip_y"] - pitch["start_y"],
                         "gear_center_mm": 9., "gear_pitch_radius_mm": 4.5}}
    data = input_template() if args.measurements is None else json.loads(args.measurements.read_bytes())
    args.output.mkdir(parents=True, exist_ok=True)
    if args.measurements is None:
        (args.output / "alignment_measurements.json").write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    report = {"adapter_sha256": {name: hashlib.sha256(raw).hexdigest() for name, raw in sources.items()},
              "gear_center_tolerance_mm": CENTER_TOLERANCE_MM,
              "axes": {name: {"design": design, "stiffness_screen": stiffness_screen(design),
                              **check_axis(data.get(name, {}), design)} for name, design in designs.items()}}
    (args.output / "r26_bench_alignment.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print("  ".join(f"{name}: {result['status']}" for name, result in report["axes"].items()))


if __name__ == "__main__":
    main()
