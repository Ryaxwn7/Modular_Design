import math

import pytest

from examples.mechanical_bench_alignment import check_axis, input_template, stiffness_screen

PITCH_DESIGN = {"tip_radius_mm": 42., "journal_length_mm": 14., "gear_center_mm": 9., "gear_pitch_radius_mm": 4.5}


def measured_pitch() -> dict:
    row = input_template()["pitch"]
    row["coupler"] = {"part_and_rating_reference": "test-only combined envelope", "combined_radial_mm": .10,
                      "combined_angular_deg": .25, "combined_axial_mm": .20}
    row["alignment"] = {"center_offset_at_journal_root_mm": .01, "tilt_deg": .03, "journal_orbit_mm": .01,
                        "inactive_axis_error_deg": .05, "axial_offset_mm": -.02}
    positions = {"lower_stop_mm": -.05, "neutral_mm": 0., "upper_stop_mm": .05}
    row["axial_positions_before"] = positions.copy()
    row["axial_positions_after"] = positions.copy()
    row["position_difference_uncertainty_mm"] = .005
    for case in row["gear_center_distance"]:
        case.update({"distance_mm": 9., "uncertainty_mm": .005})
    return row


def test_blank_and_unverified_coupler_conditions_remain_pending() -> None:
    assert check_axis(input_template()["pitch"], PITCH_DESIGN)["status"] == "pending"
    row = measured_pitch()
    row["coupler"]["part_and_rating_reference"] = None
    assert check_axis(row, PITCH_DESIGN)["status"] == "pending"


def test_passing_alignment_checks_angle_and_a_signed_peak_gear_load() -> None:
    row = measured_pitch()
    checked = check_axis(row, PITCH_DESIGN)
    assert checked["status"] == "pass"
    assert checked["coupling"]["inactive_axis_tip_transverse_mm"] == pytest.approx(42 * math.sin(math.radians(.05)))
    assert checked["coupling"]["required_radial_angular_axial"][0] > .01 + .01 + 42 * math.sin(math.radians(.05))
    row["gear_center_distance"][-1]["distance_mm"] = 8.974
    failed = check_axis(row, PITCH_DESIGN)
    assert failed["gear_center_distance"]["measurements"][-1]["remaining_mm"] == pytest.approx(-.001)
    assert failed["status"] == "fail"


def test_total_endplay_can_hide_a_shifted_axial_datum() -> None:
    row = measured_pitch()
    row["axial_positions_after"] = {name: value + .02 for name, value in row["axial_positions_before"].items()}
    result = check_axis(row, PITCH_DESIGN)["axial_float"]
    assert result["free_travel_before_mm"] == pytest.approx(result["free_travel_after_mm"])
    assert result["status"] == "fail"
    assert stiffness_screen(PITCH_DESIGN)[-1]["minimum_effective_radial_stiffness_n_per_mm"] is None
