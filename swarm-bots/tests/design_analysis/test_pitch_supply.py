from math import inf

import pytest

from swarmbots.design_analysis.pitch_supply import pitch_voltage, wire_screen


def test_open_supply_contact_transfers_the_entire_load_to_the_other_ring() -> None:
    outcome = pitch_voltage(1.5, 7.4, (0.1, inf), (0.1, 0.1), 0.01)
    assert outcome["vp_ring_a"] == pytest.approx((1.5, 0.0))
    assert outcome["gnd_ring_a"] == pytest.approx((0.75, 0.75))
    assert outcome["plug_voltage_v"] == pytest.approx(7.145)
    assert not outcome["within_ring_rating"]
    with pytest.raises(ValueError, match="conduct"):
        pitch_voltage(1.5, 7.4, (inf, inf), (0.1, 0.1), 0.01)


def test_six_and_eight_ring_capacity_at_two_amps_with_mismatched_paths() -> None:
    results = wire_screen(80)["wire_only_by_temperature_c"]["20"]
    s06 = results["mismatched"][-1]
    s08 = results["s08_mismatched"][-1]

    assert s06["max_ring_a"] == pytest.approx(1.2)
    assert not s06["within_ring_rating"]
    assert s08["max_ring_a"] == pytest.approx(6 / 7)
    assert s08["within_ring_rating"]
    assert not results["s08_positive_open_and_mismatched"]["within_ring_rating"]
