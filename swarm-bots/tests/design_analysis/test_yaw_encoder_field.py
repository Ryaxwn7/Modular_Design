import pytest

from swarmbots.design_analysis.yaw_encoder_field import ring_field_components


def test_free_space_model_matches_mps_side_shaft_example() -> None:
    # MPS shows a 30/20 × 2 mm ring at r=17 mm, Br=0.7 T and zero axial offset.
    radial, tangential = ring_field_components(15, 10, 2, 17, 0, 0.7)
    assert radial == pytest.approx(82, abs=1)
    assert tangential == pytest.approx(18, abs=1)
