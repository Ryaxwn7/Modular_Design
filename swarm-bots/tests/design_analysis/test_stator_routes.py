import numpy as np
import pytest


def test_motion_plane_bound_includes_the_interval_minimum() -> None:
    pytest.importorskip("OCP")
    from examples.mechanical_stator_routes import minimum_sinusoid

    neutral, cosine, sine = np.array([3., 0.]), np.array([-2., 1.]), np.array([3., 0.])
    lower = minimum_sinusoid(neutral, cosine, sine, (-np.pi / 2, np.pi / 2))
    np.testing.assert_allclose(lower, (3. - np.sqrt(13), 0.), atol=1e-12)


def test_bezier_bend_and_sample_enclosure() -> None:
    pytest.importorskip("OCP")
    from examples.mechanical_route_stator_leads import curve_points, minimum_bend_radius, profile_gap

    control = np.array([[5., 0., 0.], [5., 2.7614, 0.], [2.7614, 5., 0.], [0., 5., 0.]])
    assert 4.9 < minimum_bend_radius(control) < 5.1
    coarse, sag = curve_points(control, 12)
    fine, _ = curve_points(control, 24)
    assert np.linalg.norm(fine[1::2] - (coarse[1:] + coarse[:-1]) / 2, axis=-1).max() <= sag
    assert profile_gap(np.array([[2., 0., 1.]]), [(np.zeros(3), np.array([0., 0., 1.]), np.array([[4., 6., 0., 2.]]) )], 5.) == 2.
