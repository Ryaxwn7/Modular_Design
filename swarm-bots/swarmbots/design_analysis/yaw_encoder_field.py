"""Free-space field screening for a diametrically magnetized annulus."""

from __future__ import annotations

import numpy as np


def ring_field_components(
    outer_mm: float, inner_mm: float, height_mm: float, radius_mm: float, axial_mm: float, remanence_t: float,
    *, azimuth_nodes: int = 720, height_nodes: int = 24,
) -> tuple[float, float]:
    """Return radial and tangential amplitudes in mT at an external side-shaft sensor.

    Uniform in-plane magnetization creates opposite surface pole densities on
    the outer and inner cylindrical faces. Current, steel and magnet material
    nonlinearities are outside this free-space calculation.
    """
    if not 0 < inner_mm < outer_mm < radius_mm or min(height_mm, remanence_t) <= 0:
        raise ValueError("The ring and external sensing radius must be positive and ordered")
    phi = np.arange(azimuth_nodes) * (2 * np.pi / azimuth_nodes)
    c, s = np.cos(phi), np.sin(phi)
    nodes, weights = np.polynomial.legendre.leggauss(height_nodes)
    dz = axial_mm - nodes[:, None] * height_mm / 2
    field = np.zeros(2)
    for radius, sign in ((outer_mm, 1), (inner_mm, -1)):
        dx, dy = radius_mm - radius * c, -radius * s
        integral = weights[:, None] / (dx**2 + dy**2 + dz**2)**1.5
        field += sign * radius * np.array([(integral * c * dx).sum(), (integral * s * dy).sum()])
    field *= height_mm * remanence_t * 1000 / (4 * azimuth_nodes)
    return abs(float(field[0])), abs(float(field[1]))
