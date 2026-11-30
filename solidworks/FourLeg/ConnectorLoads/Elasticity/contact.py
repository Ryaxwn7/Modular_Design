"""Unilateral static contact of the two coincident R18 circular faces."""

import csv
from pathlib import Path

import numpy as np
from scipy.optimize import linprog
from solve import make_mesh


def required_normal(points: np.ndarray, demand: np.ndarray, mu: float) -> float:
    """Smallest compressive contact resultant for the requested in-plane loads and moments."""
    angles = 2 * np.pi * np.arange(16) / 16 if mu else np.zeros(1)
    directions = np.column_stack(
        [mu * np.cos(angles), mu * np.sin(angles), -np.ones_like(angles)]
    )
    f = np.tile(directions, (len(points), 1))
    m = np.cross(np.repeat(points, len(directions), axis=0), f)
    rows = np.column_stack((f[:, :2], m)).T
    rhs = demand[[0, 1, 3, 4, 5]]
    # The unknown centered clamp supplies the remaining axial equilibrium.
    sol = linprog(
        np.ones(len(f)), A_eq=rows, b_eq=rhs, bounds=(0, None), method="highs"
    )
    if sol.status == 2:
        return float("inf")
    if not sol.success or np.max(abs(rows @ sol.x - rhs)) > 1e-7:
        raise RuntimeError(sol.message)
    return float(sol.fun)


def main() -> None:
    mesh, _ = make_mesh(0.6)
    face = mesh.p.T[np.isclose(mesh.p[2], 53.56)]
    points = face - [0, 0, 53.56]
    radius = np.linalg.norm(points[:, :2], axis=1)
    rim = points[radius > 6.49]
    assert len(rim) > 50 and abs(radius.max() - 6.5) < 1e-5
    cases = {
        "compression": (0, 0, -8, 0, 0, 0),
        "tension": (0, 0, 8, 0, 0, 0),
        "pure_shear": (8, 0, 0, 0, 0, 0),
        "pure_torsion": (0, 0, 0, 0, 0, 52),
        "pure_bend": (0, 0, 0, 52, 0, 0),
        "compression_plus_bend": (0, 0, -8, 26, 0, 0),
        "cantilever_reference": (0, 2.974, 0, 297.13, 0, 0),
    }
    result = []
    for mu in (0.0, 0.30):
        for name, values in cases.items():
            f = np.asarray(values)
            n = required_normal(rim, f, mu)
            clamp = max(0.0, n + f[2])
            result.append(
                {
                    "case": name,
                    "friction_assumed": mu,
                    "Fx_N": f[0],
                    "Fy_N": f[1],
                    "Fz_tension_N": f[2],
                    "Mx_Nmm": f[3],
                    "My_Nmm": f[4],
                    "Mz_Nmm": f[5],
                    "no_clamp_feasible": clamp < 1e-7,
                    "normal_needed_N": n,
                    "centered_preload_needed_N": clamp,
                }
            )
            if name == "pure_bend":
                assert abs(n - 52 / 6.5) < 0.06
            if name == "pure_shear" and mu:
                assert abs(n - 8 / mu) < 1e-6
            if name == "tension":
                assert clamp == 8
            if name == "compression_plus_bend":
                assert clamp == 0
            if name == "pure_torsion" and mu == 0:
                assert not np.isfinite(n)
    with (
        Path(__file__)
        .with_name("face_contact.csv")
        .open("w", newline="", encoding="utf-8") as f
    ):
        writer = csv.DictWriter(f, fieldnames=result[0])
        writer.writeheader()
        writer.writerows(result)


if __name__ == "__main__":
    main()
