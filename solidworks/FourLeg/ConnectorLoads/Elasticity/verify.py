"""Verify the 3D constitutive model, load equilibrium and refinement on stored runs."""

import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from skfem import Basis, ElementTetP2, ElementVector, MeshTet
from skfem.models.elasticity import linear_elasticity
from solve import CASES, NU, OUT, STEP, E


def test_affine_uniaxial_solution() -> None:
    """Constant uniaxial 5 MPa stress, free Poisson contraction on a unit cube."""
    mesh = MeshTet.init_tensor(*(np.linspace(0, 1, 4) for _ in range(3)))
    basis = Basis(mesh, ElementVector(ElementTetP2()), intorder=2)
    dofs = np.stack(basis.split_indices())
    xyz = basis.doflocs[:, dofs[0]]
    lam, mu = E * NU / ((1 + NU) * (1 - 2 * NU)), E / (2 * (1 + NU))
    k = linear_elasticity(lam, mu).assemble(basis)
    u = np.zeros(basis.N)
    u[dofs] = xyz * np.array([[-NU], [-NU], [1.0]]) * 5 / E
    f = (k @ u)[dofs]
    np.testing.assert_allclose(
        f[:, np.isclose(xyz[2], 1)].sum(axis=1), [0, 0, 5], atol=1e-10
    )
    np.testing.assert_allclose(
        f[:, np.isclose(xyz[2], 0)].sum(axis=1), [0, 0, -5], atol=1e-10
    )
    np.testing.assert_allclose(
        f[:, (xyz[2] > 1e-7) & (xyz[2] < 0.999999)], 0, atol=1e-10
    )
    np.testing.assert_allclose(u @ k @ u, 25 / E, rtol=1e-10)


def test_mesh_study() -> None:
    with Path(__file__).with_name("mesh_study.csv").open() as f:
        rows = list(csv.DictReader(f))
    for support in ("tip_clamped", "bond_flanks_rigid"):
        for case in CASES:
            samples = sorted(
                (r for r in rows if r["support"] == support and r["case"] == case),
                key=lambda r: float(r["h_mm"]),
                reverse=True,
            )
            assert len(samples) == 4
            previous, fine = samples[-2:]
            assert abs(float(previous["work_Nmm"]) / float(fine["work_Nmm"]) - 1) < 0.05
            for r in samples:
                assert 0 < float(r["vm_p95_MPa"]) <= float(r["vm_max_MPa"])
                assert (
                    max(float(r["moment_residual_Nmm"]), float(r["force_residual_N"]))
                    < 1e-5
                )


def test_combined_case_traceability() -> None:
    meta = json.loads((OUT / "inputs.json").read_text())
    cases = OUT.parent / "load_cases.csv"
    assert meta["step_sha256"] == hashlib.sha256(STEP.read_bytes()).hexdigest()
    assert meta["load_cases_sha256"] == hashlib.sha256(cases.read_bytes()).hexdigest()
    with cases.open() as f:
        inputs = [(r["case"], r["port"], r["condition"]) for r in csv.DictReader(f)]
    with (OUT / "robot_load_response.csv").open() as f:
        rows = list(csv.DictReader(f))
    for support in ("tip_clamped", "bond_flanks_rigid"):
        actual = [
            (r["case"], r["port"], r["condition"])
            for r in rows
            if r["support"] == support
        ]
        assert inputs == actual


if __name__ == "__main__":
    test_affine_uniaxial_solution()
    test_mesh_study()
    test_combined_case_traceability()
    print(
        "Affine elasticity patch, 14 refinement comparisons and 56 wrench equilibrium checks passed."
    )
