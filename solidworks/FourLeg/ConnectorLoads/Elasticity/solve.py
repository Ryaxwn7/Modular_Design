"""Small-strain 3D elastic reference solutions for the archived R18 foot (mm, N, MPa)."""

from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path

import gmsh
import numpy as np
import scipy
import skfem
from scipy.sparse.linalg import splu
from skfem import Basis, ElementTetP2, ElementVector, FacetBasis, LinearForm, MeshTet
from skfem.models.elasticity import linear_elasticity

OUT = Path(__file__).resolve().parent
STEP = (
    OUT.parents[3]
    / "swarm-bots/runs/mechanical_design_300g/r18_foot_datum/r18_datum_foot.step"
)
E, NU = 71000.0, 0.33
CASES = {
    "tension_8N": (0, 0, 8, 0, 0, 0),
    "shear_X_8N": (8, 0, 0, 0, 0, 0),
    "shear_Y_8N": (0, 8, 0, 0, 0, 0),
    "twist_52Nmm": (0, 0, 0, 0, 0, 52),
    "bend_X_52Nmm": (0, 0, 0, 52, 0, 0),
    "bend_Y_52Nmm": (0, 0, 0, 0, 52, 0),
    "cantilever_reference": (0, 2.974, 0, 297.13, 0, 0),
}


def make_mesh(size: float) -> tuple[MeshTet, float]:
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setNumber("General.NumThreads", 1)
        gmsh.model.add("R18")
        volumes = gmsh.model.occ.importShapes(str(STEP))
        gmsh.model.occ.synchronize()
        assert len(volumes) == 1 and volumes[0][0] == 3
        volume = gmsh.model.occ.getMass(*volumes[0])
        gmsh.option.setNumber("Mesh.MeshSizeMin", size * 0.35)
        gmsh.option.setNumber("Mesh.MeshSizeMax", size)
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0)
        box = gmsh.model.mesh.field.add("Box")
        settings = {
            "XMin": -3.3,
            "XMax": -0.7,
            "YMin": -4.55,
            "YMax": -1.95,
            "ZMin": 51.1,
            "ZMax": 51.9,
            "VIn": size * 0.35,
            "VOut": size,
            "Thickness": 1.1,
        }
        for key, value in settings.items():
            gmsh.model.mesh.field.setNumber(box, key, value)
        gmsh.model.mesh.field.setAsBackgroundMesh(box)
        gmsh.model.mesh.generate(3)
        tags, coords, _ = gmsh.model.mesh.getNodes()
        _, nodes = gmsh.model.mesh.getElementsByType(4)
        order = np.argsort(tags)
        connectivity = order[np.searchsorted(tags[order], nodes)]
        return MeshTet(coords.reshape(-1, 3).T, connectivity.reshape(-1, 4).T), volume
    finally:
        gmsh.finalize()


def surface_load(face: FacetBasis, wrench: tuple) -> np.ndarray:
    weights = face.dx.ravel()
    points = face.global_coordinates().reshape(3, -1).T
    area = weights.sum()
    center = weights @ points / area
    arms = points - center
    force, moment = np.array(wrench[:3]), np.array(wrench[3:])
    inertia = np.eye(3) * (weights @ (arms**2).sum(axis=1)) - (arms.T * weights) @ arms
    spin = np.linalg.solve(inertia, moment - np.cross(center - [0, 0, 53.56], force))

    @LinearForm
    def traction(v, w):
        offsets = np.moveaxis(w.x, 0, -1) - center
        field = force / area + np.cross(spin, offsets)
        return (np.moveaxis(field, -1, 0) * v).sum(axis=0)

    return traction.assemble(face)


def weighted_quantile(values: np.ndarray, volume: np.ndarray, quantile: float) -> float:
    order = values.argsort()
    return float(
        values[order][
            np.searchsorted(np.cumsum(volume[order]), quantile * volume.sum())
        ]
    )


def evaluate_robot_loads(
    solutions: dict, forces: dict, front: np.ndarray, support: str
) -> list[dict]:
    names = (
        "shear_X_8N",
        "shear_Y_8N",
        "tension_8N",
        "bend_X_52Nmm",
        "bend_Y_52Nmm",
        "twist_52Nmm",
    )
    amplitudes = [8, 8, 8, 52, 52, 52]
    displacement = np.column_stack(
        [solutions[n] / a for n, a in zip(names, amplitudes)]
    )
    unit_forces = np.column_stack([forces[n] / a for n, a in zip(names, amplitudes)])
    compliance = unit_forces.T @ displacement
    np.testing.assert_allclose(compliance, compliance.T, rtol=1e-7, atol=1e-12)
    assert np.linalg.eigvalsh(compliance).min() > 0
    np.testing.assert_allclose(
        displacement @ CASES["cantilever_reference"],
        solutions["cantilever_reference"],
        rtol=1e-7,
        atol=1e-10,
    )
    face_displacement = displacement[front]
    results = []
    with (OUT.parent / "load_cases.csv").open(encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            wrench = np.array(
                [
                    float(row[k])
                    for k in ("fx_n", "fy_n", "fz_n", "mx_nmm", "my_nmm", "mz_nmm")
                ]
            )
            peak = np.linalg.norm(face_displacement @ wrench, axis=0).max()
            results.append(
                {
                    "case": row["case"],
                    "port": row["port"],
                    "condition": row["condition"],
                    "support": support,
                    "work_Nmm": wrench @ compliance @ wrench,
                    "max_face_displacement_mm": peak,
                }
            )
    return results


def solve_level(size: float, robot_results: list[dict] | None = None) -> list[dict]:
    mesh, exact_volume = make_mesh(size)
    element = ElementVector(ElementTetP2())
    basis = Basis(mesh, element, intorder=2)
    dofs = np.stack(basis.split_indices())
    xyz = basis.doflocs[:, dofs[0]].T
    lam, mu = E * NU / ((1 + NU) * (1 - 2 * NU)), E / (2 * (1 + NU))
    stiffness = linear_elasticity(lam, mu).assemble(basis).tocsc()
    front = mesh.facets_satisfying(
        lambda x: np.isclose(x[2], 53.56), boundaries_only=True
    )
    face = FacetBasis(mesh, element, facets=front, intorder=4)
    face_dofs = np.isin(dofs[0], basis.get_dofs(facets=front).all())
    volumes = basis.dx.sum(axis=1)
    if abs(volumes.sum() / exact_volume - 1) > 0.015:
        raise ValueError("Mesh does not reproduce CAD solid volume")
    if abs(face.dx.sum() / (np.pi * 6.5**2) - 1) > 0.015:
        raise ValueError("Load face area mismatch")
    bottom = mesh.facets_satisfying(
        lambda x: np.isclose(x[2], 44.5), boundaries_only=True
    )
    flanks = mesh.facets_satisfying(
        lambda x: (
            (x[2] > 44.50001)
            & (x[2] < 51.49999)
            & (np.isclose(np.abs(x[0] + 2), 1.1) | np.isclose(np.abs(x[1] + 3.25), 1.1))
        ),
        boundaries_only=True,
    )
    rows = []
    for name, faces in {"tip_clamped": bottom, "bond_flanks_rigid": flanks}.items():
        fixed = basis.get_dofs(facets=faces).all()
        support = np.isin(dofs[0], fixed)
        free = np.setdiff1d(np.arange(basis.N), fixed)
        factor = splu(stiffness[free][:, free])
        solutions, forces = {}, {}
        for case, wrench in CASES.items():
            rhs = surface_load(face, wrench)
            displ = np.zeros(basis.N)
            displ[free] = factor.solve(rhs[free])
            if robot_results is not None:
                solutions[case], forces[case] = displ, rhs
            reaction = (stiffness @ displ - rhs)[dofs[:, support]].T
            force_res = np.linalg.norm(reaction.sum(axis=0) + wrench[:3])
            moment_res = np.linalg.norm(
                np.cross(xyz[support] - [0, 0, 53.56], reaction).sum(axis=0)
                + wrench[3:]
            )
            if max(force_res, moment_res) > 1e-5:
                raise AssertionError((case, force_res, moment_res))
            grad = basis.interpolate(displ).grad.reshape(3, 3, -1)
            stress = mu * (grad + grad.swapaxes(0, 1)) + lam * np.eye(3)[
                :, :, None
            ] * np.trace(grad)
            dev = stress - np.eye(3)[:, :, None] * np.trace(stress) / 3
            von_mises = np.sqrt(1.5 * (dev**2).sum(axis=(0, 1)))
            rows.append(
                {
                    "support": name,
                    "case": case,
                    "h_mm": size,
                    "nodes": dofs.shape[1],
                    "tets": mesh.nelements,
                    "cad_volume_mm3": exact_volume,
                    "mesh_volume_mm3": volumes.sum(),
                    "face_area_mm2": face.dx.sum(),
                    "work_Nmm": rhs @ displ,
                    "max_face_displacement_mm": np.linalg.norm(
                        displ[dofs[:, face_dofs]], axis=0
                    ).max(),
                    "vm_p95_MPa": weighted_quantile(von_mises, basis.dx.ravel(), 0.95),
                    "vm_max_MPa": von_mises.max(),
                    "force_residual_N": force_res,
                    "moment_residual_Nmm": moment_res,
                }
            )
        if robot_results is not None:
            robot_results.extend(
                evaluate_robot_loads(solutions, forces, dofs[:, face_dofs], name)
            )
    return rows


def main() -> None:
    rows = []
    robot_results = []
    for size in (1.30, 1.00, 0.76, 0.60):
        print(f"Solving {size:g} mm", flush=True)
        rows.extend(solve_level(size, robot_results if size == 0.60 else None))
    with (OUT / "robot_load_response.csv").open(
        "w", newline="", encoding="utf-8"
    ) as file:
        writer = csv.DictWriter(file, fieldnames=robot_results[0])
        writer.writeheader()
        writer.writerows(robot_results)
    with (OUT / "mesh_study.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    meta = {
        "step_sha256": hashlib.sha256(STEP.read_bytes()).hexdigest(),
        "load_cases_sha256": hashlib.sha256(
            (OUT.parent / "load_cases.csv").read_bytes()
        ).hexdigest(),
        "E_MPa": E,
        "poisson": NU,
        "cases_N_Nmm": CASES,
        "gmsh": gmsh.__version__,
        "skfem": skfem.__version__,
        "scipy": scipy.__version__,
        "numpy": np.__version__,
    }
    (OUT / "inputs.json").write_text(
        json.dumps(meta, indent=2) + "\n", encoding="utf-8"
    )


if __name__ == "__main__":
    main()
