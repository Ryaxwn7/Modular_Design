"""Replay measured cell loads and resolve opening across the unwelded receiver seam."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.sparse import csc_matrix
from shapely.geometry import shape
from skfem import Basis, ElementTetP2, ElementVector
from skfem.models.elasticity import lame_parameters, linear_elasticity

import mating_contact as contact
from contact_traction import mean_slopes, vector_columns
from vertex_stress import peak


def seam_dofs(basis, cap_count):
    mesh = basis.mesh
    faces = mesh.boundary_facets()
    faces = faces[np.all(np.abs(mesh.p[2, mesh.facets[:, faces]] - 52.85) < 1e-7, axis=0)]
    pairs = []
    for side in (True, False):
        selected = faces[(mesh.f2t[0, faces] < cap_count) == side]
        vertical = basis.get_dofs(facets=selected).all(["u^3"])
        coords = basis.doflocs[:2, vertical].T.round(8)
        matched = {tuple(xy): d for xy, d in zip(coords, vertical, strict=True)}
        if len(matched) != len(vertical):
            raise ValueError("Ambiguous seam coordinates on one side")
        pairs.append(matched)
    cap, base = pairs
    points = sorted(xy for xy in cap.keys() & base.keys() if cap[xy] != base[xy])
    if not points:
        raise ValueError("No independent opposite seam nodes")
    return np.array(points), [cap[p] for p in points], [base[p] for p in points]


def replay(study):
    params = json.loads((study/"parameters.json").read_bytes())
    model = Path(params["model"])
    cfg = json.loads(model.read_bytes())
    if not (cfg["formed_receiver"] and params["beta_cap"] and params["master_side"] == "receiver"):
        raise ValueError("The replay requires a formed Ti1023 receiver with receiver-side normals")
    ref = json.loads((study/"inputs.json").read_bytes())
    p = contact.passive
    p.STEP, p.BACK = (p.HERE/cfg[key] for key in ("cap", "back"))
    p.WELD_FILES = [next(p.BACK.parent.glob("*rim_laser_weld.step")), *sorted(p.BACK.parent.glob("*hub_plug_weld_*.step"))]
    for path in [model, p.STEP, p.BACK, *p.WELD_FILES, Path(contact.__file__), Path(p.__file__)]:
        if hashlib.sha256(path.read_bytes()).hexdigest() != ref[path.name]:
            raise ValueError(f"Replay input changed: {path}")
    p.RIM_IN, p.RIM_OUT = cfg["weld_radii_mm"]
    p.RIM_MESH, p.LIP_MESH = .10, params["face_mesh"]
    p.LIP_THICKNESS, p.OUTER_EDGE = cfg["lip_thickness_mm"], cfg["receiver_edge_max_mm"]
    p.OUTER_ONLY = p.NEAR_RIM_BAND = True
    p.START_DEG, p.BEARING_LENGTH, p.BEARING_WIDTH = 20.5, 2.2, .085
    angle = params["passive_site"]
    mesh, count = p.grid(params["mesh"], angle, split_flat=False)
    basis = Basis(mesh, ElementVector(ElementTetP2()), intorder=2)
    cap_elements, back_elements = np.split(np.arange(mesh.nelements), [count])
    matrix = contact.rotation(34 + params["roll"]) @ np.diag([1., -1.])
    shift = contact.rotation(34) @ [params["radial_offset"], params["tangential_offset"]]
    land = contact.pressure_facets(mesh, basis, contact.FACE-p.LIP_THICKNESS, matrix, shift, formed=True)
    cells = json.loads((study/"projected_contact_cells.json").read_bytes())
    polys = [shape(cell["polygon"]) for cell in cells]
    indices = [(cell["radial_cell"], cell["tangential_cell"]) for cell in cells]
    weights = contact.cell_weights(land, polys, basis.N)
    normal = mean_slopes(land, polys)
    shear = np.array(params["shear_xy"]) / params["load"]
    # The coupled solver iterates shear shares toward the axial cell fractions.
    # Replaying that limiting distribution is checked against both material peaks below.
    force = vector_columns(weights, -(normal + shear) @ matrix.T, True)
    with (study/"contact_cells.csv").open() as stream:
        cases = {}
        for row in csv.DictReader(stream):
            cases.setdefault(row["profile"], {})[int(row["radial_cell"]), int(row["tangential_cell"])] = float(row["axial_N"])
    with (study/"mating_contact.csv").open() as stream:
        references = {r["profile"]: r for r in csv.DictReader(stream)}
    if cases.keys() != references.keys():
        raise ValueError("Incomplete pressure-case export")
    alpha = np.array([[case[k] for k in indices] for case in cases.values()]).T
    if np.max(np.abs(alpha.sum(axis=0)-params["load"])) > 1e-5:
        raise ValueError("Replay load imbalance")
    stiffness = linear_elasticity(*lame_parameters(109600., .32)).assemble(basis.with_elements(cap_elements))
    stiffness += linear_elasticity(*lame_parameters(114000., .34)).assemble(basis.with_elements(back_elements))
    _, disp = contact.passive_compliance(mesh, basis, stiffness.tocsc(), csc_matrix(force @ alpha), angle)
    xy, lid_dofs, base_dofs = seam_dofs(basis, count)
    results = []
    for profile, u in zip(cases, disp.T, strict=True):
        gap = u[lid_dofs] - u[base_dofs]
        row = dict(profile=profile, seam_nodes=len(gap), penetrating_nodes=int((gap < -1e-6).sum()),
                   separated_nodes=int((gap > 1e-6).sum()), min_gap_mm=float(gap.min()), max_gap_mm=float(gap.max()))
        for label, idx in (("min", gap.argmin()), ("max", gap.argmax())):
            row[label+"_radius_mm"] = float(np.linalg.norm(xy[idx]))
            row[label+"_physical_angle_deg"] = float((np.degrees(np.arctan2(*xy[idx][::-1])) + angle) % 360.)
        for label, elements, modulus, poisson in (("cap", cap_elements, 109600., .32),
                                                    ("back_and_weld", back_elements, 114000., .34)):
            value = peak(basis, u, modulus, poisson, elements)[0]
            diff = value-float(references[profile][label+"_vertex_MPa"])
            if abs(diff) > 1.:
                raise ValueError(f"{profile}: {label} replay differs by {diff} MPa")
            row[label+"_replay_error_MPa"] = diff
        results.append(row)
    with (study/"unwelded_seam.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=results[0])
        writer.writeheader()
        writer.writerows(results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    replay(parser.parse_args().study)
