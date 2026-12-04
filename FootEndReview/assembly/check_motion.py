"""Check the changed distal solids in the four shoulder frames of the CF12Compact B assembly."""

import argparse
import csv
import hashlib
import json
from itertools import combinations
from pathlib import Path
import sys

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

OUT = Path(__file__).resolve().parent
CF = OUT.parents[1] / "solidworks/CF12Compact"
sys.path.insert(0, str(CF))
from native_study import Scene, gap, move, fcl
from layout import FRAMES, ry, rz, OPTIONS


def triangles(path):
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError(path)
    shape = reader.OneShape()
    BRepMesh_IncrementalMesh(shape, 0.015, False, 0.06, True)
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    faces = []
    while ex.More():
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(TopoDS.Face_s(ex.Current()), loc)
        vertices = np.array(
            [
                tri.Node(i).Transformed(loc.Transformation()).Coord()
                for i in range(1, tri.NbNodes() + 1)
            ]
        )
        idx = (
            np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)])
            - 1
        )
        faces.append(vertices[idx])
        ex.Next()
    return np.concatenate(faces)


def obj(tris):
    t = tris[
        np.linalg.norm(
            np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]), axis=1
        )
        > 1e-9
    ]
    model = fcl.BVHModel()
    model.beginModel(len(t), 3 * len(t))
    model.addSubModel(
        t.reshape(-1, 3), np.arange(t.size // 3, dtype=np.int32).reshape(-1, 3)
    )
    model.endModel()
    return fcl.CollisionObject(model)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check(folder, parts):
    scene = Scene(folder, "B")
    fixed = scene.object(lambda n, k: not n.startswith(("CC_Distal-", "CC_B_carrier-")))
    carrier = scene.object(lambda n, k: n.startswith("CC_B_carrier-"), True)
    tri = np.concatenate([triangles(p) for p in parts])
    moving = obj(tri)
    radius = np.linalg.norm(tri.reshape(-1, 3), axis=1).max()
    pitch_radius = np.linalg.norm(tri.reshape(-1, 3)[:, [0, 2]], axis=1).max()
    length = sum(OPTIONS["B"]) + 17
    results = []
    for i, F in enumerate(FRAMES):
        pivot = F[:, 2] * length
        worst = (1e8, 0, 0)
        for yaw in range(0, 360, 5):
            R = F @ rz(yaw)
            for pitch in range(-104, 105, 4):
                move(moving, R @ ry(pitch), pivot)
                worst = min(worst, (gap(moving, fixed), yaw, pitch))
        motion = 2 * radius * np.sin(np.radians(2.5) / 2) + 2 * pitch_radius * np.sin(
            np.radians(2.0) / 2
        )
        results.append(
            [f"fixed structure, leg {i + 1}", *worst, worst[0] - motion - 0.20 - 0.04]
        )
    # A rotation about the local Y axle preserves each point's Y coordinate exactly.
    # Use its independent axial separation where this proves a stronger bound.
    for path in parts:
        piece = triangles(path)
        moving_piece = obj(piece)
        py = piece[:, :, 1]
        r = np.linalg.norm(piece[:, :, [0, 2]], axis=2).max()
        interp = 2 * r * np.sin(np.radians(0.125) / 2)
        for n, k, xyz, *_ in scene.leaves:
            if not n.startswith("CC_B_carrier-"):
                continue
            sy = ((xyz - scene.pivot) @ scene.F)[:, 1]
            axial = max(py.min() - sy.max(), sy.min() - py.max(), 0.0)
            peer = scene.object(lambda name, key: name == n, True)
            vals = []
            for angle in np.arange(-104, 104.01, 0.25):
                move(moving_piece, ry(angle), [0, 0, 0])
                vals.append((gap(moving_piece, peer), angle))
            raw, angle = min(vals)
            lower = max(raw - interp, axial) - 0.24
            results.append([path.stem + " / " + k, raw, 0, angle, lower])
    with (OUT / "motion_clearance.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "group",
                "sampled_surface_gap_mm",
                "yaw_deg",
                "pitch_deg",
                "after_interpolation_size_mesh_mm",
            ]
        )
        writer.writerows(results)
    baseline = json.loads((CF / "B_fold_results.json").read_bytes())
    pair_radius = max(radius, baseline["moving_leg_sphere_radius_mm"])
    report = {
        "new_part_bounds_mm": [tri.min((0, 1)).tolist(), tri.max((0, 1)).tolist()],
        "new_part_radius_from_pitch_mm": radius,
        "full_leg_radius_upper_mm": pair_radius,
        "independent_leg_pair_gap_bound_mm": min(
            np.linalg.norm(length * (a[:, 2] - b[:, 2]))
            for a, b in combinations(FRAMES, 2)
        )
        - 2 * pair_radius
        - 0.24,
        "moving_leg_swept_centered_diameter_bound_mm": 2
        * (length + pair_radius + 0.12),
        "part_sha256": {p.name: digest(p) for p in parts},
        "native_mesh_index_sha256": {
            p: digest(folder / p) for p in ["parts.tsv", "B.tsv"]
        },
        "native_assembly_sha256": digest(CF / "CC_B_FourLeg.SLDASM"),
        "pitch_deg": [-104, 104],
        "yaw_deg": "full revolution",
        "allowances_mm": {
            "combined_part_outgrowth": 0.20,
            "combined_mesh_estimate": 0.04,
        },
    }
    (OUT / "geometry.json").write_text(json.dumps(report, indent=2))
    print(results, report["independent_leg_pair_gap_bound_mm"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("native_mesh_directory", type=Path)
    parser.add_argument("changed_STEP", type=Path, nargs="+")
    args = parser.parse_args()
    check(args.native_mesh_directory, args.changed_STEP)
