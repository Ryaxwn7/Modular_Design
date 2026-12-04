"""Measure the projected overlap of the two real planar faces of the own thrust race."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.GeomAbs import GeomAbs_Plane
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from build_heads import placed, read_servo, ring, rz


def flat_faces(solid, z, sign):
    faces = []
    it = TopExp_Explorer(solid, TopAbs_FACE)
    while it.More():
        face = TopoDS.Face_s(it.Current())
        surf = BRepAdaptor_Surface(face)
        if surf.GetType() == GeomAbs_Plane:
            plane = surf.Plane()
            normal = plane.Axis().Direction().Z() * (-1 if face.Orientation() == TopAbs_REVERSED else 1)
            if normal * sign > .999999 and abs(plane.Location().Z() - z) < 1e-6:
                faces.append(placed(face, np.eye(3), np.array([0., 0., -z])))
        it.Next()
    if not faces:
        raise ValueError(f"No physical race face at {z}, normal {sign}")
    return faces


def common_area(a, b):
    common = BRepAlgoAPI_Common(a, b)
    if not common.IsDone():
        raise ValueError("Race face intersection failed")
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(common.Shape(), props)
    return props.Mass()


def measure(candidate, output):
    cfg = json.loads((candidate / "model.json").read_bytes())["inner_thrust_race"]
    rotor, cap = (candidate / n for n in ("nominal.step", "receiver_plate.step"))
    bottom, ceiling = cfg["rotor_top_mm"], cfg["receiver_ceiling_mm"]
    r0, r1 = cfg["rotor_radii_mm"]
    annulus, = flat_faces(ring(r0, r1, -.1, 0.), 0., 1)
    stock = flat_faces(read_servo(rotor)[0], bottom, 1)
    stationary = flat_faces(read_servo(cap)[0], ceiling, -1)
    moving = []
    for face in stock:
        op = BRepAlgoAPI_Common(face, annulus)
        if not op.IsDone():
            raise ValueError("Failed to isolate the moving race")
        if TopExp_Explorer(op.Shape(), TopAbs_FACE).More():
            moving.append(op.Shape())
    area = math.pi * (r1**2 - r0**2)
    rows = []
    for sign in (-1, 0, 1):
        # Journal error shifts the rotor relative to its own stationary plate.
        # The inter-robot eccentricity and roll apply only to the opposing head.
        shift = np.array([.025, .014, 0.]) * sign
        faces = [placed(f, rz(26.), shift) for f in moving]
        total = sum(common_area(a, b) for a in faces for b in stationary)
        if not 0 < total <= area + 1e-5:
            raise ValueError(f"Unexpected mating area {total}, annulus {area}")
        rows.append(dict(journal_error_sign=sign, locked_lift_mm=.83,
                         axial_gap_mm=ceiling-bottom-.83, planar_overlap_mm2=total,
                         machined_annulus_fraction=total/area))
    output.parent.mkdir(exist_ok=True, parents=True)
    with output.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    output.with_suffix(".json").write_text(json.dumps(dict(
        inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                for p in (rotor, cap, candidate/"model.json", Path(__file__))},
        nominal_ring_mm2=area, scope="Projected area of the planar race only; pressure and load sharing require the elastic contact solution."),
        indent=2))


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("output", type=Path)
    a=parser.parse_args()
    measure(a.candidate, a.output)
