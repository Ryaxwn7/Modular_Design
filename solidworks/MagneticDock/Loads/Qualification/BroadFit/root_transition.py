"""Finish the neck after the elliptical root has reached its cylindrical tangent."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Fuse
from OCP.Geom import Geom_BezierCurve
from OCP.TColgp import TColgp_Array1OfPnt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "Geometry"))
import build_heads as h


def neck_tool(stem, neck, start, end):
    def point(radius, z):
        return h.gp_Pnt(radius, 0, z)

    poles = TColgp_Array1OfPnt(1, 4)
    for i, radius in enumerate([stem, stem, neck, neck]):
        poles.SetValue(i + 1, point(radius, start + i * (end - start) / 3))
    wire = h.BRepBuilderAPI_MakeWire()
    wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
    chain = [poles.Value(4), point(neck, end + .10), point(6.1, end + .10),
             point(6.1, start), poles.Value(1)]
    for a, b in zip(chain, chain[1:]):
        wire.Add(h.BRepBuilderAPI_MakeEdge(a, b).Edge())
    face = h.BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    return h.BRepPrimAPI_MakeRevol(face, h.gp_Ax1(point(0, 0), h.gp_Dir(0, 0, 1))).Shape()


def build(source, blank, output, limit):
    rotor = h.read_servo(source)[0]
    preform = h.read_servo(blank)[0]
    stem, neck = (5.570, 5.500) if limit else (5.575, 5.505)
    start, end = 52.440, 52.720
    # Only the outer portion of the three stud shanks is restored from the blank.
    region = h.ring(5.36, 5.96, 52.30, 52.76)
    stock = BRepAlgoAPI_Common(preform, region).Shape()
    stock = h.combine(stock, neck_tool(stem, neck, start, end), cut=True)
    op = BRepAlgoAPI_Fuse(rotor, stock)
    if not op.IsDone():
        raise ValueError("Stud union failed")
    op.SimplifyResult()
    solids = h.TopExp_Explorer(op.Shape(), h.TopAbs_SOLID)
    result = solids.Current()
    solids.Next()
    gain = h.metrics(result)[0] - h.metrics(rotor)[0]
    if solids.More() or not h.BRepCheck_Analyzer(result).IsValid() or not 0 < gain < .05:
        raise ValueError(f"Unexpected rebuilt blank, volume change {gain} mm3")
    output.parent.mkdir(parents=True, exist_ok=True)
    h.write_step(output, [result])
    output.with_suffix(".json").write_text(json.dumps(dict(
        stem_radius_mm=stem, neck_radius_mm=neck, relief_start_z_mm=start,
        relief_end_z_mm=end, added_volume_mm3=gain, limit=limit,
        inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (source, blank)}
    ), indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ("source", "blank", "output"):
        parser.add_argument("--" + field, type=Path, required=True)
    parser.add_argument("--limit", action="store_true")
    args = parser.parse_args()
    build(args.source, args.blank, args.output, args.limit)
