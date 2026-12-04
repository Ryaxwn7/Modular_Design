"""Round the two radial-end corners of each outer cam follower recess."""
import argparse
import hashlib
import json
import math
from pathlib import Path

from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.GeomAbs import GeomAbs_Line
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopoDS import TopoDS

from rim_fusion import h, one_solid


def build(model, output, radius, source=None):
    loads = Path(__file__).resolve().parents[2]
    cfg = json.loads(model.read_bytes())
    source = source or loads/cfg["cap"]
    cap = h.read_servo(source)[0]
    edges = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(cap, TopAbs_EDGE, edges)
    rounder = BRepFilletAPI_MakeFillet(cap)
    angles = []
    for i in range(1, edges.Extent()+1):
        edge = TopoDS.Edge_s(edges.FindKey(i))
        curve = BRepAdaptor_Curve(edge)
        if curve.GetType() != GeomAbs_Line:
            continue
        first = curve.Value(curve.FirstParameter())
        last = curve.Value(curve.LastParameter())
        if (abs(math.hypot(first.X(), first.Y())-6.264) > 1e-5 or
                math.hypot(last.X()-first.X(), last.Y()-first.Y()) > 1e-6 or
                abs(min(first.Z(), last.Z())-52.85) > 1e-5 or
                abs(max(first.Z(), last.Z())-52.971) > 1e-5):
            continue
        angles.append(math.degrees(math.atan2(first.Y(), first.X())) % 360)
        rounder.Add(radius, edge)
    expected = [site+a for site in (0, 120, 240) for a in (43.1, 48.9)]
    if len(angles) != len(expected) or max(abs(a-b) for a, b in zip(sorted(angles), expected)) > 1e-4:
        raise ValueError(f"Unexpected follower recess corners: {angles}")
    rounder.Build()
    if not rounder.IsDone():
        raise ValueError("Follower recess fillets failed")
    solid = one_solid(rounder.Shape())
    gain = h.metrics(solid)[0] - h.metrics(cap)[0]
    if gain <= 0:
        raise ValueError("Expected material addition at six concave corners")
    output.mkdir(parents=True, exist_ok=True)
    target = output/"receiver_plate.step"
    h.write_step(target, [solid])
    cfg["cap"] = target.resolve().relative_to(loads).as_posix()
    cfg["follower_recess_fillet"] = dict(radius_mm=radius, pocket_depth_mm=.121, angles_deg=sorted(angles),
                                         added_volume_mm3=gain, source_sha256=hashlib.sha256(source.read_bytes()).hexdigest())
    (output/"model.json").write_text(json.dumps(cfg, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--radius", type=float, default=.10)
    parser.add_argument("--source", type=Path)
    args = parser.parse_args()
    build(args.model, args.output, args.radius, args.source)
