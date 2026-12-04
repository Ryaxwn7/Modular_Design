"""Widen the upper hook shank inside the existing head and smoothly blend into the shoulder."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from root_transition import h, Geom_BezierCurve, TColgp_Array1OfPnt
from rim_fusion import one_solid


def widen(source, target, neck, extra, fillet, advance):
    original = h.read_servo(source)[0]
    face_z = h.FACE-.335+advance
    bottom, top = 52.74, 53.02
    def pt(r, z):
        return h.gp_Pnt(r, 0., z)
    poles = TColgp_Array1OfPnt(1, 4)
    for i, r in enumerate((neck, neck, neck+extra, neck+extra)):
        poles.SetValue(i+1, pt(r, bottom+(top-bottom)*i/3))
    wire = h.BRepBuilderAPI_MakeWire()
    wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
    stem = neck+extra
    start, end = pt(stem, face_z-fillet), pt(stem+fillet, face_z)
    wire.Add(h.BRepBuilderAPI_MakeEdge(poles.Value(4), start).Edge())
    middle = pt(stem+fillet*(1-math.sqrt(.5)), face_z-fillet*(1-math.sqrt(.5)))
    wire.Add(h.BRepBuilderAPI_MakeEdge(h.GC_MakeArcOfCircle(start, middle, end).Value()).Edge())
    # The small overlap finishes above the bearing plane, inside the original head.
    path = [end, pt(stem+fillet, face_z+.003), pt(neck-.003, face_z+.003),
            pt(neck-.003, bottom), poles.Value(1)]
    for a,b in zip(path, path[1:]):
        wire.Add(h.BRepBuilderAPI_MakeEdge(a,b).Edge())
    half = math.degrees(1.05/5.)
    section = h.BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    rib = h.BRepPrimAPI_MakeRevol(section, h.gp_Ax1(pt(0,0),h.gp_Dir(0,0,1)), math.radians(2*half)).Shape()
    rotor = original
    for angle in h.PINS:
        rotor = h.combine(rotor,h.placed(rib,h.rz(angle-half),np.zeros(3)))
    finished = one_solid(rotor)
    gain = h.metrics(finished)[0] - h.metrics(original)[0]
    if gain <= 0:
        raise ValueError("No material added to the three shanks")
    h.write_step(target,[finished])
    return dict(radial_increase_mm=extra, original_stem_mm=neck, fillet_mm=fillet,
                blend_start_z_mm=bottom, blend_end_z_mm=top, added_volume_mm3=gain,
                parent_sha256=hashlib.sha256(source.read_bytes()).hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model",type=Path)
    parser.add_argument("source_directory",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--increase",type=float,default=.040)
    parser.add_argument("--fillet",type=float,default=.080)
    args = parser.parse_args()
    cfg = json.loads(args.model.read_bytes())
    args.output.mkdir(parents=True,exist_ok=True)
    edits = {}
    for label, neck in (("nominal",5.505),("limit",5.500),("cam_clearance_blank",5.505)):
        name = label+".step"
        edits[label] = widen(args.source_directory/name, args.output/name, neck, args.increase,
                             args.fillet, cfg["hook_advance_mm"])
    cfg["rotor"] = (args.output/"limit.step").resolve().relative_to(Path(__file__).resolve().parents[2]).as_posix()
    cfg.pop("strengthened_hook_root", None)
    cfg["under_head_radius_mm"] = args.fillet
    cfg["reinforced_shanks"] = edits
    (args.output/"model.json").write_text(json.dumps(cfg,indent=2))
