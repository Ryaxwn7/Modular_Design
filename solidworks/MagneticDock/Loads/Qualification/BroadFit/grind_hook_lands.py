"""Finish all three hook undersides with one annular face-grinding tool."""
import argparse
import hashlib
import json
from pathlib import Path

from root_transition import h, Geom_BezierCurve, TColgp_Array1OfPnt
from rim_fusion import one_solid


def grind(source, target, face, stock):
    rotor = h.read_servo(source)[0]
    low, flat = face-.009, face+stock
    inside, start, end, outside = 5.619, 5.627, 5.657, 6.05
    def point(r,z):
        return h.gp_Pnt(r,0,z)
    section=h.BRepBuilderAPI_MakeWire()
    def line(a,b):
        section.Add(h.BRepBuilderAPI_MakeEdge(point(*a),point(*b)).Edge())
    line((inside,low),(start,low))
    controls=TColgp_Array1OfPnt(1,4)
    for i,(r,z) in enumerate(((start,low),(start+(end-start)/3,low),
                               (end-(end-start)/3,flat),(end,flat)),1):
        controls.SetValue(i,point(r,z))
    section.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(controls)).Edge())
    corners=[(end,flat),(outside,flat),(outside,face-.060),(inside,face-.060),(inside,low)]
    for a,b in zip(corners,corners[1:]):
        line(a,b)
    tool=h.BRepPrimAPI_MakeRevol(h.BRepBuilderAPI_MakeFace(section.Wire()).Face(),
                                 h.gp_Ax1(point(0,0),h.gp_Dir(0,0,1))).Shape()
    finished=one_solid(h.combine(rotor,tool,cut=True))
    loss=h.metrics(rotor)[0]-h.metrics(finished)[0]
    if not 0 < loss < .10:
        raise ValueError("Unexpected stock removed by the common face grind")
    h.write_step(target,[finished])
    return dict(removed_mm3=loss,finished_plane_z_mm=flat,runout_radii_mm=[start,end],
                source_sha256=hashlib.sha256(source.read_bytes()).hexdigest())


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--stock",type=float,default=.0035)
    args=p.parse_args()
    cfg=json.loads((args.source/"model.json").read_bytes())
    args.output.mkdir(parents=True,exist_ok=True)
    face=h.FACE-.335+cfg["hook_advance_mm"]
    cfg["hook_face_grind"]={name:grind(args.source/(name+".step"),args.output/(name+".step"),face,args.stock)
                           for name in ("nominal","limit","rib_stock")}
    cfg["rotor"]=(args.output/"limit.step").resolve().relative_to(Path(__file__).resolve().parents[2]).as_posix()
    (args.output/"model.json").write_text(json.dumps(cfg,indent=2))
