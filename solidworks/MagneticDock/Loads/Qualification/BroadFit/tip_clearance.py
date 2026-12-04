"""Relieve the top of each extended hook where it passes the opposite cam ring."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

from check_lock_fit import read_servo
from check_stroke import bounds
from root_transition import h,Geom_BezierCurve,TColgp_Array1OfPnt


def finish(source,target,start,end,depth,keep_outer_stock=False,top_reference=None):
    body=read_servo(source)[0]
    top=float(bounds(body)[1,2])-.0000001 if top_reference is None else top_reference
    def point(r,z):
        return h.gp_Pnt(r,0,z)
    wire=h.BRepBuilderAPI_MakeWire()
    span=(end-start)/3
    poles=TColgp_Array1OfPnt(1,4)
    for i,(r,z) in enumerate(((start,top),(start+span,top),(end-span,top-depth),(end,top-depth)),1):
        poles.SetValue(i,point(r,z))
    wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
    outer=end if keep_outer_stock else 6.15
    edge=[(end,top-depth)]
    if outer>end:
        edge.append((outer,top-depth))
    edge.extend([(outer,top+.15),(start,top+.15),(start,top)])
    for a,b in zip(edge,edge[1:]):
        wire.Add(h.BRepBuilderAPI_MakeEdge(point(*a),point(*b)).Edge())
    axis=h.gp_Ax1(point(0.,0.),h.gp_Dir(0.,0.,1.))
    tool=h.BRepPrimAPI_MakeRevol(h.BRepBuilderAPI_MakeFace(wire.Wire()).Face(),axis).Shape()
    result=h.combine(body,tool,cut=True)
    it=h.TopExp_Explorer(result,h.TopAbs_SOLID)
    if not it.More():
        raise ValueError("Empty trimmed hook")
    solid=it.Current();it.Next()
    removed=h.metrics(body)[0]-h.metrics(solid)[0]
    if it.More() or not h.BRepCheck_Analyzer(solid).IsValid() or removed<=0.:
        raise ValueError("Invalid cam clearance cut")
    h.write_step(target,[solid])
    return dict(top_z_mm=top,outer_z_mm=top-depth,removed_mm3=removed,
                input_sha256=hashlib.sha256(source.read_bytes()).hexdigest())


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parent",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--native-blank",action="store_true",help="Leave the outer annular cut for the SolidWorks feature")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    cfg=json.loads((args.parent/"model.json").read_bytes())
    start,end,depth=5.500,5.585,.040
    if args.native_blank:
        finish(args.parent/"nominal.step",args.output/"cam_clearance_blank.step",start,end,depth,True)
        sys.exit(0)
    designs={key:finish(args.parent/(key+".step"),args.output/(key+".step"),start,end,depth)
             for key in ("nominal","limit")}
    cfg["tip_cam_clearance"]=dict(start_r_mm=start,full_depth_r_mm=end,depth_mm=depth,solids=designs)
    cfg["rotor"]=(args.output/"limit.step").resolve().relative_to(Path(__file__).resolve().parents[2]).as_posix()
    (args.output/"model.json").write_text(json.dumps(cfg,indent=2))
