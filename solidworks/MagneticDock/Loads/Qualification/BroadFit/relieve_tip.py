"""Turn the outer bearing land and its tangent edge radius on all three hooks."""
import argparse
import json
import math
import sys
from pathlib import Path
from OCP.Geom import Geom_BezierCurve
from OCP.TColgp import TColgp_Array1OfPnt

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[2]/"Geometry"))
import build_heads as h


def build(source,target,advance,outer,angle,start):
    rotor=h.read_servo(source)[0]
    z0=h.FACE-.335+advance
    alpha=math.radians(angle)
    edge=.041
    center_r=outer-edge
    rt=center_r+edge*math.sin(alpha)
    height=(rt-start)*math.tan(alpha)/2
    center_z=height+edge*math.cos(alpha)
    def point(r,z):return h.gp_Pnt(r,0.,z0+z)
    def arc(a):return point(center_r+edge*math.sin(a),center_z-edge*math.cos(a))
    w=h.BRepBuilderAPI_MakeWire()
    poles=TColgp_Array1OfPnt(1,3)
    for i,p in enumerate([point(start,0.),point((start+rt)/2,0.),arc(alpha)],1):
        poles.SetValue(i,p)
    w.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
    w.Add(h.BRepBuilderAPI_MakeEdge(h.GC_MakeArcOfCircle(arc(alpha),arc((alpha+math.pi/2)/2),arc(math.pi/2)).Value()).Edge())
    chain=[arc(math.pi/2),point(outer,center_z+.01),point(outer+.02,center_z+.01),
           point(outer+.02,-.06),point(start,-.06),point(start,0.)]
    for a,b in zip(chain,chain[1:]):
        w.Add(h.BRepBuilderAPI_MakeEdge(a,b).Edge())
    cutter=h.BRepPrimAPI_MakeRevol(h.BRepBuilderAPI_MakeFace(w.Wire()).Face(),
                                   h.gp_Ax1(point(0.,0.),h.gp_Dir(0.,0.,1.))).Shape()
    cut=h.combine(rotor,cutter,cut=True)
    ex=h.TopExp_Explorer(cut,h.TopAbs_SOLID)
    shape=ex.Current();ex.Next()
    loss=h.metrics(rotor)[0]-h.metrics(shape)[0]
    if ex.More() or loss<=0. or not h.BRepCheck_Analyzer(shape).IsValid():
        raise ValueError("Invalid radial finish on hook")
    target.parent.mkdir(parents=True,exist_ok=True)
    h.write_step(target,[shape])
    target.with_suffix(".json").write_text(json.dumps(dict(start_radius_mm=start,tangent_radius_mm=rt,
        edge_radius_mm=edge,slope_deg=angle,tangent_height_mm=height,removed_volume_mm3=loss),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("source","target"):
        p.add_argument("--"+name,type=Path,required=True)
    p.add_argument("--advance",type=float,required=True)
    p.add_argument("--outer",type=float,required=True)
    p.add_argument("--angle",type=float,default=7.5)
    p.add_argument("--start",type=float,default=5.65)
    a=p.parse_args()
    build(a.source,a.target,a.advance,a.outer,a.angle,a.start)
