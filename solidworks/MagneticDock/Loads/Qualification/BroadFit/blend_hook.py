"""Increase the under-head fillet without moving the flat shoulder or the face datum."""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[2]/"Geometry"))
import build_heads as h


def build(source, target, neck, radius, advance=0.):
    rotor=h.read_servo(source)[0]
    original=h.metrics(rotor)[0]
    z=h.FACE-.335+advance
    # The nominal and tolerance solids have the same stem tangent angle.
    half=math.degrees(1.05/5.)
    wire=h.BRepBuilderAPI_MakeWire()
    def point(r,dz):return h.gp_Pnt(r,0.,z+dz)
    p=point(neck,-radius)
    q=point(neck+radius,0.)
    mid=point(neck+radius*(1.-math.sqrt(.5)),radius*(math.sqrt(.5)-1.))
    wire.Add(h.BRepBuilderAPI_MakeEdge(h.GC_MakeArcOfCircle(p,mid,q).Value()).Edge())
    chain=[q,point(neck+radius,.004),point(neck-.004,.004),point(neck-.004,-radius),p]
    for a,b in zip(chain,chain[1:]):
        wire.Add(h.BRepBuilderAPI_MakeEdge(a,b).Edge())
    profile=h.BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    fillet=h.BRepPrimAPI_MakeRevol(profile,h.gp_Ax1(point(0.,0.),h.gp_Dir(0.,0.,1.)),math.radians(2*half)).Shape()
    for theta in h.PINS:
        rotor=h.combine(rotor,h.placed(fillet,h.rz(theta-half),np.zeros(3)))
    volume=h.metrics(rotor)[0]-original
    solids=h.TopExp_Explorer(rotor,h.TopAbs_SOLID)
    result=solids.Current()
    solids.Next()
    if volume<=0. or solids.More() or not h.BRepCheck_Analyzer(result).IsValid():
        raise ValueError("The new fillets must join a single valid rotor solid")
    target.parent.mkdir(parents=True,exist_ok=True)
    h.write_step(target,[result])
    target.with_suffix(".json").write_text(json.dumps(dict(neck_radius_mm=neck,fillet_mm=radius,
                                                           shoulder_advance_mm=advance,added_volume_mm3=volume),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source",type=Path,required=True)
    p.add_argument("--target",type=Path,required=True)
    p.add_argument("--neck",type=float,required=True)
    p.add_argument("--radius",type=float,required=True)
    p.add_argument("--advance",type=float,default=0.)
    a=p.parse_args()
    build(a.source,a.target,a.neck,a.radius,a.advance)
