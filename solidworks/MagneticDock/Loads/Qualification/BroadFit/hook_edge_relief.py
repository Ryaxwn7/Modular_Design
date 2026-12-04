"""Grind a tangent radial relief at the free edge of the three outer hook shoulders."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from rim_fusion import one_solid
from root_transition import h,Geom_BezierCurve,TColgp_Array1OfPnt


def finish(source,target,depth):
    part=h.read_servo(source)[0]
    volume=h.metrics(part)[0]
    start,end=5.575,5.811
    floor=53.2965
    def point(r,z):
        return h.gp_Pnt(r,0.,z)
    wire=h.BRepBuilderAPI_MakeWire()
    poles=TColgp_Array1OfPnt(1,4)
    for i,(r,z) in enumerate(((start,floor),(start+(end-start)/3,floor),
            (end-(end-start)/3,floor+depth),(end,floor+depth)),1):
        poles.SetValue(i,point(r,z))
    wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
    corners=[(end,floor+depth),(6.08,floor+depth),(6.08,floor-.025),(start,floor-.025),(start,floor)]
    for a,b in zip(corners,corners[1:]):
        wire.Add(h.BRepBuilderAPI_MakeEdge(point(*a),point(*b)).Edge())
    tool=h.BRepPrimAPI_MakeRevol(h.BRepBuilderAPI_MakeFace(wire.Wire()).Face(),
        h.gp_Ax1(point(0.,0.),h.gp_Dir(0,0,1)),np.deg2rad(32.)).Shape()
    for site in h.PINS:
        part=one_solid(h.combine(part,h.placed(tool,h.rz(site-16.),np.zeros(3)),cut=True))
    removed=volume-h.metrics(part)[0]
    if not 0.<removed<.12:
        raise ValueError(f"Outer hook relief removed {removed} mm3")
    h.write_step(target,[part])
    return dict(removed_mm3=removed,source_sha256=hashlib.sha256(source.read_bytes()).hexdigest())


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    args=p.parse_args()
    cfg=json.loads((args.source/"model.json").read_bytes())
    root=Path(__file__).resolve().parents[2]
    base=(root/cfg["rotor"]).parent
    args.output.mkdir(parents=True,exist_ok=True)
    records={name:finish(base/(name+".step"),args.output/(name+".step"),.012)
             for name in ("nominal","limit","rib_stock")}
    cfg["outer_hook_edge_relief"]=dict(start_radius_mm=5.575,full_radius_mm=5.811,depth_mm=.012,parts=records)
    cfg["rotor"]=(args.output/"limit.step").resolve().relative_to(root).as_posix()
    (args.output/"model.json").write_text(json.dumps(cfg,indent=2))
