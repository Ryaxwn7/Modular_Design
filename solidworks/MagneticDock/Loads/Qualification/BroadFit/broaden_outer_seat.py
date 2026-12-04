"""Move the outer stem flank inward and widen the mating stationary shoulder."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from inner_load_land import add_sites
from rim_fusion import one_solid
from root_transition import h,Geom_BezierCurve,TColgp_Array1OfPnt


def neck(source,target,stem):
    part=h.read_servo(source)[0]
    old=h.metrics(part)[0]
    floor=53.2965
    blend=.075
    c=math.sqrt(.5)
    def point(r,z):
        return h.gp_Pnt(r,0.,z)
    w=h.BRepBuilderAPI_MakeWire()
    poles=TColgp_Array1OfPnt(1,4)
    for i,(r,z) in enumerate(((5.775,52.154),(5.55,52.154),(stem,52.205),(stem,52.322)),1):
        poles.SetValue(i,point(r,z))
    w.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
    def line(a,b):
        w.Add(h.BRepBuilderAPI_MakeEdge(point(*a),point(*b)).Edge())
    line((stem,52.322),(stem,floor-blend))
    end=(stem+blend,floor)
    arc=h.GC_MakeArcOfCircle(point(stem,floor-blend),point(stem+blend*(1-c),floor-blend+blend*c),point(*end))
    w.Add(h.BRepBuilderAPI_MakeEdge(arc.Value()).Edge())
    corners=[end,(6.08,floor),(6.08,52.154),(5.775,52.154)]
    for a,b in zip(corners,corners[1:]):
        line(a,b)
    tool=h.BRepPrimAPI_MakeRevol(h.BRepBuilderAPI_MakeFace(w.Wire()).Face(),
             h.gp_Ax1(point(0,0),h.gp_Dir(0,0,1)),math.radians(31.)).Shape()
    for site in h.PINS:
        part=one_solid(h.combine(part,h.placed(tool,h.rz(site-15.5),np.zeros(3)),cut=True))
    removed=old-h.metrics(part)[0]
    if not 0<removed<3.0:
        raise ValueError(f"Unexpected stem stock removal {removed}")
    h.write_step(target,[part])
    return dict(removed_mm3=removed,source_sha256=hashlib.sha256(source.read_bytes()).hexdigest())


def build(source,output):
    root=Path(__file__).resolve().parents[2]
    cfg=json.loads((source/"model.json").read_bytes())
    rotor=(root/cfg["rotor"]).parent
    cap=(root/cfg["cap"]).parent
    output.mkdir(exist_ok=True,parents=True)
    (output/"Blank").mkdir(exist_ok=True)
    records={}
    for name in ("nominal","limit","rib_stock"):
        records[name]=neck(rotor/(name+".step"),output/(name+".step"),5.411 if name=="limit" else 5.416)
    toe=5.512
    bottom=53.145
    rad=.018
    c=math.sqrt(.5)
    shape=[(toe,bottom+rad),(toe+rad*(1-c),bottom+rad*(1-c),toe+rad,bottom),
           (5.815,bottom),(5.833,bottom+.006),(5.85,bottom+.012),(5.85,53.56),
           (toe+.012,53.56),(toe,53.548)]
    for name in ("receiver_plate.step","Blank/receiver_plate.step"):
        records[name]=add_sites(cap/name,output/name,shape,16.,44.)
    cfg.update(rotor=(output/"limit.step").resolve().relative_to(root).as_posix(),
               cap=(output/"receiver_plate.step").resolve().relative_to(root).as_posix(),
               receiver_edge_max_mm=toe,lip_thickness_mm=53.56-bottom)
    cfg["broad_outer_seat"]=dict(stem_nominal_radius_mm=5.416,stem_limit_radius_mm=5.411,
             receiver_toe_radius_mm=toe,receiver_toe_height_mm=bottom,hook_root_radius_mm=.075,parts=records)
    (output/"model.json").write_text(json.dumps(cfg,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    a=p.parse_args()
    build(a.source,a.output)
