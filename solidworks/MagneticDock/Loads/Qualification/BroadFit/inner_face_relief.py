"""Finish the inner receiver land with a tangent circumferential end relief."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from rim_fusion import one_solid
from root_transition import h,Geom_BezierCurve,TColgp_Array1OfPnt


def machine(source,dest,floor,depth,radial_depth=0.,extension=0.):
    part=h.read_servo(source)[0]
    before=h.metrics(part)[0]
    cutter=h.BRepOffsetAPI_ThruSections(True,False,1.e-7)
    cutter.SetMaxDegree(3)
    for deg in np.linspace(14.5,45.5,63):
        a=math.radians(deg)
        value=min(1.,max(0.,(abs(deg-33.)-4.5)/6.5))
        z=floor+.0005+depth*value*value*(3.-2.*value)
        def p(r,height):
            return h.gp_Pnt(r*math.cos(a),r*math.sin(a),height)
        wire=h.BRepBuilderAPI_MakeWire()
        def blend(start,finish):
            r1,z1=start
            r2,z2=finish
            poles=TColgp_Array1OfPnt(1,4)
            for i,(r,height) in enumerate((start,((2*r1+r2)/3,z1),((r1+2*r2)/3,z2),finish),1):
                poles.SetValue(i,p(r,height))
            wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
        if radial_depth:
            # Keep the cutter entrance behind the loaded band. Relieve both edges
            # of the receiver seat while preserving the angular finish at every radius.
            start=(4.080-extension,floor-.014)
            stations=[start,(4.140-extension,z+radial_depth),(4.225-extension,z),(4.250,z),(4.341,z+radial_depth)]
            for first,last in zip(stations,stations[1:]):
                blend(first,last)
            end=stations[-1]
        else:
            start=(4.118-extension,floor-.014)
            end=(4.203-extension,z)
            poles=TColgp_Array1OfPnt(1,4)
            for i,(r,height) in enumerate((start,(4.142-extension,floor-.014),(4.180-extension,z),end),1):
                poles.SetValue(i,p(r,height))
            wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
        pts=[end,(4.357,end[1]),(4.357,floor-.09),(start[0],floor-.09),start]
        for left,right in zip(pts,pts[1:]):
            wire.Add(h.BRepBuilderAPI_MakeEdge(p(*left),p(*right)).Edge())
        cutter.AddWire(wire.Wire())
    cutter.Build()
    if not cutter.IsDone():
        raise ValueError("Inner relief cutter failed")
    for clock in h.PINS:
        part=one_solid(h.combine(part,h.placed(cutter.Shape(),h.rz(clock),np.zeros(3)),cut=True))
    removed=before-h.metrics(part)[0]
    if not 0 < removed < .08:
        raise ValueError("Unexpected inner crown stock removal")
    dest.parent.mkdir(exist_ok=True,parents=True)
    h.write_step(dest,[part])
    return dict(removed_mm3=removed,source_sha256=hashlib.sha256(source.read_bytes()).hexdigest())


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--depth",type=float,default=.012)
    p.add_argument("--radial-depth",type=float,default=0.)
    args=p.parse_args()
    model=json.loads((args.source/"model.json").read_bytes())
    cap=Path(__file__).resolve().parents[2]/model["cap"]
    records={}
    extension=model["inner_bearing"].get("inward_extension_mm",0.)
    for name in ("receiver_plate.step","Blank/receiver_plate.step"):
        records[name]=machine(cap.parent/name,args.output/name,model["inner_bearing"]["receiver_floor_mm"],args.depth,args.radial_depth,extension)
    model["inner_bearing"]["circumferential_relief"]=dict(center_deg=33.,start_deg=4.5,end_deg=11.,
                                                        depth_mm=args.depth,central_removal_mm=.0005,parts=records)
    model["cap"]=(args.output/"receiver_plate.step").resolve().relative_to(Path(__file__).resolve().parents[2]).as_posix()
    if args.radial_depth:
        model["inner_bearing"]["radial_relief"]=dict(depth_mm=args.radial_depth,
            full_depth_radii_mm=[4.140-extension,4.341],center_radii_mm=[4.225-extension,4.250])
    (args.output/"model.json").write_text(json.dumps(model,indent=2))
