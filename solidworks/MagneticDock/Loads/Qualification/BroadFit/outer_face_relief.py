"""Machine a continuous end relief on the broad outer receiver lip; retain its structural root."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from rim_fusion import one_solid
from root_transition import h,Geom_BezierCurve,TColgp_Array1OfPnt


def finish(source,target,floor,center_remove,end_remove,controls=None):
    part=h.read_servo(source)[0]
    initial=h.metrics(part)[0]
    tool=h.BRepOffsetAPI_ThruSections(True,False,1e-7)
    tool.SetMaxDegree(3)
    for deg in np.linspace(14.,46.,65):
        theta=math.radians(deg)
        t=np.clip((abs(deg-33.)-3.5)/6.5,0.,1.)
        blend=t*t*(3.-2.*t)
        z=floor+center_remove+end_remove*blend
        inner_z=z
        if controls is not None:
            weights=np.array([(1-blend)**2,2*blend*(1-blend),blend**2])
            inner_z,z=floor+np.asarray(controls).reshape(2,3)@weights/1000.
        def point(r,z):
            return h.gp_Pnt(r*math.cos(theta),r*math.sin(theta),z)
        wire=h.BRepBuilderAPI_MakeWire()
        def line(a,b):
            wire.Add(h.BRepBuilderAPI_MakeEdge(point(*a),point(*b)).Edge())
        bottom=floor-.05
        if controls is None:
            line((5.484,z),(5.808,z))
        else:
            line((5.484,inner_z),(5.530,inner_z))
            surface=TColgp_Array1OfPnt(1,4)
            for i,(r,level) in enumerate(((5.530,inner_z),(5.530+.278/3,inner_z),(5.808-.278/3,z),(5.808,z)),1):
                surface.SetValue(i,point(r,level))
            wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(surface)).Edge())
        poles=TColgp_Array1OfPnt(1,4)
        for i,(r,level) in enumerate(((5.808,z),(5.834,z),(5.875,bottom),(5.892,bottom)),1):
            poles.SetValue(i,point(r,level))
        wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
        corners=[(5.892,bottom),(5.892,bottom-.032),(5.484,bottom-.032),(5.484,inner_z)]
        for a,b in zip(corners,corners[1:]):
            line(a,b)
        tool.AddWire(wire.Wire())
    tool.Build()
    if not tool.IsDone():
        raise ValueError("Could not loft outer lip cutter")
    for site in h.PINS:
        part=one_solid(h.combine(part,h.placed(tool.Shape(),h.rz(site),np.zeros(3)),cut=True))
    removed=initial-h.metrics(part)[0]
    if not 0.<removed<.5:
        raise ValueError(f"Unexpected outer seat stock removal {removed}")
    target.parent.mkdir(parents=True,exist_ok=True)
    h.write_step(target,[part])
    return dict(removed_mm3=removed,source_sha256=hashlib.sha256(source.read_bytes()).hexdigest())


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--controls",type=Path);p.add_argument("--stock",type=Path)
    args=p.parse_args()
    cfg=json.loads((args.source/"model.json").read_bytes())
    root=Path(__file__).resolve().parents[2]
    cap=root/cfg["cap"]
    floor=cfg["broad_outer_seat"]["receiver_toe_height_mm"]
    center_remove,end_remove=.009,.020
    controls=None
    stock=cap.parent
    if args.controls or args.stock:
        if not (args.controls and args.stock):
            raise ValueError("Machined controls require the source stock for the previous receiver surface")
        controls=json.loads(args.controls.read_bytes())["chosen_um"]
        if len(controls)!=6 or not all(np.isfinite(controls)) or min(controls)<0. or max(controls)>42.:
            raise ValueError("Six bounded absolute control depths in micrometres are required")
        stock=args.stock
        for name,part in cfg["outer_face_relief"]["parts"].items():
            if hashlib.sha256((stock/name).read_bytes()).hexdigest()!=part["source_sha256"]:
                raise ValueError("The machining stock is different from the baseline: "+name)
    records={name:finish(stock/name,args.output/name,floor,center_remove,end_remove,controls)
             for name in ("receiver_plate.step","Blank/receiver_plate.step")}
    cfg["outer_face_relief"]=dict(center_deg=33.,center_remove_mm=center_remove,
        additional_end_relief_mm=end_remove,flat_half_angle_deg=3.5,full_relief_half_angle_deg=10.,parts=records)
    if controls is not None:
        cfg["outer_face_relief"]=dict(center_deg=33.,flat_half_angle_deg=3.5,full_relief_half_angle_deg=10.,
            radial_blend_mm=[5.530,5.808],control_heights_um=controls,parts=records,
            design_input_sha256=hashlib.sha256(args.controls.read_bytes()).hexdigest())
    cfg["lip_thickness_mm"]=53.56-(floor+(center_remove if controls is None else min(controls)/1000.))
    cfg["cap"]=(args.output/"receiver_plate.step").resolve().relative_to(root).as_posix()
    (args.output/"model.json").write_text(json.dumps(cfg,indent=2))
