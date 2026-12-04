"""Brace the thin upper thrust shelf against the roof of the receiving slot at its entry end."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from rim_fusion import one_solid
from root_transition import h,Geom_BezierCurve,TColgp_Array1OfPnt


def gusset(end,taper):
    loft=h.BRepOffsetAPI_ThruSections(True,False,1e-7)
    loft.SetMaxDegree(3)
    roof=53.185
    for angle in np.linspace(16.3,end,32):
        # Ease the axial fill into both ends. The full section reaches the
        # upper face of the shelf and leaves the lower thrust datum intact.
        f=np.clip(min((angle-16.3)/1.2,(end-angle)/taper),0.,1.)
        far=53.177-.160*f*f*(3.-2.*f)
        t=math.radians(angle)
        def point(r,z):
            return h.gp_Pnt(r*math.cos(t),r*math.sin(t),z)
        wire=h.BRepBuilderAPI_MakeWire()
        poles=TColgp_Array1OfPnt(1,4)
        for i,(r,z) in enumerate(((5.818,53.177),(5.85,53.177),(5.888,far),(5.920,far)),1):
            poles.SetValue(i,point(r,z))
        wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
        outline=[(5.920,far),(5.987,far),(5.987,roof),(5.818,roof),(5.818,53.177)]
        for a,b in zip(outline,outline[1:]):
            wire.Add(h.BRepBuilderAPI_MakeEdge(point(*a),point(*b)).Edge())
        loft.AddWire(wire.Wire())
    loft.Build()
    if not loft.IsDone():
        raise ValueError("Thrust gusset loft failed")
    return loft.Shape()


def build(root,output,end,taper):
    loads=Path(__file__).resolve().parents[2]
    cfg=json.loads((root/"model.json").read_bytes())
    src=(loads/cfg["cap"]).parent
    if not 0.<taper<end-17.5:
        raise ValueError("The thrust shelf needs an interior untapered portion")
    feature=gusset(end,taper)
    records={}
    for name in ("receiver_plate.step","Blank/receiver_plate.step"):
        path=src/name
        part=h.read_servo(path)[0]
        initial=h.metrics(part)[0]
        for site in h.PINS:
            try:
                part=one_solid(h.combine(part,h.placed(feature,h.rz(site),np.zeros(3))))
            except ValueError as error:
                raise ValueError(f"Invalid joint on {name}, index {site} degrees") from error
        gain=h.metrics(part)[0]-initial
        if not 0.<gain<.15:
            raise ValueError(f"Unexpected thrust reinforcement volume {gain} mm3")
        dest=output/name
        dest.parent.mkdir(exist_ok=True,parents=True)
        h.write_step(dest,[part])
        records[name]=dict(added_mm3=gain,source_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    cfg["cap"]=(output/"receiver_plate.step").resolve().relative_to(loads).as_posix()
    cfg["thrust_shelf_root_gusset"]=dict(radii_mm=[5.818,5.987],angles_deg=[16.3,end],end_taper_deg=taper,
        shelf_top_mm=53.021,roof_mm=53.185,parts=records)
    (output/"model.json").write_text(json.dumps(cfg,indent=2))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path);parser.add_argument("output",type=Path)
    parser.add_argument("--end",type=float,default=21.8);parser.add_argument("--taper",type=float,default=1.5)
    args=parser.parse_args()
    build(args.source,args.output,args.end,args.taper)
