"""Increase the underside fillet of the receiver lip inside its existing outline."""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from relieve_mouth import (
    HERE, BRepAlgoAPI_Common, BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeWire, BRepCheck_Analyzer, BRepPrimAPI_MakeRevol,
    GC_MakeArcOfCircle, combine, gp_Ax1, gp_Dir, gp_Pnt, metrics, placed, read_servo, write_step,
)


def build(model,output,radius):
    loads=HERE.parents[1]
    config=json.loads(model.read_bytes())
    cap=read_servo(loads/config["cap"])[0]
    floor=53.56-config["lip_thickness_mm"]
    wall=5.953
    origin=wall-radius
    def point(r,z):return gp_Pnt(r,0,z)
    w=BRepBuilderAPI_MakeWire()
    first=point(origin,floor)
    last=point(wall,floor-radius)
    middle=point(origin+radius/math.sqrt(2),floor-radius+radius/math.sqrt(2))
    w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(first,middle,last).Value()).Edge())
    loop=[last,point(wall+.04,floor-radius),point(wall+.04,floor+.04),point(origin,floor+.04),first]
    for p,q in zip(loop,loop[1:]):
        w.Add(BRepBuilderAPI_MakeEdge(p,q).Edge())
    axis=gp_Ax1(point(0,0),gp_Dir(0,0,1))
    rib=BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire()).Face(),axis).Shape()
    # Keep the actual entrance cutouts and the split between lugs. The donor is
    # taken from deep inside the same plate, above the sculpted bearing land.
    donor=placed(cap,np.eye(3),np.array([0.,0.,-.16]))
    clip=BRepAlgoAPI_Common(donor,rib)
    if not clip.IsDone():raise ValueError("Failed to trim reinforcing band to receiver outline")
    new=combine(cap,clip.Shape())
    extra=metrics(new)[0]-metrics(cap)[0]
    if not BRepCheck_Analyzer(new).IsValid() or extra<=0:raise ValueError("Invalid lip fillet")
    output.mkdir(exist_ok=True,parents=True)
    path=output/"receiver_plate.step"
    write_step(path,[new])
    solids=TopExp_Explorer(read_servo(path)[0],TopAbs_SOLID)
    if not solids.More():raise ValueError("Empty receiver export")
    solids.Next()
    if solids.More():raise ValueError("Fillet is disconnected from the cap")
    config.update(cap=path.resolve().relative_to(loads).as_posix(),receiver_underside_fillet_mm=radius,
                  receiver_fillet_wall_radius_mm=wall,added_receiver_volume_mm3=extra)
    (output/"model.json").write_text(json.dumps(config,indent=2))
    print("Added material per head, mm3:",extra)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--radius",type=float,default=.090)
    args=parser.parse_args()
    build(args.model,args.output,args.radius)
