"""Intersect each moving compression land with the actual opposing stationary front face."""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Plane
from OCP.TopAbs import TopAbs_FACE,TopAbs_REVERSED
from build_heads import BRepAlgoAPI_Common,BRepGProp,FACE,GProp_GProps,TopExp_Explorer,TopoDS,placed,read_servo,rz
from check_stroke import FLIP


def planes(part,z):
    result=[]
    it=TopExp_Explorer(part,TopAbs_FACE)
    while it.More():
        face=TopoDS.Face_s(it.Current())
        it.Next()
        g=BRepAdaptor_Surface(face)
        if g.GetType()!=GeomAbs_Plane:
            continue
        p=g.Plane()
        sign=-1 if face.Orientation()==TopAbs_REVERSED else 1
        if p.Axis().Direction().Z()*sign>1.-1e-9 and abs(p.Location().Z()-z)<1e-6:
            result.append(face)
    return result


def measure(rotor,cap,height,output):
    jaws=planes(read_servo(rotor)[0],height)
    ceiling=planes(read_servo(cap)[0],FACE)
    if len(jaws)!=3 or not ceiling:
        raise ValueError(f"Expected three ground jaws and an opposed face, found {len(jaws)} and {len(ceiling)}")
    rows=[]
    for clock in (60,180,300):
        for sign in (0,1,-1):
            peer=rz(clock+sign*.16)@FLIP
            faces=[placed(f,peer,np.array([-.032*sign,-.015*sign,FACE])) for f in ceiling]
            for jaw in jaws:
                land=placed(jaw,rz(26),np.array([.025*sign,.014*sign,-height]))
                props=GProp_GProps()
                for target in faces:
                    intersect=BRepAlgoAPI_Common(land,target)
                    if not intersect.IsDone():
                        raise ValueError("Trimmed planar intersection failed")
                    section=GProp_GProps()
                    BRepGProp.SurfaceProperties_s(intersect.Shape(),section)
                    props.Add(section)
                area=props.Mass()
                if area<1e-7:
                    raise ValueError("Compression jaw misses the opposing front face")
                x,y,z=props.CentreOfMass().Coord()
                site=round((math.degrees(math.atan2(y,x))-19.)/120)*120%360
                rows.append(dict(clock_deg=clock,offset_sign=sign,site_deg=site,area_mm2=area,
                    x_mm=x,y_mm=y,rotor_top_z_mm=height,face_datum_mm=FACE))
    if len({(r["clock_deg"],r["offset_sign"],r["site_deg"]) for r in rows})!=27:
        raise ValueError("Could not identify all three distinct compression lands")
    output.parent.mkdir(exist_ok=True,parents=True)
    with output.open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("rotor","cap","output"):
        p.add_argument(key,type=Path)
    p.add_argument("--height",type=float,default=52.840)
    a=p.parse_args()
    measure(a.rotor,a.cap,a.height,a.output)
