"""Measure opposing torque-key flank depths at the rotor's measured axial stop."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.GeomAbs import GeomAbs_Plane
from OCP.TopAbs import TopAbs_FACE,TopAbs_IN,TopAbs_ON
from build_heads import TopExp_Explorer,TopoDS,gp_Pnt,read_servo
from check_stroke import bounds


def walls(shape,deg):
    theta=math.radians(deg)
    tangent=np.array([-math.sin(theta),math.cos(theta),0.])
    matches=[]
    it=TopExp_Explorer(shape,TopAbs_FACE)
    while it.More():
        face=TopoDS.Face_s(it.Current())
        it.Next()
        surf=BRepAdaptor_Surface(face)
        if surf.GetType()!=GeomAbs_Plane:
            continue
        plane=surf.Plane()
        normal=np.array(plane.Axis().Direction().Coord())
        if abs(tangent@normal)>math.cos(math.radians(.15)):
            box=bounds(face)
            mid=box.mean(axis=0)
            delta=(math.degrees(math.atan2(mid[1],mid[0]))-deg+180.)%360.-180.
            if abs(delta)<.20 and 4.74<math.hypot(*mid[:2])<5.44:
                matches.append((face,box,normal,normal@np.array(plane.Location().Coord())))
    if not matches:
        raise ValueError(f"No CAD flank at {deg} degrees")
    return matches


def occupied(faces,deg,r,levels):
    used=np.zeros(len(levels),dtype=bool)
    for f,box,n,d in faces:
        ids=np.flatnonzero((levels>=box[0,2]-.00001)&(levels<=box[1,2]+.00001))
        for j in ids:
            val=(d-n[2]*levels[j])/(r*np.linalg.norm(n[:2]))
            if abs(val)>1:
                continue
            orient=math.atan2(n[1],n[0])
            ray=min((orient-math.acos(val),orient+math.acos(val)),
                    key=lambda a:abs((math.degrees(a)-deg+180.)%360.-180.))
            x,y=r*math.cos(ray),r*math.sin(ray)
            used[j]|=BRepClass_FaceClassifier(f,gp_Pnt(x,y,levels[j]),1e-7).State() in (TopAbs_IN,TopAbs_ON)
    return used


def run(rotor,cap,proof,output):
    a=read_servo(rotor)[0]
    b=read_servo(cap)[0]
    state=json.loads(proof.read_bytes())
    if "loaded_seating" in state:
        lift=state["loaded_seating"].get("lift_mm",.83)
    else:
        if state["scenario"]!=0 or not state["turn_clear"]:
            raise ValueError("Use a nominal successful thrust measurement")
        lift=state["lift_mm"][0]-.00005
    step=.0005
    z=np.arange(52.70,53.12,step)
    rows=[]
    for clock in (0.,120.,240.):
        for side,cap_deg,rot_deg in [("lower_angle",100.5,100.15-26),("upper_angle",105.8,106.15-26)]:
            ca=cap_deg+clock
            ra=rot_deg+clock
            fixed=walls(b,ca)
            moving=walls(a,ra)
            for r in (4.82,4.95,5.09,5.23,5.36):
                common=occupied(fixed,ca,r,z)&occupied(moving,ra,r,z-lift)
                ids=np.flatnonzero(common)
                if len(ids) and np.max(np.diff(ids),initial=0)>1:
                    raise ValueError("Detected disconnected intervals on a torque key")
                rows.append(dict(clock_deg=clock,side=side,radius_mm=r,lift_mm=lift,
                    resolved_depth_mm=(len(ids)-1)*step if len(ids) else 0.,step_mm=step))
    with output.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)
    output.with_suffix(".json").write_text(json.dumps(dict(measured_minimum_mm=min(r["resolved_depth_mm"] for r in rows),
        tested_radii_mm=[4.82,4.95,5.09,5.23,5.36],lift_mm=lift,step_mm=step,
        inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (rotor,cap,proof,Path(__file__))}),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("rotor","cap","proof","output"):
        p.add_argument(key,type=Path)
    a=p.parse_args()
    run(a.rotor,a.cap,a.proof,a.output)
