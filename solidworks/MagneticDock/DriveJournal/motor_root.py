"""Add tangent arcs at the 26 motor-pinion roots and retain the checked shaft centers."""
import argparse
import csv
import hashlib
import json
import math
import shutil
from pathlib import Path

import numpy as np
from shapely import Point,Polygon
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCP.GC import GC_MakeArcOfCircle
import build_drive as d


def shape(spec,radius):
    count=spec["external_teeth"][0];mod=spec["external_module_mm"]
    pts=np.array(d.tooth_teeth(count,mod,False,180+180/count,range(count),spec["profiles"]["motor"]))
    roots=np.isclose(np.linalg.norm(pts,axis=1),np.min(np.linalg.norm(pts,axis=1)))
    if roots.sum()!=2*count:raise ValueError("Missing root intersections")
    sections=[]
    for i,p in enumerate(pts):
        if not roots[i]:
            sections.append([p])
            continue
        incoming=p-pts[i-1];outgoing=pts[(i+1)%len(pts)]-p
        u=incoming/np.linalg.norm(incoming);v=outgoing/np.linalg.norm(outgoing)
        turn=math.atan2(u[0]*v[1]-u[1]*v[0],u@v)
        length=radius*math.tan(abs(turn)/2)
        if turn>=0 or length>.48*min(np.linalg.norm(incoming),np.linalg.norm(outgoing)):
            raise ValueError("Fillet does not fit the tooth space")
        start=p-length*u
        center=start+radius*np.array([u[1],-u[0]])
        phi=math.atan2(*(start-center)[::-1])
        angles=phi+np.linspace(0,turn,33)
        arc=center+radius*np.stack((np.cos(angles),np.sin(angles)),axis=1)
        if np.linalg.norm(arc[-1]-(p+length*v))>1e-8:raise ValueError("Invalid tangent arc")
        sections.append(arc)
    point=lambda x:d.gp_Pnt(*x,0.)
    wire=d.BRepBuilderAPI_MakeWire()
    for i,section in enumerate(sections):
        wire.Add(BRepBuilderAPI_MakeEdge(point(sections[i-1][-1]),point(section[0])).Edge())
        if len(section)>1:
            arc=GC_MakeArcOfCircle(point(section[0]),point(section[16]),point(section[-1]))
            wire.Add(BRepBuilderAPI_MakeEdge(arc.Value()).Edge())
    poly=Polygon(np.vstack(sections))
    body=d.BRepPrimAPI_MakePrism(d.BRepBuilderAPI_MakeFace(wire.Wire()).Face(),d.gp_Vec(0,0,.54)).Shape()
    body=d.sub(body,d.disk(.4,-.1,.64))
    body=d.placed(body,d.rz(d.PHASE),np.r_[d.M,d.FACE-4.91])
    if not d.BRepCheck_Analyzer(body).IsValid():raise ValueError("Invalid pinion solid")
    volume,com=d.metrics(body)
    if abs(volume/.54+math.pi*.4**2-poly.area)>1e-5:raise ValueError("Arc projection disagrees with solid")
    return body,poly,volume,com


def build(source,output,radius):
    spec=json.loads((source/"gears.json").read_bytes())
    body,poly,vol,com=shape(spec,radius)
    name=f"motor_pinion_{spec['external_teeth'][0]}"
    folder=output/"Parts";folder.mkdir(parents=True,exist_ok=True)
    with (source/"drive.csv").open() as f:rows=list(csv.DictReader(f))
    for row in rows:
        file=row["part"]+".step"
        if row["part"]==name:
            d.write_step(folder/file,[body])
            row.update(volume_mm3=vol,com_x_mm=com[0],com_y_mm=com[1],com_z_pitch_mm=com[2])
        else:shutil.copyfile(source/"Parts"/file,folder/file)
    with (output/"drive.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    spec["geometry"][name]=hashlib.sha256((folder/(name+".step")).read_bytes()).hexdigest()
    spec.update(motor_root_radius_mm=radius,motor_section_xy_mm=list(poly.exterior.coords),
                minimum_motor_pinion_radial_stock_mm=poly.exterior.distance(Point(0,0))-.4)
    (output/"gears.json").write_text(json.dumps(spec,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--radius",type=float,required=True)
    a=p.parse_args();build(a.source,a.output,a.radius)
