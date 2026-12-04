"""Locate finite, opposed bearing disks on the actual front faces of both caps."""
import argparse
import csv
import hashlib
import math
from pathlib import Path

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.GeomAbs import GeomAbs_Plane
from OCP.TopAbs import TopAbs_FACE,TopAbs_IN,TopAbs_REVERSED,TopAbs_WIRE
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.gp import gp_Pnt
from build_heads import FACE,TopExp_Explorer,TopoDS,read_servo
from check_stroke import bounds


def front_faces(cap):
    shape=read_servo(cap)[0]
    faces=[]
    it=TopExp_Explorer(shape,TopAbs_FACE)
    while it.More():
        face=TopoDS.Face_s(it.Current())
        it.Next()
        g=BRepAdaptor_Surface(face)
        if g.GetType()!=GeomAbs_Plane:
            continue
        plane=g.Plane()
        normal=plane.Axis().Direction().Z()*(-1 if face.Orientation()==TopAbs_REVERSED else 1)
        if normal<1.-1e-10 or abs(plane.Location().Z()-FACE)>1e-6:
            continue
        wires=[]
        edges=TopExp_Explorer(face,TopAbs_WIRE)
        while edges.More():
            wire=edges.Current()
            wires.append((bounds(wire),wire))
            edges.Next()
        faces.append((face,wires))
    if not faces:
        raise ValueError("No outward-facing planar face at the mating datum")
    return faces


def clearance(faces,xy):
    position=np.r_[xy,FACE]
    point=gp_Pnt(*position)
    vertex=BRepBuilderAPI_MakeVertex(point).Vertex()
    for face,wires in faces:
        if BRepClass_FaceClassifier(face,point,1e-8).State()!=TopAbs_IN:
            continue
        best=math.inf
        for box,wire in wires:
            lower=np.linalg.norm(np.maximum(np.maximum(box[0]-position,position-box[1]),0.))
            if lower>=best:
                continue
            query=BRepExtrema_DistShapeShape(vertex,wire)
            if not query.IsDone():
                raise ValueError("Distance to a trimmed face boundary failed")
            best=min(best,query.Value())
        return best
    return 0.


def run(cap,output):
    faces=front_faces(cap)
    rows=[]
    for radius in (6.15,6.25,6.35):
        points={a:radius*np.array([math.cos(math.radians(a)),math.sin(math.radians(a))]) for a in range(0,360,5)}
        margins={a:clearance(faces,p) for a,p in points.items()}
        # Registration uncertainty moves a point in the peer frame. These disks
        # stay wholly inside the planar footprint regardless of that displacement.
        offset=.065
        roll=.16
        for clock in (60,180,300):
            for angle,xy in points.items():
                peer_angle=(clock-angle)%360
                peer_bound=margins[peer_angle]-offset-2*radius*math.sin(math.radians(roll)/2)
                disk=max(0.,min(margins[angle],peer_bound)-1e-6)
                rows.append(dict(clock_deg=clock,radius_mm=radius,angle_deg=angle,x_mm=xy[0],y_mm=xy[1],
                    active_trim_mm=margins[angle],peer_trim_mm=margins[peer_angle],offset_bound_mm=offset,
                    roll_bound_deg=roll,guaranteed_disk_radius_mm=disk))
    output.parent.mkdir(exist_ok=True,parents=True)
    with output.open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0])+["cap_sha256"])
        writer.writeheader()
        digest=hashlib.sha256(cap.read_bytes()).hexdigest()
        writer.writerows(dict(**row,cap_sha256=digest) for row in rows)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("cap",type=Path)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    run(a.cap,a.output)
