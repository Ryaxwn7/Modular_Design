"""Compare centered circumspheres of the original and current editable robot (mm).

The neutral Pitch pivot is on the radial Yaw line. This gives a closed form
maximum over any Pitch trajectory within +/-120 degrees for each mesh vertex.
"""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import sys
from itertools import product
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"Geometry"))
from build_heads import FACE, WORK, placed, read_servo
from check_stroke import bounds, active, load,drive_manifest
sys.path.insert(0,str(WORK/"solidworks/FourLeg/Verification"))
from verify_fold_ports import inspect_sources, frame_at, forward, RobotModel, RUN


def vertices(sh, boxed_faces=None):
    BRepMesh_IncrementalMesh(sh,.003,False,.045,False)
    exp=TopExp_Explorer(sh,TopAbs_FACE)
    while exp.More():
        face=TopoDS.Face_s(exp.Current());loc=TopLoc_Location()
        tr=BRep_Tool.Triangulation_s(face,loc)
        if tr is None or tr.NbNodes()==0:
            # A very thin trimmed face can be smaller than the mesh deflection.
            # The maximum distance over its exact Cartesian box occurs at a
            # corner, including after taking the supremum over pitch angles.
            box=bounds(face)
            if boxed_faces is not None:boxed_faces.append(box)
            yield from product(*box.T)
        else:
            transform=loc.Transformation()
            yield from (tr.Node(i).Transformed(transform).Coord() for i in range(1,tr.NbNodes()+1))
        exp.Next()


def radii(points,pivot,pitch):
    x,y,z=points.T
    a=np.clip(-np.arctan2(x,z),-2*np.pi/3,2*np.pi/3) if pitch else np.zeros_like(x)
    r2=x*x+y*y+z*z+pivot*pivot
    return np.sqrt(r2+2*pivot*z),np.sqrt(r2+2*pivot*(z*np.cos(a)-x*np.sin(a))),np.rad2deg(a)


def candidate_paths(candidate):
    if candidate is None:return {}
    paths={}
    for name,item in json.loads(candidate.read_bytes()).items():
        path=HERE.parent/item["path"]
        if hashlib.sha256(path.read_bytes()).hexdigest()!=item["sha256"]:
            raise ValueError("Candidate geometry changed: "+str(path))
        paths[name]=path
    return paths


def run(native,candidate=None,output=None):
    if candidate and not output:raise ValueError("Choose a candidate result path")
    labels,shapes,_,_=inspect_sources(native)
    robot=RobotModel((RUN/"generate/robot.urdf").read_bytes());home=forward(robot,np.zeros(8))
    rows=[]
    roles={r["part"]:r["motion_group"] for r in csv.DictReader((WORK/"solidworks/R23/Motion/component_frames.csv").open(encoding="utf-8-sig"))}
    def inspect(version,part,sh,pivot,pitch):
        b=np.array(list(product(*bounds(sh).T)))
        coarse=radii(b,pivot,pitch)
        if np.max(coarse[1])<98.0:
            rows.append((version,part,"box_bound",np.max(coarse[0]),np.max(coarse[1]),""));return
        boxed=[]
        vert=np.array(list(vertices(sh,boxed)))
        rest,sweep,a=radii(vert,pivot,pitch)
        method="surface_0.003mm"+(f"+{len(boxed)}_exact_face_boxes" if boxed else "")
        rows.append((version,part,method,max(rest),max(sweep),a[np.argmax(sweep)]))
    for row,sh in zip(labels,shapes):
        name=row["part"];n=int(row["leg"])
        if n:
            p=frame_at(home,robot.active[2*n-1].child)
            sh=placed(sh,p.rotation.T,-1000*p.rotation.T@p.position)
            offset=p.rotation.T@p.position*1000
            if np.linalg.norm(offset[:2])>1e-6:raise ValueError("non-radial pivot")
            pivot=offset[2]
            rotating=row["frame"] in (robot.active[2*n-1].name,robot.active[2*n-1].child)
            # Entire swept inputs stay far inside the body sphere. Explicitly
            # bound them about their own shaft instead of freezing gear teeth.
            if roles.get(name) in ("PitchInput","YawInput"):
                b=np.array(list(product(*bounds(sh).T)))
                if roles[name]=="PitchInput":
                    bound=np.linalg.norm([0,0,pivot+9])+np.max(np.linalg.norm(b-[0,0,9],axis=1))
                else:
                    bound=np.hypot(2*16.81+np.max(np.linalg.norm(b[:,:2],axis=1)),np.max(np.abs(pivot+b[:,2])))
                if bound>=98:raise ValueError((n,name,bound))
                rows.append(("baseline",f"L{n}_{name}","gear_sweep_bound",bound,bound,""));continue
        else:pivot=0.;rotating=False
        inspect("baseline",f"L{n}_{name}",sh,pivot,rotating)
    inputs=json.loads(candidate.read_bytes()) if candidate else None
    head=load(inputs)
    if candidate:
        groups={r["part"]:r["group"] for r in csv.DictReader(drive_manifest(inputs).open())}
        for name,path in candidate_paths(candidate).items():
            group=groups[name] if name in groups else head[name][1]
            head[name]=(placed(read_servo(path)[0],np.eye(3),[0,0,-FACE]),group,None)
    for name,(sh,g,_) in head.items():
        if active(g,0.):inspect("replacement",name,placed(sh,np.eye(3),np.array([0.,0.,FACE])),46.35,True)
    for row in csv.DictReader((HERE.parent/"Electronics/pitch_bus.csv").open()):
        sh=read_servo(HERE.parent/"Electronics/BusParts"/(row["part"]+".step"))[0]
        inspect("replacement",row["part"],sh,46.35,row["group"]=="bus_pitch")
    with (output or HERE/"radial_envelope.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow("inventory part method neutral_radius_mm any_pitch_radius_mm extremum_pitch_deg".split());w.writerows(rows)
    for version in ("baseline","replacement"):
        items=[r for r in rows if r[0]==version]
        print(version,[max(items,key=lambda r:r[idx]) for idx in (3,4)])


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--native",type=Path,default=Path(os.environ["TEMP"])/"fourleg_native_work/fourleg_neutral_verified.step")
    p.add_argument("--candidate",type=Path)
    p.add_argument("--output",type=Path)
    args=p.parse_args()
    run(args.native,args.candidate,args.output)
