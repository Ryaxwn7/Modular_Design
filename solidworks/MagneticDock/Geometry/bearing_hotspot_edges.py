"""Locate receiver stress vertices on the unrotated CAD and identify neighbouring edge geometry."""
import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepTools import BRepTools
from OCP.GeomAPI import GeomAPI_ProjectPointOnSurf
from OCP.BRep import BRep_Tool
from OCP.gp import gp_Pnt, gp_Vec
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp
from OCP.TopTools import TopTools_IndexedDataMapOfShapeListOfShape
from OCP.TopoDS import TopoDS
from build_heads import read_servo, rz
from check_stroke import bounds


def normal_at(face,p):
    surface=BRep_Tool.Surface_s(face)
    proj=GeomAPI_ProjectPointOnSurf(p,surface,*BRepTools.UVBounds_s(face),1e-9)
    if not proj.NbPoints():return None
    u,v=proj.LowerDistanceParameters()
    pos,du,dv=gp_Pnt(),gp_Vec(),gp_Vec()
    surface.D1(u,v,pos,du,dv)
    norm=np.cross(du.Coord(),dv.Coord())
    if np.linalg.norm(norm)<1e-12:return None
    return norm/np.linalg.norm(norm)*(-1 if face.Orientation()==TopAbs_REVERSED else 1)


def edges_at(series,cap,output):
    table=series.read_bytes()
    rows=list(csv.DictReader(io.StringIO(table.decode("utf-8-sig"))))
    part=read_servo(cap)[0]
    mapping=TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(part,TopAbs_EDGE,TopAbs_FACE,mapping)
    edges=[TopoDS.Edge_s(mapping.FindKey(i)) for i in range(1,mapping.Extent()+1)]
    boxes=np.array([bounds(e) for e in edges])
    results=[]
    cache={}
    for row in rows:
        point=rz(float(row["passive_site"]))@np.array([float(row["cap_vertex_"+a+"_mm"]) for a in "xyz"])
        key=tuple(point)
        if key not in cache:
            vertex=BRepBuilderAPI_MakeVertex(gp_Pnt(*point)).Vertex()
            lower=np.linalg.norm(np.maximum(0,np.maximum(boxes[:,0]-point,point-boxes[:,1])),axis=1)
            best=math.inf; edge_id=None
            for idx in np.argsort(lower):
                if lower[idx]>best+1e-7:break
                d=BRepExtrema_DistShapeShape(vertex,edges[idx])
                if not d.IsDone():raise ValueError("CAD edge distance failed")
                if d.Value()<best:
                    best=d.Value();edge_id=int(idx);near=d.PointOnShape2(1)
            edge=edges[edge_id]
            faces=[TopoDS.Face_s(f) for f in mapping.FindFromIndex(edge_id+1)]
            normals=[normal_at(f,near) for f in faces]
            angle=None
            if len(normals)==2 and all(n is not None for n in normals):
                angle=math.degrees(math.acos(np.clip(normals[0]@normals[1],-1,1)))
            curve=BRepAdaptor_Curve(edge)
            first=curve.Value(curve.FirstParameter());last=curve.Value(curve.LastParameter())
            cache[key]=dict(edge_id=edge_id+1,distance_mm=best,edge_type=curve.GetType().name,
                            faces="/".join(BRepAdaptor_Surface(f).GetType().name for f in faces),
                            normals_angle_deg=angle,end_distance_mm=min(near.Distance(first),near.Distance(last)),
                            nearest_x_mm=near.X(),nearest_y_mm=near.Y(),nearest_z_mm=near.Z())
        results.append(dict(profile=row["profile"],stress_MPa=float(row["cap_vertex_MPa"]),
                            cad_x_mm=point[0],cad_y_mm=point[1],cad_z_mm=point[2],**cache[key]))
    output.parent.mkdir(exist_ok=True,parents=True)
    with output.open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=results[0])
        writer.writeheader();writer.writerows(results)
    output.with_suffix(".json").write_text(json.dumps(dict(
        sources={**{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (cap,Path(__file__))},
                 series.name:hashlib.sha256(table).hexdigest()},
        profiles=len(rows),scope="Distances measured in the physical receiver's CAD coordinate system after undoing the mesh clock. Edge indices apply only to this exact STEP."),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("series","cap","output"):p.add_argument(key,type=Path)
    a=p.parse_args()
    edges_at(a.series,a.cap,a.output)
