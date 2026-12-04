"""Compare the cold-open SolidWorks export with the design when repair splits or merges faces."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve,BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_FACE,TopAbs_EDGE,TopAbs_IN,TopAbs_ON,TopAbs_SOLID
from OCP.gp import gp_Pnt2d
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"Geometry"))
from build_heads import TopExp_Explorer,TopoDS,read_servo
from check_stroke import bounds


def inventory(path):
    imported,_,_=read_servo(path)
    it=TopExp_Explorer(imported,TopAbs_SOLID)
    if not it.More():
        raise ValueError("Expected one body in "+str(path))
    body=it.Current()
    it.Next()
    if it.More():
        raise ValueError("Multiple solids in "+str(path))
    props=GProp_GProps();BRepGProp.VolumeProperties_s(body,props,1.e-8)
    faces=[];boxes=[];points={}
    def add(p):
        points[tuple(np.round(p.Coord(),8))]=p
    it=TopExp_Explorer(body,TopAbs_FACE)
    while it.More():
        face=TopoDS.Face_s(it.Current());it.Next()
        faces.append(face);boxes.append(bounds(face))
        geom=BRepAdaptor_Surface(face)
        for u in np.linspace(geom.FirstUParameter(),geom.LastUParameter(),7):
            for v in np.linspace(geom.FirstVParameter(),geom.LastVParameter(),7):
                if BRepClass_FaceClassifier(face,gp_Pnt2d(u,v),1.e-7).State() in (TopAbs_IN,TopAbs_ON):
                    add(geom.Value(u,v))
        edges=TopExp_Explorer(face,TopAbs_EDGE)
        while edges.More():
            curve=BRepAdaptor_Curve(TopoDS.Edge_s(edges.Current()));edges.Next()
            for t in np.linspace(curve.FirstParameter(),curve.LastParameter(),9):
                add(curve.Value(t))
    return props.Mass(),np.array(props.CentreOfMass().Coord()),faces,np.array(boxes),points


def distance(samples,faces,boxes):
    maximum=0.;witness=None
    for coords,p in samples.items():
        xyz=np.asarray(coords)
        delta=np.maximum(np.maximum(boxes[:,0]-xyz,xyz-boxes[:,1]),0.)
        lower=np.linalg.norm(delta,axis=1)
        vertex=BRepBuilderAPI_MakeVertex(p).Vertex()
        best=float("inf")
        for idx in np.argsort(lower):
            if lower[idx]>best+2.e-7:
                break
            query=BRepExtrema_DistShapeShape(vertex,faces[idx])
            if query.IsDone():
                best=min(best,query.Value())
            if best<1.e-8:
                break
        if not np.isfinite(best):
            raise ValueError("Projection onto the opposite boundary failed")
        if best>maximum:
            maximum=best;witness=coords
    return dict(sample_count=len(samples),maximum_mm=maximum,at_mm=witness)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for k in ("source","export","native","output"):
        parser.add_argument(k,type=Path)
    a=parser.parse_args()
    v0,c0,f0,b0,p0=inventory(a.source)
    v1,c1,f1,b1,p1=inventory(a.export)
    checks=[distance(p0,f1,b1),distance(p1,f0,b0)]
    delta=abs(v1-v0);shift=float(np.linalg.norm(c1-c0))
    ok=delta<.001 and shift<.00010 and max(c["maximum_mm"] for c in checks)<.0005
    a.output.write_text(json.dumps(dict(passed=bool(ok),volume_mm3=[v0,v1],delta_volume_mm3=delta,
        centroid_shift_mm=shift,faces=[len(f0),len(f1)],bidirectional=checks,
        sources={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (a.source,a.export,a.native,Path(__file__))}),indent=2))
    if not ok:
        raise ValueError("Post-repair export does not match the design within the comparison limits")
