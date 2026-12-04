"""Normalize STEP seams for Gmsh, then compare both trimmed boundaries in OpenCascade."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np


def verify(source,dest):
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"Geometry"))
    import build_heads as h
    from OCP.BRepAdaptor import BRepAdaptor_Curve,BRepAdaptor_Surface
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.BRepClass import BRepClass_FaceClassifier
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_EDGE,TopAbs_FACE,TopAbs_IN,TopAbs_ON
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Pnt2d

    def items(shape,kind,cast):
        it=h.TopExp_Explorer(shape,kind)
        while it.More():
            yield cast(it.Current())
            it.Next()
    def props(shape,func):
        g=GProp_GProps();func(shape,g,1e-8)
        return g.Mass(),np.array(g.CentreOfMass().Coord())
    def inventory(path):
        sh=h.read_servo(path)[0]
        faces=list(items(sh,TopAbs_FACE,TopoDS.Face_s))
        return props(sh,BRepGProp.VolumeProperties_s),faces,[props(f,BRepGProp.SurfaceProperties_s) for f in faces]
    (v0,c0),f0,ref=inventory(source)
    (v1,c1),f1,test=inventory(dest)
    if abs(v0-v1)>2e-5 or np.linalg.norm(c1-c0)>5e-6 or len(f0)!=len(f1):
        raise ValueError("Volume, centroid or face count changed during STEP seam normalization")
    match=np.argmin(np.linalg.norm(np.array([c for _,c in ref])[:,None]-np.array([c for _,c in test]),axis=2),axis=1)
    if len(set(match))!=len(f0):raise ValueError("Ambiguous trimmed face correspondence")
    worst=0.;count=0;area_error=0.
    for i,j in enumerate(match):
        area_error=max(area_error,abs(ref[i][0]-test[j][0]))
        for a,b in ((f0[i],f1[j]),(f1[j],f0[i])):
            surface=BRepAdaptor_Surface(a)
            sample=[]
            for u in np.linspace(surface.FirstUParameter(),surface.LastUParameter(),5)[1:-1]:
                for v in np.linspace(surface.FirstVParameter(),surface.LastVParameter(),5)[1:-1]:
                    if BRepClass_FaceClassifier(a,gp_Pnt2d(u,v),1e-8).State() in (TopAbs_IN,TopAbs_ON):
                        sample.append(surface.Value(u,v))
            for edge in items(a,TopAbs_EDGE,TopoDS.Edge_s):
                curve=BRepAdaptor_Curve(edge)
                sample.extend(curve.Value(t) for t in np.linspace(curve.FirstParameter(),curve.LastParameter(),3))
            for p in sample:
                dist=BRepExtrema_DistShapeShape(BRepBuilderAPI_MakeVertex(p).Vertex(),b)
                if not dist.IsDone():raise ValueError("Boundary distance failed")
                worst=max(worst,dist.Value());count+=1
    if worst>.0001 or area_error>.0001:raise ValueError(f"Trimmed boundary changed: {worst} mm, {area_error} mm2")
    report=dict(volume_mm3=[v0,v1],centroid_shift_mm=float(np.linalg.norm(c1-c0)),faces=len(f0),
                max_face_area_delta_mm2=area_error,bidirectional_samples=count,maximum_sampled_boundary_distance_mm=worst,
                import_tolerance_mm=1e-6,sha256={str(p.name):hashlib.sha256(p.read_bytes()).hexdigest() for p in (source,dest)})
    dest.with_suffix(".json").write_text(json.dumps(report,indent=2))
    print(report,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path);p.add_argument("dest",type=Path)
    p.add_argument("--verify",action="store_true")
    args=p.parse_args()
    if args.verify:verify(args.source,args.dest)
    else:
        import gmsh
        gmsh.initialize()
        try:
            gmsh.option.setNumber("General.Terminal",0)
            for opt in ("OCCFixSmallEdges","OCCFixSmallFaces","OCCFixDegenerated","OCCSewFaces","OCCMakeSolids"):
                gmsh.option.setNumber("Geometry."+opt,1)
            gmsh.option.setNumber("Geometry.Tolerance",1e-6)
            bodies=gmsh.model.occ.importShapes(str(args.source))
            if len(bodies)!=1 or bodies[0][0]!=3:raise ValueError("Expected one repaired solid")
            gmsh.model.occ.synchronize()
            args.dest.parent.mkdir(parents=True,exist_ok=True)
            gmsh.write(str(args.dest))
        finally:gmsh.finalize()
        cad=Path(__file__).resolve().parents[3]/"swarm-bots/.venv/Scripts/python.exe"
        subprocess.run([str(cad),__file__,str(args.source),str(args.dest),"--verify"],check=True)
