"""Compare the machined outer lands of the cold-open SolidWorks part to the FE geometry."""
import argparse
import hashlib
import json
import math
from pathlib import Path

from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Dir,gp_Lin,gp_Pnt

from build_heads import read_servo


def section_query(path):
    shape=read_servo(path)[0]
    query=IntCurvesFace_ShapeIntersector()
    query.Load(shape,1e-7)
    def section(x,y):
        query.Perform(gp_Lin(gp_Pnt(x,y,53.),gp_Dir(0,0,1)),-.3,.65)
        if not query.IsDone():
            raise ValueError("Incomplete seat intersection")
        z=sorted(query.Pnt(i).Z() for i in range(1,query.NbPnt()+1))
        return [v for i,v in enumerate(z) if not i or v-z[i-1]>1e-5]
    return section


def compare(reference,native,part,output):
    base,actual=map(section_query,(reference,native))
    worst=0.;witness=None;hits=[0,0,0];probes=0
    for site in range(3):
        for angle in range(16,46):
            t=math.radians(120*site+angle+.21)
            for i in range(19):
                r=5.49+i*.021
                x,y=r*math.cos(t),r*math.sin(t)
                a,b=base(x,y),actual(x,y)
                if len(a)!=len(b):
                    raise ValueError(f"Different material intervals at {x,y}: {a}, {b}")
                probes+=1
                if any(53.14<z<53.19 for z in a):
                    hits[site]+=1
                for z,q in zip(a,b,strict=True):
                    if abs(z-q)>worst:
                        worst=abs(z-q);witness=dict(x_mm=x,y_mm=y,reference_z_mm=z,native_z_mm=q)
    report=dict(rays=probes,seat_hits_by_site=hits,max_boundary_difference_mm=worst,witness=witness,
                inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (reference,native,part,Path(__file__))})
    output.write_text(json.dumps(report,indent=2))
    if min(hits)<20 or worst>.001:
        raise ValueError(f"Cold-open native seat did not match reference: {report}")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("reference","native","part","output"):
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    compare(args.reference,args.native,args.part,args.output)
