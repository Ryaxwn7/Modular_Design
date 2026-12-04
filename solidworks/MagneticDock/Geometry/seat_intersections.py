"""Locate material intersections in the stationary receiver's frame during lock travel."""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.TopAbs import TopAbs_VERTEX
from build_heads import BRepAlgoAPI_Common,FACE,TopAbs_SOLID,TopExp_Explorer,TopoDS,metrics,placed,read_servo,rz
from check_stroke import FLIP,bounds


def analyze(rotor,cap,output):
    hook=read_servo(rotor)[0]
    plate=read_servo(cap)[0]
    with output.open("w",newline="") as stream:
        writer=csv.writer(stream)
        writer.writerow("offset_sign turn_deg lift_mm gap_mm volume_mm3 vertex_rmin_mm vertex_rmax_mm vertex_clock_min_deg vertex_clock_max_deg min_z_mm max_z_mm".split())
        for sign in (1,-1,0):
            peer=rz(60+sign*.16)@FLIP
            for turn,lift,gap in ((0.,.50,.15),(0.,.70,0.),(12.,.70,0.),(26.,.70,0.),(26.,.83,.130)):
                offset=sign*np.array([.057,.029,0.])+np.array([0.,0.,lift-2*FACE-gap])
                active=placed(hook,peer.T@rz(turn),peer.T@offset)
                common=BRepAlgoAPI_Common(active,plate)
                if not common.IsDone():
                    raise ValueError("Receiver intersection failed")
                solids=TopExp_Explorer(common.Shape(),TopAbs_SOLID)
                while solids.More():
                    solid=solids.Current()
                    volume,_=metrics(solid)
                    vertices=TopExp_Explorer(solid,TopAbs_VERTEX)
                    r=[];a=[]
                    while vertices.More():
                        p=BRep_Tool.Pnt_s(TopoDS.Vertex_s(vertices.Current()))
                        r.append(math.hypot(p.X(),p.Y()))
                        a.append((math.degrees(math.atan2(p.Y(),p.X()))+10)%120-10)
                        vertices.Next()
                    lo,hi=bounds(solid)[:,2]
                    writer.writerow([sign,turn,lift,gap,volume,min(r),max(r),min(a),max(a),lo,hi])
                    solids.Next()
                stream.flush()


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("rotor","cap","output"):
        p.add_argument(name,type=Path)
    args=p.parse_args()
    analyze(args.rotor,args.cap,args.output)
