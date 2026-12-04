"""Locate own cam intersections in the reference frame of the machined moving jaw."""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.TopAbs import TopAbs_VERTEX
from build_heads import BRepAlgoAPI_Common,TopAbs_SOLID,TopExp_Explorer,TopoDS,metrics,placed,read_servo,rz
from check_stroke import bounds,stroke_states


def run(rotor,cam,output):
    jaw=read_servo(rotor)[0]
    ring=read_servo(cam)[0]
    with output.open("w",newline="") as stream:
        w=csv.writer(stream)
        w.writerow("drive_deg lift_mm turn_deg volume_mm3 rmin_mm rmax_mm amin_deg amax_deg zmin_mm zmax_mm".split())
        for drive,lift,turn,_ in stroke_states(sorted(set(range(-45,57,3))|{0,30,56})):
            relative=placed(ring,rz(drive-turn),np.array([0.,0.,-lift]))
            common=BRepAlgoAPI_Common(jaw,relative)
            if not common.IsDone():
                raise ValueError("Own cam intersection failed")
            it=TopExp_Explorer(common.Shape(),TopAbs_SOLID)
            while it.More():
                solid=it.Current()
                it.Next()
                volume=metrics(solid)[0]
                if volume<1e-7:
                    continue
                vertices=TopExp_Explorer(solid,TopAbs_VERTEX)
                r=[];a=[]
                while vertices.More():
                    p=BRep_Tool.Pnt_s(TopoDS.Vertex_s(vertices.Current()))
                    r.append(math.hypot(p.X(),p.Y()))
                    a.append((math.degrees(math.atan2(p.Y(),p.X()))+60.)%120.-60.)
                    vertices.Next()
                lo,hi=bounds(solid)[:,2]
                w.writerow([drive,lift,turn,volume,min(r),max(r),min(a),max(a),lo,hi])
            stream.flush()


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for k in ("rotor","cam","output"):
        p.add_argument(k,type=Path)
    a=p.parse_args()
    run(a.rotor,a.cam,a.output)
