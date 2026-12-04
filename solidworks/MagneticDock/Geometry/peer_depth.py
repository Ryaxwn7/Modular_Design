"""Measure the extra stud travel available before meeting the opposite actuator."""
import argparse
import csv
import sys
from pathlib import Path
import numpy as np
from build_heads import FACE, block, read_servo, placed, rz, BRepAlgoAPI_Common
from check_stroke import FLIP, interference


def run(rotor,drive,output):
    tip=BRepAlgoAPI_Common(read_servo(rotor)[0],block(np.array([0.,0.,53.96]),np.array([7.,7.,1.]))).Shape()
    components={name:read_servo(drive/"Parts"/(name+".step"))[0]
                for name in ("follower_cam_ring","cam_rivet_1","cam_rivet_2","ejector_cam_and_sector")}
    rows=[]
    for turn,lift,gap in [(t,.7,0.) for t in (0.,6.,12.,18.,24.,26.)]+[(26.,.83,.155)]:
        for name,body in components.items():
            peer=placed(body,rz(60)@FLIP,np.array([0.,0.,2*FACE+gap]))
            def volume(advance):
                active=placed(tip,rz(turn),np.array([0.,0.,lift+advance]))
                return interference(active,peer)
            hi=.18
            low=0.
            end=volume(hi)
            if end>1e-7:
                if volume(0.)>1e-7:
                    hi=0.
                while hi-low>.001:
                    middle=(hi+low)/2
                    if volume(middle)>1e-7:hi=middle
                    else:low=middle
            else:
                low=hi
            rows.append(dict(part=name,turn_deg=turn,lift_mm=lift,face_gap_mm=gap,
                             sampled_clear_advance_mm=low,first_hit_upper_mm=hi if end>1e-7 else "",
                             volume_at_0p18_mm3=end))
        print(turn,lift,min(row["sampled_clear_advance_mm"] for row in rows[-len(components):]),flush=True)
    with output.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("rotor","drive","output"):
        p.add_argument("--"+name,type=Path,required=True)
    a=p.parse_args()
    run(a.rotor,a.drive,a.output)
