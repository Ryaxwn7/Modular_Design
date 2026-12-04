"""Locate premature contact between the extended rotor and the opposed receiver in its own frame."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from build_heads import BRepAlgoAPI_Common,FACE,TopAbs_SOLID,TopExp_Explorer,metrics,placed,read_servo,rz
from check_stroke import FLIP


def run(rotor_file,cap_file,output,sign):
    rotor=read_servo(rotor_file)[0];cap=read_servo(cap_file)[0]
    rotor=placed(rotor,rz(26.),np.array([sign*.025,sign*.014,.83]))
    orient=rz(60.+sign*.16)@FLIP
    records=[]
    for gap in (.130,.145):
        origin=np.array([-sign*.032,-sign*.015,2*FACE+gap])
        moving=placed(rotor,orient.T,-orient.T@origin)
        op=BRepAlgoAPI_Common(moving,cap)
        if not op.IsDone():
            raise ValueError("Opposed hook intersection failed")
        solids=TopExp_Explorer(op.Shape(),TopAbs_SOLID)
        hits=[]
        while solids.More():
            volume,c=metrics(solids.Current());solids.Next()
            if volume>1e-10:
                hits.append(dict(volume_mm3=volume,xyz_mm=c.tolist(),radius_mm=math.hypot(*c[:2]),
                    site_local_angle_deg=math.degrees(math.atan2(c[1],c[0]))%120.))
        records.append(dict(face_gap_mm=gap,positive_solids=hits,total_intersection_mm3=sum(h["volume_mm3"] for h in hits)))
    output.parent.mkdir(exist_ok=True,parents=True)
    output.write_text(json.dumps(dict(records=records,roll_deg=sign*.16,journal_xy_mm=[sign*.025,sign*.014],
        offset_xy_mm=[-sign*.032,-sign*.015],lift_mm=.83,rotor_turn_deg=26.,
        inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (rotor_file,cap_file,Path(__file__))}),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("rotor","cap","output"):
        p.add_argument(name,type=Path)
    p.add_argument("--sign",type=int,choices=(-1,0,1),default=1)
    a=p.parse_args();run(a.rotor,a.cap,a.output,a.sign)
