"""Compare the stowed clearance bound with exact solid contact at two mating clocks."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
from stowed_clearance import clearance

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"Geometry"))
from build_heads import FACE, HERE, placed, read_servo, rz
from check_stroke import FLIP, interference


def run(study):
    entry=json.loads((study/"Loads/cad_inputs.json").read_bytes())["lift_rotor"]
    path=HERE.parent/entry["path"]
    if hashlib.sha256(path.read_bytes()).hexdigest()!=entry["sha256"]:
        raise ValueError("Stowed rotor changed")
    rotor=read_servo(path)[0]
    bounds=json.loads((study/"stowed_hook_enclosure.json").read_bytes())
    gap=.15
    results=[]
    for error in (0.,60.):
        bound=clearance(gap,0.,0.,math.radians(error),bounds)
        other=placed(rotor,rz(60.+error)@FLIP,np.array([0.,0.,2*FACE+gap]))
        overlap=interference(rotor,other)
        if error==0. and (bound<=0 or overlap>1.e-6):
            raise ValueError("Correct mating clock failed the positive control")
        if error==60. and (bound>=0 or overlap<1.e-6):
            raise ValueError("Opposing hooks failed the deliberate collision control")
        results.append([60.+error,error,gap,bound,overlap])
    with (study/"stowed_clock_controls.csv").open("w",newline="") as f:
        w=csv.writer(f)
        w.writerow("peer_clock_deg roll_error_deg face_gap_mm enclosure_clearance_mm rotor_intersection_mm3".split())
        w.writerows(results)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("study",type=Path)
    run(p.parse_args().study)
