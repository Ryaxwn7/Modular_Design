"""Measure the first own thrust stop and the opposing shoulder clearance at that actual lift."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from build_heads import FACE,placed,read_servo,rz
from check_stroke import FLIP,interference


def limit_contact(hit,lo,hi):
    # lo is on the clear side, hi on the penetrating side of the first stop.
    lower_volume,upper_volume=hit(lo),hit(hi)
    if lower_volume>1e-8 or upper_volume<=1e-8:
        raise ValueError(f"No physical first-contact interval between {lo} and {hi} mm: {lower_volume}, {upper_volume} mm3")
    while hi-lo>.00005:
        mid=(lo+hi)/2
        if hit(mid)>1e-8:
            hi=mid
        else:
            lo=mid
    return lo,hi


def run(rotor_file,cap_file,output,scenario,follow_takeup=False):
    rotor=placed(read_servo(rotor_file)[0],np.eye(3),np.array([0.,0.,-FACE]))
    cap=placed(read_servo(cap_file)[0],np.eye(3),np.array([0.,0.,-FACE]))
    roll=.16*scenario
    offset=np.array([-.032,-.015])*scenario
    journal=np.array([.025,.014])*scenario
    orient=rz(60+roll)@FLIP
    def active(lift,turn):
        return placed(rotor,rz(turn),np.r_[journal,lift])
    def peer(shape,gap):
        return placed(shape,orient,np.r_[offset,gap])
    output.parent.mkdir(exist_ok=True,parents=True)
    checks=[]
    def record(label,lift,turn,gap):
        a=active(lift,turn)
        row=[label,lift,turn,gap]+[interference(a,b) for b in (cap,peer(cap,gap),peer(rotor,gap))]
        checks.append(row)
        return max(row[4:])
    record("stowed",0.,0.,0.)
    record("guided",.50,0.,.15)
    for turn in (0.,3.,6.,9.,12.,15.,18.,21.,24.,26.):
        record("turn",.70,turn,0.)
    ok=max(max(row[4:]) for row in checks)<=1e-6
    report=dict(scenario=scenario,turn_clear=ok,rotor_sha256=hashlib.sha256(rotor_file.read_bytes()).hexdigest(),
                cap_sha256=hashlib.sha256(cap_file.read_bytes()).hexdigest())
    if ok:
        own=lambda lift:interference(active(lift,26.),cap)
        lo,hi=limit_contact(own,.70,.84)
        lift=lo-.00005
        mating=active(lift,26.)
        # For parts with limited reverse travel, approaching a fully raised
        # tray at zero face separation can hit the release flank first. Track
        # the working shoulder from the same free-takeup side tested on entry.
        interval=(.130+lift-.83,.220+lift-.83) if follow_takeup else (0.,.18)
        gap_lo,gap_hi=limit_contact(lambda d:interference(mating,peer(cap,d)),*interval)
        gap=gap_lo-.00005
        record("both_stops",lift,26.,gap)
        report.update(lift_mm=[lo,hi],free_travel_above_0p70_mm=lo-.70,
                      measured_face_separation_mm=gap,peer_bracket_mm=[gap_lo,gap_hi])
    with output.open("w",newline="") as f:
        w=csv.writer(f)
        w.writerow(["state","lift_mm","turn_deg","gap_mm","own_cap_mm3","peer_cap_mm3","peer_rotor_mm3"])
        w.writerows(checks)
    output.with_suffix(".json").write_text(json.dumps(report,indent=2))
    print(report,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for k in ("rotor","cap","output"):
        p.add_argument(k,type=Path)
    p.add_argument("--scenario",type=int,choices=(-1,0,1),default=0)
    a=p.parse_args()
    run(a.rotor,a.cap,a.output,a.scenario)
