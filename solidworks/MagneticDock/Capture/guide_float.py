"""Check independent tray eccentricity during pilot handoff and subsequent rotation."""

import argparse
import csv
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from math import ceil
from pathlib import Path

import numpy as np
from guide_insertion import R, ROOT, simulate, stiffness


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def test_case(task):
    clk,trial,mode,phase,eq,k,tip = task
    tray_limit,groove_limit,own_guide_limit = .02875,.010,.025
    result = []
    for deg in range(0,360,30):
        axis=np.array([np.cos(np.deg2rad(deg)),np.sin(np.deg2rad(deg))])
        tray=tray_limit*axis
        # A common translation gives all three pins room in both bores at
        # every slot orientation. Check both ends of its admissible range.
        for shift in (tray_limit-groove_limit, own_guide_limit):
            path=simulate(eq,float(phase),k,tip,tray,shift*axis)
            body=path[-1,2:4]
            clock=path[-1,4]/R
            rotated=np.array([[np.cos(clock),-np.sin(clock)],[np.sin(clock),np.cos(clock)]])@tray
            residual=float(np.linalg.norm(body+rotated))
            result.append(dict(clock_deg=clk,trial=trial,error_axis=mode,error_phase_deg=phase,
                tray_azimuth_deg=deg,tray_offset_mm=tray_limit,pin_shift_mm=shift,
                pin_clearance_in_min_own_guide_mm=own_guide_limit-shift,
                pin_clearance_in_min_tray_groove_mm=groove_limit-(tray_limit-shift),
                max_guide_force_N=max(path[:,-2]),max_elastic_overlap_mm=max(path[:,-1]),
                terminal_relative_offset_mm=residual,
                old_outer_neck_clearance_mm=.050-.020-residual,
                candidate_outer_neck_clearance_mm=.100-.020-residual))
    return result


def run(all_cases,workers,tip=None,output=None,handoff=None):
    accepted = [r for r in read(ROOT/"guide_insertion.csv") if float(r["magnet_position_mm"])==.010]
    # Replay the most displaced and most heavily loaded case at each mating clock,
    # and preserve every centered trajectory in the all-case clearance bound.
    cases = {}
    for clk in (60,180,300):
        candidates = [r for r in accepted if int(float(r["clock_deg"]))==clk]
        subset = candidates if all_cases else [max(candidates,key=s) for s in
            (lambda r:np.hypot(float(r["final_x_mm"]),float(r["final_y_mm"])),
             lambda r:float(r["max_axial_guide_demand_N"]))]
        for row in subset:
            cases[(clk,row["magnetic_trial"],row["dynamic_error_axis"],row["location_error_phase_deg"])] = row
    poles = {(int(float(r["clock_deg"])),r["trial"]):r for r in read(ROOT/"pole_tolerance.csv")
             if float(r["single_pattern_radial_error_mm"])==.010 and float(r["gap_mm"])==.01}
    if handoff and handoff.suffix.lower()==".json":
        summary=json.loads(handoff.read_bytes())
        if not summary["tested"] or summary["handoffs"]!=summary["tested"]:
            raise ValueError("Candidate handoff failed in the requested capture envelope")
        mismatch=summary["worst_mismatch_mm"]
    else:
        mismatch=max(float(r["pin_mismatch_mm"]) for r in read(handoff or ROOT/"capture_to_pilots.csv")
                     if r["status"]=="pilot_handoff")
    endpoint=ceil(1000*mismatch)/1000
    if tip is None:
        tip = float(next(r["nominal_margin"] for r in read(ROOT.parent/"Geometry/tolerance_stack.csv")
                         if r["feature"]=="Retracted head below face"))
    k = stiffness(.15)
    # The .005 mm alignment error is already included in the tray-to-cover limit.
    # Native travel of a pilot inside its own guide is .025 mm at minimum size.
    tasks = []
    for (clk,trial,mode,phase), r in cases.items():
        raw = poles[clk,trial]
        eq=np.array([float(raw["equilibrium_x_mm"]),float(raw["equilibrium_y_mm"]),
                     R*np.deg2rad(float(raw["equilibrium_roll_deg"]))])
        eq[{"x":0,"y":1,"roll":2}[mode[:-1]]] += endpoint*(1 if mode[-1]=="+" else -1)
        tasks.append((clk,trial,mode,phase,eq,k,tip))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        result=[row for block in pool.map(test_case,tasks,chunksize=4) for row in block]
    table=output or ROOT/"guide_float.csv"
    with table.open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=result[0]);writer.writeheader();writer.writerows(result)
    if output:
        sources=[ROOT/n for n in ("guide_insertion.csv","pole_tolerance.csv","guide_insertion.py","magnets.py")]
        sources.extend((handoff or ROOT/"capture_to_pilots.csv",Path(__file__)))
        table.with_suffix(".json").write_text(json.dumps(dict(trajectories=len(result),all_cases=all_cases,
            tip_recess_mm=tip,initial_mismatch_bound_mm=mismatch,
            sources={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}),indent=2))
    all_centered=max(np.hypot(float(r["final_x_mm"]),float(r["final_y_mm"])) for r in accepted)
    print(len(result),"trajectories, max guide force",max(r["max_guide_force_N"] for r in result),
          "min candidate clearance",min(r["candidate_outer_neck_clearance_mm"] for r in result),
          "old min",min(r["old_outer_neck_clearance_mm"] for r in result),
          "bound on unchanged centered trajectories with any added shift",.100-.020-all_centered-.02875)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all-cases",action="store_true")
    parser.add_argument("--workers",type=int,default=2)
    parser.add_argument("--tip-recess",type=float,help="Signed distance below the mating face, mm")
    parser.add_argument("--output",type=Path)
    parser.add_argument("--handoff",type=Path)
    args=parser.parse_args()
    run(args.all_cases,args.workers,args.tip_recess,args.output,args.handoff)
