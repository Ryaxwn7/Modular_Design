"""Bound the RT095 drive with simultaneous latch, collar and journal loads."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

from drive_torque import ROOT,output_torque,ramp
from journal_torque import solve


def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def run(study,gears=None,output=None):
    output=output or study
    guide_table=study/"guide_float.csv"
    guides=read(guide_table)
    guide=math.ceil(100*max(float(r["max_guide_force_N"]) for r in guides))/100
    force=210000*.50*.100**3/(4*2.35**3)*.100
    trace=ROOT/"drive_trace.csv"
    rows=[r for r in read(trace) if r["case"]=="adverse" and
          r["support_profile"]=="supported_and_seated" and float(r["residual_N"])==.035]
    capacity=output_torque(.35,.80)
    pitch_radius=5.4
    if gears:
        inputs=json.loads(gears.read_bytes())
        capacity*=abs(inputs["motor_pinion_per_cam"])/18
        pitch_radius=inputs["sector_pitch_radius_mm"]
    peaks=[]
    for offset in (0.,.5,1.,3.,6.,12.60):
        for motion in sorted({r["motion"] for r in rows}):
            values=[]
            for source in rows:
                if source["motion"]!=motion:continue
                r=dict(source,friction=.25)
                a=float(r["progress_deg"])
                # Charge guide friction even if the longer tip touches during
                # the first three degrees, while the detent is climbing.
                if motion in ("insert_turn","unturn_retract") and a<=30:
                    r["axial_follower_N"]=.15+guide
                    r["cam_Nmm"]=ramp(.15+guide,5.88,.70/math.radians(30),.25)
                # The leaf bears on the flat gear face between its two seats.
                r["detent_Nmm"]=max(float(r["detent_Nmm"]),.25*force*5.94)
                push=motion=="eject"
                result=solve(r,.18,.18,2.85 if push else 0.,.67 if push else 12.60,.18,force,offset,pitch_radius)
                values.append(dict(operation=motion,progress_deg=a,leaf_reaction_arm_mm=offset,
                    peak_leaf_force_N=force,guide_N=guide,available_Nmm=capacity,**result))
            peaks.append(max(values,key=lambda v:v["required_Nmm"]))
    output.mkdir(parents=True,exist_ok=True)
    with (output/"drive_torque_sensitivity.csv").open("w",newline="") as file:
        writer=csv.DictWriter(file,fieldnames=peaks[0])
        writer.writeheader();writer.writerows(peaks)
    sources=[guide_table,trace,ROOT/"journal_torque.py",ROOT/"drive_torque.py",Path(__file__)]
    if gears:sources.append(gears)
    (output/"drive_torque_inputs.json").write_text(json.dumps(dict(
        guide_trajectories=len(guides),leaf_nominal_mm=.095,leaf_upper_mm=.100,
        full_offset_mm=12.60,front_rear_collar_mu=.18,slide_mu=.25,
        sources={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}),indent=2))
    for row in peaks:
        if row["leaf_reaction_arm_mm"]==12.60:
            print(row["operation"],row["required_Nmm"],capacity)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("study",type=Path)
    p.add_argument("--gears",type=Path);p.add_argument("--output",type=Path)
    args=p.parse_args()
    run(args.study,args.gears,args.output)
