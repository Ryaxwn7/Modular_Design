"""Check replacement head parts against the complete two-head baseline inventory."""
import argparse
import csv
import hashlib
import json
from itertools import combinations,product
from pathlib import Path

import numpy as np
import check_stroke as stroke
from build_heads import FACE, HERE, placed, read_servo, rz
from OCP.BRepExtrema import BRepExtrema_DistShapeShape


def first_contact(rotor,cap,roll=0.,offset=(0.,0.),journal=(0.,0.)):
    # Both bodies use the centered face datum. Increase face separation until
    # the active hooks touch the inside of the opposite receiver.
    turn=rz(26.)
    moving=placed(rotor,turn,np.array([*journal,.83]))
    peer=rz(60+roll)@stroke.FLIP
    lo,hi=.130,.220
    def target(gap):return placed(cap,peer,np.array([*offset,gap]))
    vlo=stroke.interference(moving,target(lo))
    vhi=stroke.interference(moving,target(hi))
    if vlo>1e-9 or vhi<1e-7:
        raise ValueError(f"First loaded shoulder contact is not bracketed: {lo:g} and {hi:g} mm face gaps give {vlo:.9g} and {vhi:.9g} mm3 intersections")
    while hi-lo>.00005:
        mid=(lo+hi)/2
        if stroke.interference(moving,target(mid))>1e-10:hi=mid
        else:lo=mid
    final=lo-.00005
    distance=BRepExtrema_DistShapeShape(moving,target(final))
    distance.Perform()
    if not distance.IsDone() or distance.Value()>.00025:
        raise ValueError("Could not confirm the near-touch shoulder separation")
    return dict(face_gap_mm=final,bracket_mm=[lo,hi],nearest_distance_mm=distance.Value())


def run(rotor,cap,back,output,drive,hardware,rim=None,sweep=False,thrust_proof=None):
    model=stroke.load()
    gear_ratios=(6.,-18.)
    replacements={"lift_rotor":rotor,"receiver_plate":cap}
    if back:
        replacements["back_body"]=back
    if hardware:
        for name in ["rim_laser_weld"]+["hub_plug_weld_"+str(i) for i in range(1,7)]:
            replacements[name]=next(hardware.glob("*_"+name+".step"))
        for i in range(1,4):
            name="outer_follower_"+str(i)
            replacements[name]=hardware/("journalpeg26_"+name+".step")
    if rim:
        if not back or not hardware:
            raise ValueError("A replacement rim requires the mating backing and complete hardware")
        replacements["rim_laser_weld"]=rim
    if drive:
        if (drive.parent/"gears.json").exists():
            kinematics=json.loads((drive.parent/"gears.json").read_bytes())
            gear_ratios=(kinematics["compound_per_cam"],kinematics["motor_pinion_per_cam"])
        drive_rows=list(csv.DictReader(drive.open(encoding="utf-8-sig")))
        names={r["part"] for r in drive_rows}
        for row in csv.DictReader((HERE.parent/"Drive/drive.csv").open()):
            if row["part"] not in names:del model[row["part"]]
        for row in drive_rows:
            name=row["part"]
            replacements[name]=drive.parent/"Parts"/(name+".step")
            model[name]=(None,row["group"],None)
    for name,source in replacements.items():
        local=placed(read_servo(source)[0],np.eye(3),np.array([0.,0.,-FACE]))
        model[name]=(local,model[name][1],np.array(list(product(*stroke.bounds(local).T))))
    outputs=[]
    cache={}
    baseline=stroke.input_fingerprint()
    output.mkdir(parents=True,exist_ok=True)
    if thrust_proof:
        thrust=json.loads(thrust_proof.read_bytes())
        if (thrust["scenario"]!=0 or not thrust["turn_clear"] or "lift_mm" not in thrust
                or thrust["rotor_sha256"]!=hashlib.sha256(rotor.read_bytes()).hexdigest()
                or thrust["cap_sha256"]!=hashlib.sha256(cap.read_bytes()).hexdigest()):
            raise ValueError("A nominal thrust stop measurement of this same assembly is required")
        if sweep:
            raise ValueError("The free-travel sweep needs a return stroke for this shorter stop")
        seating=dict(face_gap_mm=thrust["measured_face_separation_mm"],bracket_mm=thrust["peer_bracket_mm"],
                     lift_mm=thrust["lift_mm"][0]-.00005,
                     thrust_proof_sha256=hashlib.sha256(thrust_proof.read_bytes()).hexdigest())
    else:
        seating=first_contact(model["lift_rotor"][0],model["receiver_plate"][0])
    states=json.loads((HERE/"poses.json").read_bytes())
    if sweep:
        phases=[("guided",stroke.stroke_states([],guided=True)),
                ("cam",stroke.stroke_states(sorted(set(range(-45,57,3))|{30,56}))),
                ("loaded_release",stroke.stroke_states([],loaded=True,seated_gap=seating["face_gap_mm"]))]
        states=[dict(name=f"{phase}_{i}",active_drive_rot_deg=a,active_tray_dz_mm=l,
                     active_tray_rot_deg=t,face_gap_mm=g) for phase,poses in phases
                for i,(a,l,t,g) in enumerate(poses)]
    with (output/"full_head_contacts.csv").open("w",newline="") as file:
        contacts=csv.writer(file)
        contacts.writerow(["state","peer_clock_deg","first","other_side","second","intersection_mm3"])
        for state in states:
            angle=state["active_drive_rot_deg"];lift=state["active_tray_dz_mm"];turn=state["active_tray_rot_deg"]
            gap=state["face_gap_mm"]
            if state["name"]=="LoadedLocked":
                gap=seating["face_gap_mm"]
                lift=seating.get("lift_mm",lift)
            tests=0;hits=0
            for clock in (60,180,300):
                entities={}
                for side in (0,1):
                    orient=rz(clock)@stroke.FLIP
                    for name,(solid,group,corners) in model.items():
                        if not stroke.active(group,0 if side else angle):continue
                        R,t=stroke.transform(group,0,gear_ratios) if side else stroke.transform_state(group,angle,lift,turn,gear_ratios)
                        if side:
                            R=orient@R
                            t=orient@t+[0.,0.,gap]
                        pts=corners@R.T+t
                        entities[(side,name)]=(R,t,pts.min(axis=0),pts.max(axis=0))
                for (side,a),(other,b) in combinations(entities,2):
                    if a not in replacements and b not in replacements:continue
                    if side==other and (side or clock!=60):continue
                    R,t,lo,hi=entities[side,a]
                    S,u,low,high=entities[other,b]
                    if np.min(np.minimum(hi,high)-np.maximum(lo,low))<=1e-6:continue
                    A=R.T@S;v=R.T@(u-t)
                    key=(a,b,tuple(np.round(np.r_[A.ravel(),v],9)))
                    if key not in cache:
                        cache[key]=stroke.interference(model[a][0],placed(model[b][0],A,v))
                    tests+=1
                    if cache[key]>1e-6:
                        contacts.writerow([state["name"],clock,a,other,b,cache[key]])
                        hits+=1
            file.flush()
            outputs.append(dict(state=state["name"],candidate_pairs=tests,positive_intersections=hits,
                                drive_deg=angle,lift_mm=lift,turn_deg=turn,face_gap_mm=gap))
            print(state["name"],tests,hits,flush=True)
    if stroke.input_fingerprint()!=baseline:
        raise ValueError("Baseline geometry changed during the candidate check")
    (output/"full_head_check.json").write_text(json.dumps(dict(
        states=outputs,baseline_geometry=baseline,loaded_seating=seating,unique_intersections=len(cache),gear_ratios=gear_ratios,
        replacements={k:dict(source=v.name,sha256=hashlib.sha256(v.read_bytes()).hexdigest()) for k,v in replacements.items()},
        threshold_mm3=1e-6),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("rotor","cap","output"):
        p.add_argument("--"+name,type=Path,required=True)
    p.add_argument("--back",type=Path)
    p.add_argument("--drive",type=Path,help="Revised drive inventory CSV")
    p.add_argument("--hardware",type=Path,help="Directory containing matching welds and extended outer followers")
    p.add_argument("--rim",type=Path,help="Fusion-root solid for the replacement backing")
    p.add_argument("--sweep",action="store_true",help="Sample intermediate insertion, loaded take-up, release and ejection")
    p.add_argument("--thrust-proof",type=Path,help="Measured nominal first own thrust stop and matching opposing seat")
    a=p.parse_args()
    run(a.rotor,a.cap,a.back,a.output,a.drive,a.hardware,a.rim,a.sweep,a.thrust_proof)
