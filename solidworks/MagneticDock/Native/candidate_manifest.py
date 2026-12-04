"""Prepare SolidWorks component paths and coordinate transforms from the checked solids."""
import argparse
import csv
import hashlib
import json
import shutil
import sys
from pathlib import Path

import numpy as np

BASE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(BASE/"Geometry"))
import check_stroke as stroke


def write(path,rows):
    with path.open("w",encoding="utf-8",newline="") as stream:
        csv.writer(stream,delimiter="\t",lineterminator="\n").writerows(rows)


def main(study,drive,output,work,reuse=None):
    meta=json.loads((study/"Loads/cad_inputs.json").read_bytes())
    seating=json.loads((study/"SeatedPair/full_head_check.json").read_bytes())
    work.mkdir(exist_ok=True,parents=True)
    moves=json.loads((BASE/"Geometry/poses.json").read_bytes())
    if ([r["state"] for r in seating["states"]]!=[s["name"] for s in moves] or
        any(r["positive_intersections"] for r in seating["states"])):
        raise ValueError("Incomplete or intersecting docking configurations")
    if {n:v["sha256"] for n,v in meta.items()}!={n:v["sha256"] for n,v in seating["replacements"].items()}:
        raise ValueError("Seated-pair and mass studies use different components")
    for state in moves:
        if state["name"]=="LoadedLocked":
            state["face_gap_mm"]=seating["loaded_seating"]["face_gap_mm"]
            state["active_tray_dz_mm"]=seating["loaded_seating"].get("lift_mm",state["active_tray_dz_mm"])
    write(work/"states.tsv",[(s["name"],s["face_gap_mm"]) for s in moves])
    rows=[]
    poses=[]
    receipts=[]
    if reuse:
        donor=json.loads((reuse/"Loads/cad_inputs.json").read_bytes())
        donor_assembly=BASE/"Iterations"/reuse.parent.name
        with (donor_assembly/"native_assembly_check.csv").open() as f:
            checks=list(csv.DictReader(f))
        if (len(checks)!=11 or any(int(r["with_candidate"]) for r in checks)
                or {r["configuration"] for r in checks if r["assembly"]=="pair"}!={s["name"] for s in moves}
                or {r["configuration"] for r in checks if r["assembly"]=="four_leg"}!={"Neutral","Folded"}):
            raise ValueError("Native donor assembly has no complete interference audit")
    ratios=seating.get("gear_ratios",(6.,-18.))
    for manifest in [study/"Loads/candidate_geometry.csv",drive/"drive.csv"]:
        for r in csv.DictReader(manifest.open()):
            name,role=r["part"],r["group"]
            path=BASE/"Parts"/("MD_"+name+".SLDPRT")
            step=""
            if name in meta:
                src=BASE/meta[name]["path"]
                if hashlib.sha256(src.read_bytes()).hexdigest()!=meta[name]["sha256"]:
                    raise ValueError("Geometry changed: "+name)
                if name in ("lift_rotor","receiver_plate"):
                    label="Hook" if name=="lift_rotor" else "Receiver"
                    legacy="MD_Compact_"+label+"_Study.SLDPRT"
                    choices=[src.parent/(src.parent.name+"_"+label+".SLDPRT"),study.parent/legacy,src.parent/legacy]
                    adjustable=src.parent/(src.parent.name+"_"+label+"_Adjustable.SLDPRT")
                    proof=adjustable.with_suffix(".csv")
                    if adjustable.is_file() and proof.is_file():
                        with proof.open() as stream:
                            verified=list(csv.DictReader(stream))
                        if verified and verified[-1]["stage"]=="restore_save_and_reopen":
                            choices.insert(0,adjustable)
                    path=next((p for p in choices if p.is_file()),choices[-1])
                else:
                    base=BASE/("Drive" if manifest.name=="drive.csv" else "Geometry")/"Parts"/(name+".step")
                    if not base.exists() or base.read_bytes()!=src.read_bytes():
                        step=src
                        path=output/"Parts"/(output.name+"_"+name+".SLDPRT")
                        if reuse and donor.get(name,{}).get("sha256")==meta[name]["sha256"]:
                            source=donor_assembly/"Parts"/(reuse.parent.name+"_"+name+".SLDPRT")
                            if not source.exists() or not source.stat().st_size:
                                raise ValueError("Missing native donor component "+name)
                            checksum=hashlib.sha256(source.read_bytes()).hexdigest()
                            path.parent.mkdir(exist_ok=True,parents=True)
                            if not path.exists():shutil.copy2(source,path)
                            if hashlib.sha256(path.read_bytes()).hexdigest()!=checksum:
                                raise ValueError("Existing component differs from the checked native donor: "+name)
                            receipts.append([name,meta[name]["sha256"],source.relative_to(BASE),path.relative_to(output),checksum])
            if not step and not path.is_file():
                raise ValueError("Missing native source: "+str(path))
            rows.append([name,role,step,path,r["volume_mm3"]])
            for s in moves:
                angle=s["active_drive_rot_deg"]
                R,t=stroke.transform_state(role,angle,s["active_tray_dz_mm"],s["active_tray_rot_deg"],ratios)
                poses.append([s["name"],name,int(stroke.active(role,angle)),*R.T.flat,*(t/1000),1,0,0,0])
    write(work/"parts.tsv",rows)
    write(work/"poses.tsv",poses)
    if reuse:write(output/"native_reuse.tsv",[["part","source_step_sha256","donor","copy","native_sha256"],*receipts])


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for field in ("study","drive","output","work"):
        p.add_argument("--"+field,type=Path,required=True)
    p.add_argument("--reuse",type=Path,help="Copy geometrically unchanged components from an audited native candidate")
    args=p.parse_args()
    main(*(getattr(args,k).resolve() for k in ("study","drive","output","work")),reuse=args.reuse)
