"""Reproduce final outer-shoulder proof and measured-load release contact tables."""
import csv
import json
import math
from pathlib import Path
from back_body_fem import HERE
from rotor_contact import main as solve_case

ROTOR=HERE/"Qualification/Rotor"
COUNTERFACE=HERE/"Qualification/Receiver"
ROTOR_PART=ROTOR/"roundworst26_lift_rotor.step"
CAP=COUNTERFACE/"centerworst26_receiver_plate.step"
BACK=COUNTERFACE/"centerworst26_back_body.step"
HUB_GAP=.044
PATCH_RADIUS=5.710
PATCH_WIDTH=.055
PATCH_LENGTH=1.76
BEARING_MESH=0.
PREFIX=""


def report(name):
    return HERE/(PREFIX+name+".csv")


def run(name,angle,h,load,upper_gap,rear_gap,foundation=40000,extra=()):
    path=ROTOR/(PREFIX+name+".csv")
    argv=["--step",str(ROTOR_PART),
          "--cap",str(CAP),
          "--back",str(BACK),"--output",str(path),
          "--mesh",str(h),"--load",str(load),"--position",str(angle),"--radial-start",str(PATCH_RADIUS),
          "--bearing-width",str(PATCH_WIDTH),"--bearing-length",str(PATCH_LENGTH),"--refine-bearing",str(BEARING_MESH),
          "--patch-angle","3.5","--upper-gap-shift",str(upper_gap),
          "--rear-gap-shift",str(rear_gap),"--foundation",str(foundation),"--hub-gap",str(HUB_GAP),*extra]
    solve_case(argv)
    with path.open() as f:return next(csv.DictReader(f))


def write(path,rows):
    temporary=path.with_suffix(".csv.pending")
    with temporary.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in rows for k in row)));w.writeheader();w.writerows(rows)
    temporary.replace(path)


if __name__=="__main__":
    import argparse
    p=argparse.ArgumentParser();p.add_argument("--sensitivity",action="store_true")
    p.add_argument("--gap-corners",action="store_true");p.add_argument("--combined",action="store_true")
    p.add_argument("--local",action="store_true");p.add_argument("--differential",action="store_true")
    p.add_argument("--release-series",action="store_true")
    p.add_argument("--candidate",type=Path);p.add_argument("--prefix",default="")
    p.add_argument("--model",type=Path,default=HERE/"qualification_model.json");a=p.parse_args()
    if a.model:
        spec=json.loads(a.model.read_text());ROTOR_PART=HERE/spec["rotor"];CAP=HERE/spec["cap"]
        BACK=HERE/spec["back"];HUB_GAP=spec["hub_gap_mm"]
        PATCH_RADIUS=spec.get("patch_radius_mm",PATCH_RADIUS);PATCH_WIDTH=spec.get("patch_width_mm",PATCH_WIDTH)
        PATCH_LENGTH=spec.get("patch_length_mm",PATCH_LENGTH);BEARING_MESH=spec.get("bearing_mesh_mm",BEARING_MESH)
    if a.candidate:ROTOR_PART=a.candidate.resolve()
    PREFIX=a.prefix
    if a.combined:
        rows=[]
        for angle in (0,120,240):
            # The octagon is circumscribed about the maximum 5.362 N in-plane vector.
            # Run axes and diagonals with the 64 N outer-shoulder pressure still applied.
            rows.append(run(f"combined_{angle}_reference",angle,.18,64.,.010,.005,extra=("--dogs",)))
            radius=5.37/math.cos(math.pi/8)
            for az in range(0,360,45):
                qx=radius*math.cos(math.radians(az));qy=radius*math.sin(math.radians(az))
                rows.append(run(f"combined_{angle}_{az}",angle,.18,64.,.010,.005,
                                extra=("--dogs",f"--shear-x={qx}",f"--shear-y={qy}")))
                write(report("rotor_combined"),rows)
    elif a.local:
        rows=[]
        for h in (.10,.075,.055):
            rows.append(run(f"local_{h:g}",240,.18,64.,.010,.005,extra=("--refine-root",str(h))))
            write(report("rotor_root_refinement"),rows)
    elif a.release_series:
        rows=[]
        for load in (.10,.20):
            for angle in (0,120,240):
                for front in (-1,1):
                    for rear in (-1,1):
                        rows.append(run(f"release_residual_uniform_{angle}_{front}_{rear}_{load:g}",angle,.18,load,
                                    front*.010,rear*.005))
                for sign in (-1,1):
                    rows.append(run(f"release_residual_{angle}_{sign}_{load:g}",angle,.18,load,
                                sign*.010,-sign*.005,extra=("--differential",)))
                    write(report("rotor_release_residual"),rows)
    elif a.differential:
        rows=[]
        for angle in (0,120,240):
            for sign in (-1,1):
                for load in (64.,.4):
                    rows.append(run(f"differential_{angle}_{sign}_{load:g}",angle,.18,load,
                                sign*.010,-sign*.005,extra=("--differential",)))
                    write(report("rotor_differential"),rows)
    elif a.sensitivity:
        results=[]
        for label,h,k in (("coarse",.23,40000),("fine",.14,40000),("soft",.18,20000),("stiff",.18,80000)):
            results.append(run("sensitivity_"+label,0,h,64.,.010,.005,k))
        write(report("rotor_sensitivity"),results)
    elif a.gap_corners:
        with report("rotor_release").open() as f:release=list(csv.DictReader(f))
        release=[r for r in release if float(r["upper_gap_shift_mm"])*float(r["rear_gap_shift_mm"])>=0.]
        with report("rotor_proof").open() as f:proof=list(csv.DictReader(f))
        proof=[r for r in proof if float(r["upper_gap_shift_mm"])>0 and float(r["rear_gap_shift_mm"])>0]
        for angle in (0,120,240):
            for label,ug,rg in (("early_rear",.010,-.005),("late_rear",-.010,.005),("min",-.010,-.005)):
                proof.append(run(f"round_proof_{label}_{angle}",angle,.18,64.,ug,rg))
                if label!="min":release.append(run(f"round_release_{label}_{angle}",angle,.18,.4,ug,rg))
        write(report("rotor_release"),release);write(report("rotor_proof"),proof)
    else:
        proof=[];release=[]
        for angle in (0,120,240):
            proof.append(run(f"round_proof_{angle}",angle,.18,64.,.010,.005))
            for label,ug,rg in (("max",.010,.005),("min",-.010,-.005)):
                release.append(run(f"round_release_{label}_{angle}",angle,.18,.40,ug,rg))
        write(report("rotor_proof"),proof)
        write(report("rotor_release"),release)
