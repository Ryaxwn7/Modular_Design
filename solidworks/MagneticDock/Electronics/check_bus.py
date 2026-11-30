"""Check the moving 3-net loom against the solid four-leg robot along all 17 paths."""
import argparse
import csv
import hashlib
from functools import lru_cache
from itertools import product
import json
import os
from pathlib import Path
import sys
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from pitch_bus import HERE, flex
from build_heads import FACE, placed, read_servo, WORK
from check_stroke import bounds, interference, load as load_heads, active, input_fingerprint
sys.path.insert(0,str(WORK/"solidworks/FourLeg/Verification"))
from verify_fold_ports import inspect_sources, frame_at, forward, RobotModel, RUN


def corners(shape):
    return np.array(list(product(*bounds(shape).T)))


@lru_cache(None)
def moving_bus(angle):
    s=flex(angle)
    return s,corners(s)


def axis_y(angle):
    ang=np.deg2rad(angle);c=np.cos(ang);s=np.sin(ang)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])


def check_terminations(sources, bus, heads, model, zero):
    rows=[]
    def measure(n,angle,a,b,sa,sb):
        gap=BRepExtrema_DistShapeShape(sa,sb)
        if not gap.IsDone():
            raise RuntimeError((a,b))
        rows.append((n,angle,a,b,gap.Value()))
    pcb,motor,tail=[placed(heads[n][0],np.eye(3),np.array([0.,0.,FACE])) for n in
                    ("controller_substrate","motor_0308_03B_envelope","controller_motor_flex")]
    fixed=bus["pitch_bus_fixed_tail"][0]
    moving=bus["pitch_bus_moving_tail"][0]
    for n,name,_,s,_ in sources:
        if name=="pigtail_envelope":
            home=frame_at(zero,model.active[2*n-1].child)
            local=placed(s,home.rotation.T,-1000*home.rotation.T@home.position)
            measure(n,0,"R15_pigtail","fixed_tail",local,fixed)
    if len(rows)!=4:
        raise ValueError("Four separate R15 taps are required")
    measure("all",0,"moving_tail","controller_board",moving,pcb)
    measure("all",0,"controller_board","motor_flex",pcb,tail)
    measure("all",0,"motor_flex","motor_rear_face",tail,motor)
    for angle in (-120,-60,0,60,120):
        ribbon,_=moving_bus(angle)
        measure("all",angle,"fixed_tail","rolling_flex",fixed,ribbon)
        measure("all",angle,"rolling_flex","moving_tail",ribbon,placed(moving,axis_y(angle),np.zeros(3)))
    return rows


def analyze(native, home_only):
    labels,body,box,source=inspect_sources(native)
    model=RobotModel((RUN/"generate/robot.urdf").read_bytes())
    stages=json.loads((RUN/"r19_assembly_motion/r19_half_mm_strokes.json").read_text())["stages"]
    assert len(stages)==17
    zero=forward(model,np.zeros(8))
    sources=[]
    tube=read_servo(HERE.parent/"Geometry/ModifiedTube/lower_tube.step")[0]
    for row,s,b in zip(labels,body,box):
        if row["part"] in ("datum_foot",):continue
        if row["part"]=="lower_tube":
            pose=frame_at(zero,row["frame"]);s=placed(tube,pose.rotation,1000*pose.position);b=corners(s)
        sources.append((int(row["leg"]),row["part"],row["frame"],s,b))
    heads={n:(s,g,b) for n,(s,g,b) in load_heads().items() if active(g,0.)}
    bus={};bus_hash={}
    with (HERE/"pitch_bus.csv").open() as f:
        for row in csv.DictReader(f):
            if row["group"] not in ("bus_pitch","bus_yaw"):continue
            n=row["part"];path=HERE/"BusParts"/(n+".step")
            bus_hash[n]=hashlib.sha256(path.read_bytes()).hexdigest()
            s=read_servo(path)[0]
            bus[n]=(s,row["group"],corners(s))
    head_hash=input_fingerprint()
    terminations=check_terminations(sources,bus,heads,model,zero)
    with (HERE/"termination_gaps.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow("leg pitch_deg part_a part_b solid_separation_mm".split())
        w.writerows(terminations)
    if max(row[-1] for row in terminations)>.002:
        raise ValueError(f"Disconnected wiring envelope: {max(terminations,key=lambda r:r[-1])}")
    inputs={r["part"]:r["motion_group"] for r in csv.DictReader((WORK/"solidworks/R23/Motion/component_frames.csv").open(encoding="utf-8-sig"))}
    cache={};memo={};events=[];summary=[]
    for st in stages:
        for frac in (0.,.5,1.):
            q=(1-frac)*np.array(st["from_deg"])+frac*np.array(st["to_deg"])
            if tuple(q) not in memo:
                moved=forward(model,np.deg2rad(q))
                items=[]
                def append(n,label,tag,sh,b,r,t,is_bus):
                    pts=b@r.T+t
                    items.append((n,label,tag,sh,r,t,pts.min(0),pts.max(0),is_bus))
                rigid={}
                for frame in set(r[2] for r in sources):
                    a=frame_at(zero,frame);m=frame_at(moved,frame)
                    r=m.rotation@a.rotation.T
                    rigid[frame]=(r,1000*(m.position-r@a.position))
                for n,label,frame,sh,b in sources:
                    r,t=rigid[frame]
                    kind=inputs.get(label)
                    if n and kind in ("PitchInput","YawInput"):
                        y,p=q[2*n-2:2*n]
                        a=frame_at(zero,model.active[2*n-1].name)
                        if kind=="PitchInput":
                            spin=axis_y(-p)
                            origin=[0,0,9];az=y
                        else:
                            ca=np.deg2rad([0,-60,60,60][n-1])
                            origin=[8.4*np.cos(ca)-14.549226783579*np.sin(ca),8.4*np.sin(ca)+14.549226783579*np.cos(ca),0]
                            spin=np.eye(3);az=-5*y
                        from build_heads import rz
                        r=a.rotation@rz(az)@spin@a.rotation.T;o=a.position*1000+a.rotation@origin;t=o-r@o
                    append(n,label,(n,label),sh,b,r,t,False)
                first=len(items)
                for n in range(1,5):
                    p=float(q[2*n-1]);m=frame_at(moved,model.active[2*n-1].child)
                    r=m.rotation;t=m.position*1000;ry=r@axis_y(-p)
                    for label,(sh,g,b) in heads.items():
                        append(n,label,label,sh,b,r,t+r@[0,0,FACE],False)
                    for label,(sh,g,b) in bus.items():
                        append(n,label,label,sh,b,r if g=="bus_pitch" else ry,t,True)
                    sh,b=moving_bus(p)
                    append(n,"pitch_bus_flex",("ribbon",p),sh,b,ry,t,True)
                lo=np.array([a[6] for a in items]);hi=np.array([a[7] for a in items])
                hit=[]
                for i in range(first,len(items)):
                    n,pa,ta,sa,ra,oa,_,__,flag=items[i]
                    if not flag: continue
                    lower=np.linalg.norm(np.maximum(0,np.maximum(lo[i]-hi,lo-hi[i])),axis=1)
                    for j in np.flatnonzero(lower<.100001):
                        m,pb,tb,sb,rb,ob,_,__,other_bus=items[j]
                        if j==i or (other_bus and j>i):continue
                        rot=ra.T@rb;ofs=ra.T@(ob-oa)
                        key=(ta,tb,tuple(np.round(np.r_[rot.ravel(),ofs],6)))
                        if key not in cache:
                            b2=placed(sb,rot,ofs);dist=BRepExtrema_DistShapeShape(sa,b2)
                            if not dist.IsDone():raise ValueError(key)
                            dist=dist.Value()
                            cache[key]=dist,interference(sa,b2) if dist<1e-6 else 0.
                        gap,v=cache[key]
                        if v>1e-6:hit.append((n,pa,m,pb,v))
                memo[tuple(q)]=hit
                print("angles",q,"events",sorted(set((e[1],e[3]) for e in hit)),flush=True)
            hits=memo[tuple(q)]
            events.extend([[st["stage"],frac,*h] for h in hits])
            summary.append([st["stage"],frac,*q,len(hits)])
            if home_only:break
        if home_only:break
    if input_fingerprint()!=head_hash:raise RuntimeError("Head geometry changed during the bus sweep")
    if any(hashlib.sha256((HERE/"BusParts"/(n+".step")).read_bytes()).hexdigest()!=val for n,val in bus_hash.items()):
        raise RuntimeError("Bus geometry changed during the sweep")
    for name,cols,rows in [("hits","stage fraction leg bus_part other_leg other_part positive_volume_mm3",events),
                            ("poses","stage fraction y1 p1 y2 p2 y3 p3 y4 p4 hits",summary)]:
        path=HERE/(("bus_home_" if home_only else "bus_paths_")+name+".csv")
        with path.open("w",newline="") as f:
            w=csv.writer(f);w.writerow(cols.split());w.writerows(rows)
    (HERE/("bus_home_inputs.json" if home_only else "bus_paths_inputs.json")).write_text(json.dumps({
        "baseline":source,"head_input_fingerprint_at_start":head_hash,"bus_parts":bus_hash,
        "ribbon_generator_sha256":hashlib.sha256((HERE/"pitch_bus.py").read_bytes()).hexdigest(),
        "samples":len(summary),"unique_joint_states":len(memo),"positive_intersections":len(events)
    },indent=2),encoding="utf8")


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--native",type=Path,default=Path(os.environ["TEMP"])/"fourleg_native_work/fourleg_neutral_verified.step")
    p.add_argument("--home",action="store_true")
    args=p.parse_args();analyze(args.native,args.home)
