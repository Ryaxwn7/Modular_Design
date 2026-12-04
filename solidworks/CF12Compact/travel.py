"""Sweep each articulated leg against all four native fixed shoulders, chassis and electronics."""
import argparse
from pathlib import Path

import numpy as np
from native_study import Scene, gap, move, table
from layout import FRAMES, HERE, ID, OPTIONS, rz, ry


def sweep(scene):
    v=scene.variant
    distal=lambda n,k:n.startswith("CC_Distal-")
    carrier=lambda n,k:n.startswith("CC_"+v+"_carrier-")
    fixed=lambda n,k:not (distal(n,k) or carrier(n,k))
    ground=scene.object(fixed)
    leg=scene.object(distal,True)
    moving=scene.object(carrier,True)
    axial={"CC_Spindle_A","CC_Spindle_B","CC_Shaft_collar_9p55","CC_A_horn_adapter","CC_Yaw_hub"}
    # Axisymmetric interfaces have invariant yaw geometry. Native checks cover their fits.
    carrier_offaxis=scene.object(lambda n,k:carrier(n,k) and k not in axial,True)
    vertices=np.vstack([x[2] for x in scene.leaves if distal(x[0],x[1])])
    radius=np.linalg.norm(vertices-scene.pivot,axis=1).max()
    rows=[]
    for i,F in enumerate(FRAMES):
        base=f"CC_{v}_fixed-{i+1}/"
        own=scene.object(lambda n,k:n.startswith(base))
        other=scene.object(lambda n,k:fixed(n,k) and not n.startswith(base))
        pivot=F[:,2]*(sum(OPTIONS[v])+17)
        yaw_worst=(1e6,0,"")
        tips={-1:(1e6,0,0),1:(1e6,0,0)}
        for y in range(0,360,5):
            R=F@rz(y)
            move(moving,R,pivot);move(carrier_offaxis,R,pivot)
            for obj,env,label in [(moving,other,"carrier_to_other"),(carrier_offaxis,own,"carrier_to_own")]:
                d=gap(obj,env)
                if d<yaw_worst[0]:yaw_worst=(d,y,label)
            for p in range(-104,105,4):
                move(leg,R@ry(p),pivot)
                d=gap(leg,ground)
                for sign in ([-1,1] if p==0 else [int(np.sign(p))]):
                    if d<tips[sign][0]:tips[sign]=(d,y,p)
        rows.append([v,i+1,yaw_worst[2],0,yaw_worst[1],0,yaw_worst[0],""])
        for sign,(d,y,p) in tips.items():
            # Worst point motion to nearest mesh sample, plus 0.10 mm outward allowance per part.
            # ±104° grid already encloses useful ±100°, braking and independent servo error.
            margin=2*radius*(np.sin(np.deg2rad(2.5)/2)+np.sin(np.deg2rad(2)/2))+.2
            rows.append([v,i+1,"distal_to_fixed",sign,y,p,d,d-margin])
    return rows


def battery(scene):
    pack=scene.object(lambda n,k:"CC_Battery_cassette-" in n)
    fixed=scene.object(lambda n,k:"CC_Battery_cassette-" not in n and "CC_End_cover-" not in n)
    worst=(1e6,0)
    for offset in np.arange(0,90.01,.5):
        move(pack,ID,[offset,0,0]);worst=min(worst,(gap(pack,fixed),offset))
    return [scene.variant,*worst,worst[0]-.25-.2]


def main(folder):
    motion=[];service=[]
    for v in OPTIONS:
        scene=Scene(folder,v)
        motion+=sweep(scene)
        service.append(battery(scene))
        table(HERE/"four_shoulder_sweep.csv","option leg pair direction yaw_deg pitch_deg mesh_gap_mm interpolation_and_size_bound_mm".split(),motion)
        table(HERE/"battery_pull.csv","option min_mesh_gap_mm translation_mm interpolation_and_size_bound_mm".split(),service)
        print(v,"done",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser();parser.add_argument("folder",type=Path)
    main(parser.parse_args().folder)
