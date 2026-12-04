"""Refine small clearances using the Pitch axis invariant and a fine continuous-Yaw bound."""
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
from native_study import Scene, gap, move, table
from layout import FRAMES, HERE, OPTIONS, ry, rz


def pitch(scene):
    s=scene
    leaves=[(n,k,(xyz-s.pivot)@s.F) for n,k,xyz,*_ in s.leaves]
    fixed={n:xyz for n,k,xyz in leaves if n.startswith("CC_"+s.variant+"_carrier-")}
    moved={n:xyz for n,k,xyz in leaves if n.startswith("CC_Distal-") and k not in ("CC_Pitch_horn_adapter","CC_Pitch_axle")}
    groups=defaultdict(list)
    plane_gap=1e9
    for name,v in moved.items():
        check=[]
        for n,u in fixed.items():
            axial=max(u[:,1].min()-v[:,1].max(),v[:,1].min()-u[:,1].max())
            if axial>=.249999:plane_gap=min(plane_gap,axial)
            else:check.append(n)
        if check:groups[tuple(check)].append(name)
    results=[[s.variant,"axially_separated_parts",0,0,plane_gap,plane_gap-.2]]
    for idx,(peers,parts) in enumerate(groups.items()):
        a=s.object(lambda n,k:n in parts,True);b=s.object(lambda n,k:n in peers,True)
        radius=max(np.hypot(moved[n][:,0],moved[n][:,2]).max() for n in parts)
        worst=(1e6,0)
        for p in np.arange(-104,104.001,.25):
            move(a,ry(p),[0,0,0]);worst=min(worst,(gap(a,b),p))
        results.append([s.variant,"pitch_group_"+str(idx+1),0,worst[1],worst[0],
                        worst[0]-2*radius*np.sin(np.deg2rad(.125)/2)-.2])
    return results


def yaw(s):
    result=[]
    for i,F in enumerate(FRAMES):
        own_prefix=f"CC_{s.variant}_fixed-{i+1}/"
        carrier=f"CC_{s.variant}_carrier-"
        fixed=lambda n,k:not n.startswith((carrier,"CC_Distal-"))
        axial={"CC_Spindle_A","CC_Spindle_B","CC_Shaft_collar_9p55","CC_A_horn_adapter","CC_Yaw_hub"}
        pivot=F[:,2]*(sum(OPTIONS[s.variant])+17)
        for inside in (True,False):
            select=lambda n,k:n.startswith(carrier) and (not inside or k not in axial)
            a=s.object(select,True)
            b=s.object(lambda n,k:fixed(n,k) and n.startswith(own_prefix)==inside)
            cloud=np.vstack([(xyz-s.pivot)@s.F for n,k,xyz,*_ in s.leaves if select(n,k)])
            radius=np.hypot(cloud[:,0],cloud[:,1]).max()
            worst=(1e6,0)
            for deg in range(360):
                move(a,F@rz(deg),pivot);worst=min(worst,(gap(a,b),deg))
            result.append([s.variant,"yaw_own" if inside else "yaw_other",i+1,worst[1],worst[0],
                           worst[0]-2*radius*np.sin(np.deg2rad(.5)/2)-.2])
    return result


if __name__=="__main__":
    results=[]
    for v in OPTIONS:
        s=Scene(Path(sys.argv[1]),v);results+=pitch(s)+yaw(s)
        table(HERE/"working_clearance.csv","option pair leg angle_deg sampled_or_axial_mm size_and_interpolation_bound_mm".split(),results)
