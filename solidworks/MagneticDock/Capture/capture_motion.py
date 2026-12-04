"""Force-driven, low-speed capture with a compliant tangential support and controlled normal tilt."""
import csv
from dataclasses import dataclass, asdict
from itertools import product
import math
from pathlib import Path

import numpy as np
from magnets import wrench

ROOT=Path(__file__).resolve().parent
DT=.0125
FIELDS={
    "weak": (dict(diameter=1.90,height=.90,remanence=1.37,recess=.35,order=4),.95),
    "strong": (dict(diameter=2.10,height=1.10,remanence=1.42,recess=.25,order=4),1.05),
}


def damped(force, resistance, damping, vmax):
    length=np.linalg.norm(force)
    return np.zeros_like(force) if length<=resistance else force/length*min(vmax,(length-resistance)/damping)


@dataclass
class Trial:
    gap_mm:float
    lateral_mm:float
    tilt_deg:float
    roll_deg:float
    azimuth_deg:float


def run(trial, *, guided=True, dt=DT, trace=False, handoff_gap=0., magnetic_case="weak", gains=None,
        stowed_projection_mm=0., tip_enclosure=None):
    angle=np.deg2rad(trial.azimuth_deg)
    xy=trial.lateral_mm*np.array([np.cos(angle),np.sin(angle)])
    axis=np.array([-np.sin(angle),np.cos(angle)])
    tiltvec=np.deg2rad(trial.tilt_deg)*axis
    roll=np.deg2rad(trial.roll_deg)
    gap=trial.gap_mm
    peak_servo=0.
    min_clearance=float("inf")
    def free_gap():
        tilt=np.linalg.norm(tiltvec)
        if tip_enclosure is not None:
            from stowed_clearance import clearance
            return clearance(gap,np.linalg.norm(xy),tilt,roll,tip_enclosure)
        return gap-6.85*np.sin(tilt)-2*stowed_projection_mm
    stage='approach'
    output=[]
    field,scale=FIELDS[magnetic_case]
    align,axial,tilt_gain=(scale,scale,scale) if gains is None else gains
    gain=np.array([align,align,axial,tilt_gain,tilt_gain,align])
    for i in range(math.ceil(3/dt)):
        angle_deg=np.rad2deg(np.arctan2(-tiltvec[0],tiltvec[1]))
        tilt=np.linalg.norm(tiltvec)
        clearance=free_gap()
        min_clearance=min(min_clearance,clearance)
        if clearance < -1e-7:
            stage='premature_rim_contact'
            break
        w=gain*wrench(*xy,gap,np.rad2deg(tilt),np.rad2deg(roll),angle_deg,**field)
        if trace and i%4==0:
            output.append([i*dt,stage,*xy,gap,np.rad2deg(tilt),np.rad2deg(roll),*w])
        # Controlled tilt; x, y and relative roll are passively captured. Axial motion is
        # magnet driven against a 0.10 N opposing load, with a controllable standoff stop.
        control=np.clip(-90*tiltvec,-12,12) if guided else np.zeros(2)
        peak_servo=max(peak_servo,np.linalg.norm(control))
        xy+=dt*damped(w[:2],.002,.115,3.5)
        roll+=float(dt*damped(np.array([w[5]]),.002,1.35,.8)[0])
        tiltvec+=dt*damped(w[3:5]+control,.001,4.,.40)
        speed=min(3.,max(0.,(-w[2]-.10)/.18))
        if stage=='approach' and guided and gap<=.55:
            stage='register'
        if stage=='register' and (np.linalg.norm(xy)+5*abs(roll)<.018 and tilt<np.deg2rad(.04)):
            stage='seat'
        if stage=='approach' and guided:
            gap=max(min(trial.gap_mm,.55),gap-speed*dt)
        elif stage!='register':
            gap=max(handoff_gap,6.85*np.sin(np.linalg.norm(tiltvec)),gap-speed*dt)
        if gap<handoff_gap+.010:
            clearance=free_gap()
            min_clearance=min(min_clearance,clearance)
            if clearance < -1e-7:
                stage="premature_rim_contact"
                break
            # Worst projected pin mismatch before allocating manufacturing tolerance.
            mismatch=np.linalg.norm(xy)+2*5*np.sin(abs(roll)/2)+.9*np.sin(np.linalg.norm(tiltvec))
            stage=('pilot_handoff' if handoff_gap else 'registered') if mismatch<=.025 and np.linalg.norm(tiltvec)<np.deg2rad(.08) else 'misregistered_contact'
            break
        if speed==0 and stage=='approach' and i*dt>.30 and gap==trial.gap_mm:
            stage='no_pull_in'
            break
    result=dict(**asdict(trial),magnetic_case=magnetic_case,alignment_gain=align,axial_gain=axial,tilt_gain=tilt_gain,guided=guided,status=stage,time_s=i*dt,final_gap_mm=gap,
                pin_mismatch_mm=np.linalg.norm(xy)+2*5*np.sin(abs(roll)/2)+.9*np.sin(np.linalg.norm(tiltvec)),
                residual_tilt_deg=np.rad2deg(np.linalg.norm(tiltvec)),peak_tilt_control_Nmm=peak_servo)
    if stowed_projection_mm:
        result["minimum_approach_clearance_mm"]=min_clearance
    return result,output


def main():
    tests=[Trial(g,o,t,r,a) for g,o,t,r,a in product((.55,1.,1.5),(.15,.35),(-1.,1.),(-5.,5.),(0.,30.))]
    tests.extend([Trial(3,.35,1,5,0),Trial(1,0,0,60,0)])
    results=[run(t)[0] for t in tests]
    control,trace=run(Trial(1.5,.35,1.,5.,30.),trace=True)
    results.append(run(Trial(1.5,.35,1.,5.,30.),guided=False)[0])
    smaller,_=run(Trial(1.5,.35,1.,5.,30.),dt=DT/2)
    assert control['status']==smaller['status'] and abs(control['pin_mismatch_mm']-smaller['pin_mismatch_mm'])<.01
    with (ROOT/'capture_tests.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=results[0]);w.writeheader();w.writerows(results)
    with (ROOT/'capture_trace.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow('time_s phase x_mm y_mm gap_mm tilt_deg roll_deg Fx_N Fy_N Fz_N Mx_Nmm My_Nmm Mz_Nmm'.split());w.writerows(trace)
    from collections import Counter
    print(Counter(r['status'] for r in results),control)
    corners=list(product((.90,1.10),(.95,1.05),(.85,1.15)))
    handoff=[run(t,handoff_gap=.15,magnetic_case=case,gains=g)[0] for case in FIELDS for g in corners for t in tests]
    with (ROOT/'capture_to_pilots.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=handoff[0]);w.writeheader();w.writerows(handoff)
    print("0.15 mm pilot handoff",Counter(r['status'] for r in handoff),max(r['pin_mismatch_mm'] for r in handoff if r['status']=='pilot_handoff'))

if __name__=='__main__':main()
