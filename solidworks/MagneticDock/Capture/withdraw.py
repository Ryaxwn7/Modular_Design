"""Supported post-ejection withdrawal and a no-retract control, SI time, mm travel."""
import csv
import json
from pathlib import Path
import numpy as np
from scipy.integrate import solve_ivp
from magnets import wrench

HERE=Path(__file__).resolve().parent
GAP=.3335004599267865


def main():
    mass=json.loads((HERE.parent/"Loads/mass_and_inputs.json").read_text())["revised_mass_g"]/1000
    grid=np.linspace(0,3.02,149)
    force=np.array([-wrench(gap=x,diameter=2.10,height=1.10,remanence=1.42,recess=.25)[2] for x in grid])
    data=[]
    cases=[("force_controlled","",v) for v in (0.,2.5,2.85,3.20)]
    cases.extend(("weight_on_guided_slide",a,mass*9.80665*np.cos(np.deg2rad(a))) for a in (0.,15.,25.,30.))
    for mode,inclination,limit in cases:
        # Once the cam has established its terminal gap, deliberately remove
        # cam support at t=0 to test both successful and failed withdrawal.
        def derivative(t,q):
            x,v=q
            drive=min(limit,max(0.,2.*(3.-v)))
            net=drive-1.05*np.interp(x,grid,force)-.25-.025*v
            return [v,1000*net/mass]
        def closed(t,q):return q[0]
        def separated(t,q):return q[0]-3.
        closed.terminal=separated.terminal=True
        sol=solve_ivp(derivative,(0,3.),(GAP,0.),events=[closed,separated],max_step=.001,rtol=1e-7,atol=1e-9)
        state="withdrawn" if len(sol.t_events[1]) else ("recaptured" if len(sol.t_events[0]) else "held")
        data.append([limit,mass,1.05*np.interp(GAP,grid,force),state,sol.t[-1],sol.y[0,-1],sol.y[1,-1],mode,inclination])
    assert data[0][3]=="recaptured" and data[3][3]=="withdrawn" and data[4][3]=="withdrawn" and data[-1][3]=="recaptured"
    with (HERE/"withdrawal.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow("normal_drive_limit_N supported_mass_kg design_initial_pull_N outcome time_s end_gap_mm end_speed_mm_s withdrawal_source angle_from_vertical_deg".split());w.writerows(data)
    print(data)


if __name__=="__main__":main()
