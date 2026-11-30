"""Quasistatic pilots and T-entrances during a supported one-sided insertion.

Coordinates are (x, y, R*clock), all in mm. The normal support holds .15 mm
until guides enter, so the magnetic face clamp does not impose dry face friction.
"""
import csv
import json
from itertools import product
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from magnets import wrench

ROOT=Path(__file__).resolve().parent
R=5.;MU=.25;KCONTACT=400.


def stiffness(gap):
    scaled=[]
    for dd in np.eye(3)*.015:
        args=dict(x=dd[0],y=dd[1],twist=np.rad2deg(dd[2]/R))
        f=wrench(gap=gap,diameter=2.10,height=1.10,remanence=1.42,recess=.25,**args)
        scaled.append(-np.r_[f[:2],f[5]/R]/.015)
    k=np.array(scaled).T
    return .5*(k+k.T)


def local(angle,r):
    n=np.array([np.cos(angle),np.sin(angle)])
    t=np.array([-n[1],n[0]])
    return r,n,t


def move_feature(q,feature,offset=(0.,0.)):
    r,n,t=feature
    s,c=np.sin(q[2]/R),np.cos(q[2]/R)
    point=r*n+offset
    rotated=np.array([c*point[0]-s*point[1],s*point[0]+c*point[1]])
    tangent=np.array([-rotated[1],rotated[0]])/R
    return q[:2]+rotated-r*n,np.column_stack([np.eye(2),tangent])


def pilot_allowance(pen):
    # Check all changes of slope of the overlapping tip and flared receiver.
    depths=np.clip([0,.16,pen-.182,pen],0,pen)
    receiver=.380+.1255*np.clip(1-depths/.16,0,1)
    pin=.170+.175*np.clip((pen-depths)/.182,0,1)
    return np.min(receiver-pin)-.005


def simulate(eq,error_phase,k,tip_recess, tray_offset=(0.,0.), pin_offset=(0.,0.)):
    edges=[local(a,5.) for a in np.deg2rad([0,120,240])]
    pilots=[local(a,4.28) for a in np.deg2rad([96,216,336])]
    dirs=np.deg2rad(error_phase+np.array([0.,117.,239.]))
    error=.010*np.c_[np.cos(dirs),np.sin(dirs)]
    rows=[];q=eq.copy()
    for lift,gap in [*( (s,.15) for s in np.linspace(0,.50,26)),*((.50,g) for g in np.linspace(.14,0,15)),
                     *((s,0.) for s in np.linspace(.51,.70,20))]:
        def evaluate(u,report=False):
            delta=u-eq;energy=.5*delta@k@delta;grad=k@delta;reactions=[]
            for i,(edge,pilot) in enumerate(zip(edges,pilots)):
                # Opposed location errors are allowed on different pilot and T features.
                _,n,t=edge
                e,d=move_feature(u,pilot,pin_offset);e+=error[i]
                pen=lift-.008-gap
                if pen>0:
                    pos=np.linalg.norm(e);over=max(0.,pos-pilot_allowance(pen))
                    normal=e/max(pos,1e-12)
                    energy+=.5*KCONTACT*over**2;grad+=KCONTACT*over*(d.T@normal)
                    reactions.append(KCONTACT*over)
                pen=lift-tip_recess-gap
                if pen>0:
                    extra=max(0.,.16-pen)
                    e,g=move_feature(u,edge,tray_offset);e-=error[i]
                    # Actual angular clearance is narrowest at the T head's inner edge.
                    for axis,clearance in ((n,.065-.010+extra),(t,4.225*.09/5-.010+extra)):
                        s=axis@e;over=max(0.,abs(s)-clearance)
                        energy+=.5*KCONTACT*over**2
                        grad+=KCONTACT*over*np.sign(s)*(g.T@axis)
                        reactions.append(KCONTACT*over)
            if report:return np.array(reactions)
            return energy,grad
        result=minimize(evaluate,q,jac=True,method="BFGS",options={"gtol":1e-7})
        if np.linalg.norm(result.jac)>3e-5:raise ValueError(result.message)
        q=result.x;forces=evaluate(q,True)
        lateral=forces.sum()+.115*.4+.002+(.002+1.35*.05)/4.28
        axial=lateral*(1+MU)/(1-MU)
        rows.append([lift,gap,*q,axial,max(forces,default=0.)/KCONTACT])
    return np.array(rows)


def main():
    k=stiffness(.15)
    assert np.linalg.eigvalsh(k).min()>0
    pose=next(p for p in json.loads((ROOT.parent/"Geometry/poses.json").read_text()) if p["name"]=="Locked")
    turn=pose["active_tray_rot_deg"]
    with (ROOT.parent/"Geometry/tolerance_stack.csv").open() as f:
        tip_recess=float(next(r for r in csv.DictReader(f) if r["feature"]=="Retracted head below face")["nominal_margin"])
    results=[]
    # The measured magnetic equilibrium residual is extended by the simulated
    # handoff error, applying its full value as a translation or clock error.
    with (ROOT/"capture_to_pilots.csv").open() as f:
        endpoint=max(float(r["pin_mismatch_mm"]) for r in csv.DictReader(f) if r["status"]=="pilot_handoff")
    endpoint=np.ceil(1000*endpoint)/1000
    with (ROOT/"pole_tolerance.csv").open() as f:
        inp=[r for r in csv.DictReader(f) if float(r["gap_mm"])==.01]
    for tol in (.010,.025,.130):
        rows=[r for r in inp if float(r["single_pattern_radial_error_mm"])==tol]
        sampled=rows if tol==.010 else sorted(rows,key=lambda v:-float(v["conservative_pin_error_mm"]))[:4]
        for r in sampled:
            base=np.array([float(r["equilibrium_x_mm"]),float(r["equilibrium_y_mm"]),R*np.deg2rad(float(r["equilibrium_roll_deg"]))])
            for mode,ph in product(("x+","x-","y+","y-","roll+","roll-"),(15,135,255)):
                error=np.eye(3)[{"x":0,"y":1,"roll":2}[mode[:-1]]]*(1 if mode[-1]=="+" else -1)
                eq=base+endpoint*error
                initial=np.linalg.norm(eq[:2])+abs(eq[2])+.010
                # If a T crown can land outside the flared mouth, the sidewall
                # energy model cannot be used to infer that it slides into the hole.
                accessible=initial<min(.065-.010+.16,.5055-.170-.005)
                path=simulate(eq,ph,k,tip_recess)
                # Check the stationary neck and the stationary dowels before turning.
                off=path[-1,2:5];neck=[]
                for phase in (0,120,240):
                    # Radial component of residual translation over the neck's
                    # circular traverse, including any internal cosine extremum.
                    az=np.rad2deg(np.arctan2(off[1],off[0]))
                    angles=[phase,phase+turn]+[az+k*180 for k in range(-3,4) if phase<az+k*180<phase+turn]
                    for ang in angles:
                        feature=local(np.deg2rad(ang),R);e,_=move_feature(off,feature)
                        neck.append(.050-.010-.010-abs(feature[1]@e))
                results.append([tol,r["trial"],r["clock_deg"],mode,ph,np.max(path[:,-2]),np.max(path[:,-1]),min(neck),*off,accessible])
    with (ROOT/"guide_insertion.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow("magnet_position_mm magnetic_trial clock_deg dynamic_error_axis location_error_phase_deg max_axial_guide_demand_N peak_elastic_overlap_mm neck_remaining_radial_margin_mm final_x_mm final_y_mm final_Rroll_mm entrance_geometrically_accessible".split())
        w.writerows(results)
    for tol in (.010,.025,.130):
        rows=[r for r in results if r[0]==tol]
        print(tol,"axial guide max",max(r[5] for r in rows),"overlap max",max(r[6] for r in rows),"neck minimum",min(r[7] for r in rows),"mouth blocked",sum(not r[-1] for r in rows))


if __name__=="__main__":main()
