"""Factored gravity loads at four native port frames and section checks for the retained foot."""
import csv
import itertools
import json
import sys

import numpy as np
from layout import DOCK, FRAMES, HERE, OPTIONS, rz
from native_study import table

sys.path.insert(0,str(DOCK/"Loads"))
from analyze import response, sphere


def main():
    report=DOCK/"Loads/Qualification/BroadFit/RT28AU/Proof/Loads"
    cfg=json.loads((report/"candidate_assumptions.json").read_bytes())
    directions,_=sphere(2)
    with (HERE/"mass_budget.csv").open() as stream:ledger=list(csv.DictReader(stream))
    stresses=[];support=[];joint=[];structure=[];near_axis=[]
    for v in OPTIONS:
        rows=[r for r in ledger if r["option"]==v]
        mass=np.array([float(r["mass_g"]) for r in rows])*.001
        points=np.array([[float(r[k+"_mm"]) for k in "xyz"] for r in rows])
        m=mass.sum();com=np.average(points,weights=mass,axis=0);w=m*1.5*9.80665
        pitr=sum(OPTIONS[v])+17;face=pitr+53.56
        for i,F in enumerate(FRAMES):
            arm=F.T@com-[0,0,face]
            force=w*directions;mom=np.cross(arm,force)
            vals=response(force,mom,cfg,cfg["center_uncertainty_mm"])
            for k,y in vals.items():
                j=int(np.argmax(y))
                stresses.append([v,i+1,k,y[j],*force[j],*mom[j]])
            theta,phi=np.meshgrid(np.deg2rad(np.arange(0,5.01,.5)),np.deg2rad(np.arange(0,360,5)))
            d=np.column_stack(((np.sin(theta)*np.cos(phi)).ravel(),(np.sin(theta)*np.sin(phi)).ravel(),np.cos(theta).ravel()))
            axial_forces=w*np.vstack([d,-d])
            axial_moments=np.cross(arm,axial_forces)
            for k,y in response(axial_forces,axial_moments,cfg,cfg["center_uncertainty_mm"]).items():
                near_axis.append([v,i+1,k,float(y.max())])
            inboard=np.array([not(int(r["expanded_leg"])==i+1 and r["component"].startswith("CC_Distal-")) for r in rows])
            outboard=~inboard
            yaw_out=np.array([int(r["expanded_leg"])==i+1 for r in rows])
            pitch_axis=F[:,1];yaw_axis=F[:,2]
            pivot=F[:,2]*pitr
            for peer,PF in enumerate(FRAMES):
                for clock in (60,180,300):
                    R=F@rz(clock)@np.diag([1.,-1.,-1.])@PF.T
                    translation=F[:,2]*face-R@(PF[:,2]*face)
                    peer_com=R@com+translation
                    pairs=[("hanging","pitch",pitch_axis,(mass[inboard,None]*(points[inboard]-pivot)).sum(axis=0)),
                           ("supporting_chassis_fixed","pitch",pitch_axis,m*(peer_com-pivot)+(mass[outboard,None]*(points[outboard]-pivot)).sum(axis=0)),
                           ("hanging","yaw",yaw_axis,(mass[~yaw_out,None]*(points[~yaw_out]-pivot)).sum(axis=0)),
                           ("supporting_chassis_fixed","yaw",yaw_axis,m*(peer_com-pivot)+(mass[yaw_out,None]*(points[yaw_out]-pivot)).sum(axis=0))]
                    for role,axis_name,axis,first in pairs:
                        coeff=np.cross(axis,first)*1.5*9.80665/1000
                        peak=np.linalg.norm(coeff)
                        axial=abs(coeff@F[:,2])
                        # Sufficient angle cone about either port normal, for this joint alone.
                        tangent=np.linalg.norm(coeff-(coeff@F[:,2])*F[:,2])
                        angles=np.arange(0,90.01,.1);ang=np.deg2rad(angles)
                        exceeds=np.flatnonzero(axial*np.cos(ang)+tangent*np.sin(ang)>.363)
                        cone=90 if not len(exceeds) else max(0,angles[exceeds[0]]-.1)
                        joint.append([v,i+1,peer+1,clock,role,axis_name,peak,axial,cone])
                    couple=w*np.linalg.norm(peer_com-com)
                    support.append([v,i+1,peer+1,clock,2*w,couple,w,0,0])
            # Beam screens at the shaft and fork under the hanging module's factored wrench.
            root_moment=(np.linalg.norm(arm)+53.56)*w
            wall_d=4 if v=="A" else 6
            shaft_Z=np.pi*(10**4-wall_d**4)/(32*10)
            # One 12 x 2 mm fork cheek taking the complete moment about its weak axis.
            structure.append([v,i+1,w,root_moment,root_moment/shaft_Z,root_moment/(12*2**2/6),
                              root_moment/(2*12**2/6)])
    table(HERE/"foot_section_loads.csv","option port quantity sampled_peak Fx_N Fy_N Fz_N Mx_Nmm My_Nmm Mz_Nmm".split(),stresses)
    table(HERE/"joint_hold.csv","option port peer_port clock_deg role joint peak_Nm axial_gravity_Nm sufficient_joint_cone_deg".split(),joint)
    table(HERE/"near_axial_strength.csv","option port quantity sampled_peak_within_5deg".split(),near_axis)
    table(HERE/"chain_supports.csv","option port peer_port clock_deg chassis_support_force_N chassis_support_couple_upper_Nmm pair_cut_force_N middle_cut_force_N middle_cut_moment_Nmm".split(),support)
    table(HERE/"shaft_fork.csv","option port force_N section_moment_bound_Nmm spindle_bending_MPa one_cheek_weak_bending_MPa one_cheek_strong_bending_MPa".split(),structure)


if __name__=="__main__":main()
