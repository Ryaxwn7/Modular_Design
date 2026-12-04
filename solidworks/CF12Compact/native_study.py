"""Numerical checks use the triangles and placements read from the reopened native layouts."""
import argparse
import csv
import json
import re
from pathlib import Path

import fcl
import numpy as np
from layout import DOCK, FRAMES, HERE, ID, OPTIONS, rz, ry


def table(path,heading,rows):
    with path.open("w",newline="",encoding="utf-8") as stream:
        out=csv.writer(stream);out.writerow(heading);out.writerows(rows)


class Scene:
    def __init__(self,folder,variant):
        with (folder/"parts.tsv").open(encoding="utf-8-sig") as stream:
            meta={r["id"]:r for r in csv.DictReader(stream,delimiter="\t")}
        cache={}
        self.leaves=[]
        for line in (folder/(variant+".tsv")).read_text(encoding="utf-8-sig").splitlines():
            name,idx,pose=line.split("\t")
            info=meta[idx]
            tr=np.fromstring(pose,sep=" "); R=tr[:9].reshape(3,3).T;t=tr[9:12]*1000
            if idx not in cache:
                raw=np.fromfile(folder/(idx+".f32"),np.float32).reshape(-1,3)
                cache[idx]=raw
                if info["path"]=="CC_CF12_6.SLDPRT" and not np.allclose(np.ptp(raw,axis=0),[20,34,30.2],atol=.08):
                    raise ValueError("Native tessellation units or CF12 reference mismatch")
            xyz=cache[idx]@R.T+t
            com=np.array([float(info["com_"+axis+"_mm"]) for axis in "xyz"])@R.T+t
            self.leaves.append((name,Path(info["path"]).stem,xyz,com,float(info["volume_mm3"])))
        self.variant=variant
        self.F=FRAMES[0]
        self.pivot=self.F[:,2]*(sum(OPTIONS[variant])+17)
        self.foot=self.pivot+self.F[:,2]*53.56
        if not any(n.split("/")[0]=="CC_Distal-1" for n,*_ in self.leaves):raise ValueError("Distal frame")
        # Independent native/world check of the receiver rim datum.
        receiver=next(x for x in self.leaves if "Receiver" in x[1] and x[0].startswith("CC_Distal"))
        if abs(((receiver[2]-self.pivot)@self.F)[:,2].max()-53.56)>.03:
            raise ValueError("Foot datum differs from the assembly transform")

    def object(self,predicate,local=False):
        xyz=np.vstack([x[2] for x in self.leaves if predicate(x[0],x[1])])
        if local: xyz=(xyz-self.pivot)@self.F
        # Triangles need no remeshing. Drop degenerate facets before constructing the BVH.
        points=xyz.reshape(-1,3,3)
        good=np.linalg.norm(np.cross(points[:,1]-points[:,0],points[:,2]-points[:,0]),axis=1)>1e-10
        vertices=points[good].reshape(-1,3)
        mesh=fcl.BVHModel()
        mesh.beginModel(len(vertices)//3,len(vertices))
        mesh.addSubModel(vertices,np.arange(len(vertices),dtype=np.int32).reshape(-1,3))
        mesh.endModel()
        return fcl.CollisionObject(mesh)


def gap(a,b):
    return fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())


def move(obj,R,t):
    obj.setTransform(fcl.Transform(np.ascontiguousarray(R),np.asarray(t,dtype=float)))


def local_sweep(scene):
    distal=lambda n,k:n.startswith("CC_Distal-")
    carrier=lambda n,k:"_carrier-" in n.split("/")[0]
    # These two cylindrical fits share the kinematic axis and are checked by the native assembly.
    # Exclude only the pitch pin and horn from this independent moving-fork clearance calculation.
    fork=scene.object(lambda n,k:distal(n,k) and k not in {"CC_Pitch_axle","CC_Pitch_horn_adapter"},True)
    shoulder=scene.object(carrier,True)
    values=[]
    for pitch in range(-125,126):
        move(fork,ry(pitch),[0,0,0])
        values.append((scene.variant,pitch,gap(fork,shoulder)))
    return values


def neutral_budget(scene):
    # Mass basis: part volume for custom solids, explicit assembly allocations for purchased items.
    # Connector/lead envelopes represent air volume and must not be assigned copper density.
    assigned={"CC_CF12_6":(21,"servo budget ±2 g"),"CC_Tattu650_max":(43,"vendor"),
              "CC_XT30_mated_reserve":(2.8,"mated connector/lead estimate"),
              "CC_Balance_3P_reserve":(.7,"lead estimate"),"CC_ESP32_WROOM_envelope":(3,"module allocation"),
              "CC_Regulator_and_sense_zone":(2,"DC-DC allocation"),"CC_VBAT_switch_and_shunt":(1,"VBAT allocation"),
              "CC_Bus_branch_header":(.45,"connector allocation"),"CC_Antenna_clearance":(0,"reserved air"),
              "CC_AMP_3P_bend_reserve":(.8,"plug and cable allowance"),"CC_Fixed_wire_exit":(.4,"wire allowance"),
              "CC_Rotating_wire_exit":(.5,"wire allowance"),"CC_Through_ring_LPT009":(25,"unweighed slip-ring allowance"),
              "CC_LPC06A_capsule":(14,"unweighed complete slip-ring allowance"),"CC_LPC06A_flange":(0,"included with capsule"),
              "CC_LPC06A_rotor":(0,"included with capsule"),"CC_Radial_6800":(4.9,"bearing allocation"),
              "CC_Pitch_support_bearing":(1.1,"bearing allocation")}
    table_rows=[]
    dock_data=json.loads((DOCK/"Loads/Qualification/BroadFit/RT28AU/Proof/Loads/mass_and_inputs.json").read_text())
    for path,name,_,p,volume in scene.leaves:
        if "RT28AU_Common_Head" in path or name.startswith("MD_controller_"):continue
        if name in assigned:mass,basis=assigned[name]
        else:
            density=1.15
            if any(k in name for k in ("Spindle","Shaft_collar","Pitch_axle","M1p6_screw")):density=7.8
            elif any(k in name for k in ("Bearing_seat","pulley","Yaw_hub","Pitch_horn")):density=2.7
            elif name in {"CC_Tube_extension","MD_lower_tube"}:density=1.55
            elif name=="CC_PCB":density=1.85
            mass=volume*density/1000;basis=f"{density} g/cm3 x native volume"
        table_rows.append((path,name,mass,p,basis))
    dock_com=scene.foot+scene.F@np.array(dock_data["one_head_face_com_mm"])
    table_rows.append(("CC_Distal-1/RT28AU_budget","RT28AU_head_with_electronics_and_wire_budget",
                       dock_data["one_head_g"],dock_com,"RT28AU published budget incl. wiring"))
    # One moving leg is laid out in CAD. Rotate it mathematically to the three other ports.
    all_rows=[]
    for path,name,m,p,basis in table_rows:
        moving=path.startswith("CC_Distal-") or "_carrier-" in path.split("/")[0]
        for i in (range(4) if moving else [0]):
            point=FRAMES[i]@scene.F.T@p if moving else p
            all_rows.append((path,name,i+1 if moving else 0,m,*point,basis))
    return all_rows


def load_cases(scene,rows):
    mass=np.array([r[3] for r in rows])/1000
    coms=np.array([r[4:7] for r in rows])
    total=mass.sum();com=np.average(coms,weights=mass,axis=0)
    result=[]
    axes=[sgn*e for e in ID for sgn in (-1,1)]
    for i,F in enumerate(FRAMES):
        pivot=F[:,2]*(sum(OPTIONS[scene.variant])+17);port=pivot+53.56*F[:,2]
        inboard=np.array([not (r[2]==i+1 and r[0].startswith("CC_Distal-")) for r in rows])
        for g in axes:
            force=1.5*9.80665*total*g
            moment=np.cross(com-port,force)
            joint_moment=(np.cross(coms[inboard]-pivot,mass[inboard,None]*1.5*9.80665*g)).sum(axis=0)/1000
            result.append((scene.variant,i+1,*g,*(F.T@force),*(F.T@moment),joint_moment@F[:,1]))
    return total,com,result


def main(folder):
    local=[];budget=[];loads=[];totals=[]
    for variant in OPTIONS:
        scene=Scene(folder,variant)
        local.extend(local_sweep(scene))
        parts=neutral_budget(scene)
        budget.extend((variant,*r) for r in parts)
        mass,com,results=load_cases(scene,parts);loads.extend(results)
        totals.append([variant,mass*1000,*com,np.linalg.norm(scene.foot)])
    table(HERE/"pitch_mesh.csv",["option","pitch_deg","fork_to_carrier_mm"],local)
    table(HERE/"mass_budget.csv","option component part expanded_leg mass_g x_mm y_mm z_mm basis".split(),budget)
    table(HERE/"port_loads.csv","option port gravity_x gravity_y gravity_z Fx_N Fy_N Fz_N Mx_Nmm My_Nmm Mz_Nmm pitch_hold_Nm".split(),loads)
    table(HERE/"mass_summary.csv","option budget_g com_x_mm com_y_mm com_z_mm neutral_face_radius_mm".split(),totals)


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("mesh_folder",type=Path)
    main(p.parse_args().mesh_folder)
