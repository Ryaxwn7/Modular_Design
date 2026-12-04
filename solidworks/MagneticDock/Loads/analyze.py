"""Signed gravity wrenches, factored joint demands and section screens (N, mm, MPa)."""
from __future__ import annotations

import csv
import hashlib
import json
import math
from pathlib import Path
import sys
from itertools import product

import numpy as np

HERE = Path(__file__).resolve().parent
GEO = HERE.parent / "Geometry"
DRIVE = HERE.parent / "Drive"
ELEC = HERE.parent / "Electronics/electronics.csv"
BUS = ELEC.with_name("pitch_bus.csv")
BASE = HERE.parents[1] / "FourLeg/ConnectorLoads"
sys.path.insert(0, str(BASE))
from load_cases import GRAVITY, RUNS, input_data, table


def rotation(deg: float) -> np.ndarray:
    t = math.radians(deg)
    c, s = math.cos(t), math.sin(t)
    return np.array([[c,-s,0], [s,c,0], [0,0,1.]])


def mass_estimate(cfg: dict, geometry_csv=GEO/"geometry.csv", drive_csv=DRIVE/"drive.csv", output=HERE) -> tuple:
    _, base_kg, base_com, ports, report, _ = input_data()
    gram = base_kg * 1000
    first = gram * base_com
    with (RUNS / "r21_mass_budget/r21_first_article_weighing.csv").open() as f:
        old_feet = [r for r in csv.DictReader(f) if r["part"] == "datum_foot"]
    if len(old_feet) != 4:
        raise ValueError("Expected four original R18 feet")
    for r in old_feet:
        m = float(r["aluminum_variant_g"])
        gram -= m
        first -= m*np.array([float(r[f"neutral_center_{k}_mm"]) for k in "xyz"])
    with geometry_csv.open() as f:
        parts = list(csv.DictReader(f))
    with drive_csv.open() as f:
        parts.extend(csv.DictReader(f))
    with ELEC.open(encoding="utf-8-sig") as f:
        parts.extend(csv.DictReader(f))
    if BUS.is_file():
        with BUS.open(encoding="utf-8-sig") as f:
            parts.extend(r for r in csv.DictReader(f) if r["group"] not in ("bus_plus120", "bus_minus120"))
    for layer in cfg["bond_layers"]:
        volume=(layer["outer_mm"]**2-layer["inner_mm"]**2)*(layer["z1_mm"]-layer["z0_mm"])
        parts.append(dict(part=layer["part"],group="fixed",material_basis="dp460",volume_mm3=volume,
                          com_x_mm=-2.,com_y_mm=-3.25,com_z_pitch_mm=(layer["z0_mm"]+layer["z1_mm"])/2))
    # Include all filled space around the magnetic slugs down to the bottom of the pocket.
    magnets=[p for p in parts if p["part"].startswith("magnet_") and p["material_basis"]=="ndfeb"]
    if len(magnets)!=6:raise ValueError("Expected six magnetic slugs in one head")
    vhole,vmag=math.pi*1.08**2*1.20,math.pi
    zg=(vhole*(-.90)-vmag*(-.80))/(vhole-vmag)
    for magnet in magnets:
        parts.append(dict(part=magnet["part"]+"_bond",group="fixed",material_basis="dp460",volume_mm3=vhole-vmag,
                          com_x_mm=magnet["com_x_mm"],com_y_mm=magnet["com_y_mm"],com_z_pitch_mm=report["face_z_mm"]+zg))
    motor=next(p for p in parts if p["part"]=="motor_0308_03B_envelope")
    parts.append(dict(part="motor_collar_bond",group="fixed",material_basis="dp460",
                      volume_mm3=math.pi*(1.735**2-1.70**2)*3.,com_x_mm=motor["com_x_mm"],com_y_mm=motor["com_y_mm"],
                      com_z_pitch_mm=report["face_z_mm"]-5.91-1.5))
    locked = next(r for r in json.loads((GEO/"poses.json").read_text()) if r["name"]=="Locked")
    mp, first_head, active_delta = 0., np.zeros(3), np.zeros(3)
    extra_motion = 0.
    ledger = []
    for part in parts:
        name, group = part["part"], part["group"]
        if group in ("spring_out","detent_flex") or name == "motor_output_shaft":
            # Alternate drawn shapes and the purchased gearmotor's output shaft have already been counted.
            continue
        if part.get("mass_bound_g"):
            m = float(part["mass_bound_g"])
        elif part["material_basis"]=="purchased":
            m = cfg["purchased_mass_g"][name]
        else:
            m = float(part["volume_mm3"]) * cfg["density_g_cm3"][part["material_basis"]] / 1000
        p = np.array([float(part[k]) for k in ("com_x_mm","com_y_mm","com_z_pitch_mm")])
        p[2] -= report["face_z_mm"]
        mp += m
        first_head += m*p
        ledger.append(dict(part=name,group=group,material=part.get("material_basis","wire_or_clip"),mass_g=m,
                           com_x_mm=p[0],com_y_mm=p[1],com_z_face_mm=p[2]))
        if group in ("tray","drive"):
            q = rotation(locked["active_"+group+"_rot_deg"]) @ p
            if group=="tray":
                q[2] += locked["active_tray_dz_mm"]
            active_delta += m*(q-p)
        elif group=="plunger":
            active_delta[2] += m*locked["active_tray_dz_mm"]
        elif group in ("spring_rest","pusher","detent_rest"):
            extra_motion += m*.7
        elif group in ("compound","pinion"):
            # Gears are concentric with their off-axis journal, even for incomplete tooth/sector symmetry.
            extra_motion += m*.1
    for port in ports:
        first += port[:3, :3]@first_head + mp*port[:3,3]
    gram += 4*mp
    # Replace each complete prior tube using its historical density and each new
    # tube using the selected laminate density, including the inlet chamfer.
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.STEPControl import STEPControl_Reader
    for sign,path in ((1,GEO/"ModifiedTube/lower_tube.step"),(-1,RUNS/"r23_first_article/foot/lower_tube.step")):
        reader=STEPControl_Reader();reader.ReadFile(str(path));reader.TransferRoots()
        props=GProp_GProps();BRepGProp.VolumeProperties_s(reader.OneShape(),props)
        density=json.loads((HERE/"tube_material.json").read_text())["density_g_cm3"] if sign>0 else 1.55
        dm=sign*props.Mass()*density/1000
        local=np.array(props.CentreOfMass().Coord())-[0,0,report["face_z_mm"]]
        gram += 4*dm
        for port in ports: first+=dm*(port[:3,:3]@local+port[:3,3])
    # All four local heads can be in different states; triangle inequality on first moments.
    stroke_com_bound = 4 * (np.linalg.norm(active_delta)+extra_motion)/gram
    table(output/"head_mass.csv",ledger)
    return gram/1000, first/gram, ports, mp, stroke_com_bound, first_head/mp


def chain(ports: np.ndarray, entry: int, clocks: tuple[float,...]) -> list[np.ndarray]:
    poses = [np.linalg.inv(ports[entry])]
    opposed = np.eye(4)
    for i, clock in enumerate(clocks):
        opposed[:3,:3] = rotation(clock) @ np.diag([1.,-1.,-1.])
        exit_port = 1 if i > 0 or entry == 0 else 0
        poses.append(poses[-1] @ ports[exit_port] @ opposed @ np.linalg.inv(ports[0]))
    return poses


def sphere(deg: float) -> tuple[np.ndarray,float]:
    pitch, yaw = np.meshgrid(np.deg2rad(np.arange(-90,90+deg,deg)),
                             np.deg2rad(np.arange(0,360,deg)), indexing="ij")
    cp = np.cos(pitch)
    return np.column_stack(((cp*np.cos(yaw)).ravel(),(cp*np.sin(yaw)).ravel(),np.sin(pitch).ravel())), math.radians(deg)


def response(f: np.ndarray, m: np.ndarray, cfg: dict, uncertainty: float) -> dict:
    s = cfg["worst_dimensions_mm"]
    error = np.linalg.norm(f,axis=1)*uncertainty
    transverse = np.linalg.norm(f[:,:2],axis=1)
    mx, my, mz = m.T
    r = s["stud_circle_min"]
    bends = np.hypot(mx,my)
    # Rigid triangular axial seats; permit full redistribution to a single first engaged stud.
    angles = np.array([0.,120.,240.])
    positive, individual = [], []
    for orientation in (cfg["locked_tray_deg"], cfg["mating_clock_deg"]-cfg["locked_tray_deg"]):
        angle = np.radians(angles+orientation)
        reaction = f[:,2,None]/3 + 2/(3*r)*(mx[:,None]*np.sin(angle)-my[:,None]*np.cos(angle))
        tension = np.maximum(reaction+2*error[:,None]/(3*r),0.)
        positive.append(tension.sum(axis=1))
        individual.append(tension.max(axis=1))
    axial = np.maximum(*positive)
    axial += cfg["preload_uncertainty_N"]
    torsional = abs(mz)+error
    tangential = transverse + torsional/r
    neck = s["stud_neck_width_min"]
    length = s["T_contact_length_min"]
    pin_a = neck*length
    normal = axial/pin_a + 6*(axial*s["outer_shoulder_eccentricity_max"]+
                               tangential*s["stud_unbraced_max"])/(length*neck**2)
    shear = 1.5*tangential/pin_a
    overlap = (s["head_d_min"]-s["slot_width_max"])/2 - s["slot_miscenter_max"]
    if overlap <= 0:
        raise ValueError("Stud head has no positive overlap with slot lip")
    stop = transverse + torsional/s["stop_radius_min"] + axial*abs(math.tan(math.radians(cfg["terminal_ramp_deg"])))
    d = s["stop_d_min"]
    stop_normal = 32*stop*s["stop_arm_max"]/(math.pi*d**3)
    stop_shear = (4/3)*stop/(math.pi*d*d/4)
    dog_torque=torsional+axial*r*abs(math.tan(math.radians(cfg["terminal_ramp_deg"])))
    dog_force=dog_torque/s["dog_radius_min"]
    dw,dt=s["dog_face_width_min"],s["dog_root_tangent_min"]
    dog_vm=np.hypot(6*dog_force*s["dog_arm_max"]/(dw*dt**2),math.sqrt(3)*1.5*dog_force/(dw*dt))
    rr = m + np.cross([2.,3.25,s["face_to_key_root_max"]], f)
    root_bend = abs(rr[:,0])+abs(rr[:,1])+math.sqrt(2)*error
    rr_t = abs(rr[:,2])+error
    a = s["key_side_min"]
    sig = abs(f[:,2])/a**2 + 6*root_bend/a**3
    tau = 1.5*transverse/a**2 + rr_t/(.208*a**3)
    outer, inner = s["tube_outside_min"],s["tube_inside_max"]
    wall = (outer-inner)/2
    area = outer**2-inner**2
    modulus = (outer**4-inner**4)/(6*outer)
    bonded_length = s["bond_length_min"]
    # Equilibrated axial shear traction q(y,x)=Fz/(4aL)+Mx*y/I_s-My*x/I_s on the four bond faces.
    # I_s = 2 a^3 L/3 for a square perimeter. Torsional flow = T/(2a^2L).
    glue = abs(f[:,2])/(4*a*bonded_length) + .75*root_bend/(a*a*bonded_length)
    glue_inplane = rr_t/(2*a*a*bonded_length) + transverse/(2*a*bonded_length)
    mid = rr + np.cross([0.,0.,bonded_length/2],f)
    side_peel = np.maximum(abs(f[:,0])/(a*bonded_length)+6*(abs(mid[:,1])+error)/(a*bonded_length**2),
                           abs(f[:,1])/(a*bonded_length)+6*(abs(mid[:,0])+error)/(a*bonded_length**2))
    rw, throat = s["weld_radius_min"], s["weld_throat_min"]
    wm = np.linalg.norm((m+np.cross([0.,0.,.86],f))[:,:2],axis=1)+error
    weld_n = abs(f[:,2])/(2*math.pi*rw*throat)+wm/(math.pi*rw**2*throat)
    weld_s = (2*transverse+torsional/rw)/(2*math.pi*rw*throat)
    flat_axial = axial*math.cos(math.radians(cfg["terminal_ramp_deg"]))
    return {
        "face_tension_N":np.maximum(0.,f[:,2]),"face_shear_N":transverse,
        "face_bend_Nmm":bends+error,"face_torsion_Nmm":torsional,
        "stud_ideal_triangle_tension_N":np.maximum(*individual),
        "one_stud_tension_N":axial,"one_stud_tangential_N":tangential,
        "stud_vm_upper_MPa":np.hypot(normal,math.sqrt(3)*shear),
        "one_lip_mean_contact_MPa":axial/(overlap*length),
        "stud_head_root_strip_MPa":6*axial*s["head_cantilever_max"]/(length*s["head_thickness_min"]**2),
        "receiver_lip_root_strip_MPa":6*axial*s["lip_cantilever_max"]/(length*s["lip_thickness_min"]**2),
        "receiver_lip_single_shear_MPa":1.5*axial/(length*s["lip_thickness_min"]),
        "stud_slot_end_bearing_MPa":tangential/(neck*s["lip_thickness_min"]),
        "tray_shoulder_mean_MPa":flat_axial/s["tray_one_shoulder_area_min"],
        "stop_tangent_N":stop,"stop_shear_MPa":stop_shear,"stop_vm_upper_MPa":np.hypot(stop_normal,math.sqrt(3)*stop_shear),
        "stop_bearing_MPa":stop/(d*s["stop_contact_length_min"]),
        "tray_dog_torque_Nmm":dog_torque,"tray_dog_bearing_MPa":dog_force/(dw*s["dog_depth_min"]),
        "tray_dog_root_vm_MPa":dog_vm,
        "outer_weld_vm_MPa":np.hypot(weld_n,math.sqrt(3)*weld_s),
        "key_vm_upper_MPa":np.hypot(sig,math.sqrt(3)*tau),
        "tube_axial_fiber_MPa":abs(f[:,2])/area+root_bend/modulus,
        "tube_skin_shear_MPa":rr_t/(2*((outer+inner)/2)**2*wall)+1.5*transverse/(2*outer*wall),
        "bond_axial_shear_MPa":glue, "bond_combined_nominal_MPa":np.hypot(glue,glue_inplane),
        "bond_one_wall_linear_peel_alternative_MPa":side_peel,
    }


def run(geometry_csv=GEO/"geometry.csv",drive_csv=DRIVE/"drive.csv",assumptions=HERE/"assumptions.json",output=HERE) -> None:
    output.mkdir(exist_ok=True,parents=True)
    cfg=json.loads(assumptions.read_text())
    mass, com, ports, head_g, com_uncertainty, local_com = mass_estimate(cfg,geometry_csv,drive_csv,output)
    direction, chord = sphere(cfg["angular_step_deg"])
    result=[]; cuts=[]
    for case, count in (("two_module",1),("three_module",2),("four_module",3)):
        for entry in range(4):
            F=mass*count*GRAVITY*cfg["load_factor"]*direction
            best = {}
            phases = [cfg["mating_clock_deg"]+k*120 for k in range(3)]
            for clocks in product(phases, repeat=count-1):
                poses=chain(ports,entry,clocks)
                c=np.mean([(p@np.r_[com,1.])[:3] for p in poses],axis=0)
                sides={"entering": c}
                for phase in phases:
                    sides[f"opposing_{phase:g}"]=rotation(phase)@np.diag([1,-1,-1])@c
                for side,arm in sides.items():
                    M=np.cross(arm,F)
                    cut=dict(case=case,port=entry+1,side=side,downstream_clocks_deg="/".join(map(str,clocks)))
                    cuts.append(dict(**cut,weight_factored_N=np.linalg.norm(F[0]),cx_mm=arm[0],cy_mm=arm[1],cz_mm=arm[2]))
                    vals=response(F,M,cfg,cfg["center_uncertainty_mm"]+com_uncertainty)
                    for label, value in vals.items():
                        i=int(np.argmax(value))
                        peak=float(value[i])
                        if label not in best or peak > best[label]["sampled_peak"]:
                            best[label]=dict(**cut,metric=label,sampled_peak=peak,upper=peak/(1-chord),
                                             **dict(zip(("Fx_N","Fy_N","Fz_N"),F[i],strict=True)),
                                             **dict(zip(("Mx_Nmm","My_Nmm","Mz_Nmm"),M[i],strict=True)))
            result.extend(best.values())
    table(output/"port_strength.csv",[r for r in result if r["case"]!="three_module"])
    table(output/"cut_frames.csv",[r for r in cuts if r["case"]!="three_module"])
    table(output/"chain_middle_strength.csv",[r for r in result if r["case"]=="three_module"])
    table(output/"chain_middle_frames.csv",[r for r in cuts if r["case"]=="three_module"])
    checks=[]
    for factor in (1.,cfg["load_factor"]):
        for j,name in enumerate(("Fx","Fy","Fz","Mx","My","Mz")):
            for sign in (-1,1):
                w=np.zeros(6);w[j]=sign*factor*(8 if j<3 else 52)
                v=response(w[None,:3],w[None,3:],cfg,cfg["center_uncertainty_mm"])
                checks.append(dict(axis=name,factor=factor,sign=sign,**{n:float(x[0]) for n,x in v.items()}))
    table(output/"coupon_strength.csv",checks)
    inputs=[geometry_csv,drive_csv,ELEC,GEO/"poses.json",assumptions,HERE/"tube_material.json",
            BASE/"load_inputs.json",GEO/"ModifiedTube/lower_tube.step",GEO/"tolerance_stack.csv"]
    if BUS.is_file(): inputs.append(BUS)
    info={"revised_mass_g":mass*1000,"revised_com_mm":com.tolist(),"one_head_g":head_g,
          "one_head_face_com_mm":local_com.tolist(),"active_passive_com_shift_bound_mm":com_uncertainty,
          "all_attitude_peak_upper_multiplier":1/(1-chord),
          "source_sha256":{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}}
    (output/"mass_and_inputs.json").write_text(json.dumps(info,indent=2)+"\n",encoding="utf-8")
    print(f"Mass {mass*1000:.6f} g; head {head_g:.6f} g; {len(result)} envelopes")


if __name__=="__main__":
    run()
