"""Quasistatic torque and released-foot withdrawal loads, N, mm and radians."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parent


def cam_travel(a):
    return np.deg2rad(.30*np.clip(a-3,0,15)+.52*np.clip(a-18,0,16)+.78*np.clip(a-34,0,11))


def ramp(force,r,slope,mu):
    tangent=slope/r
    return force*r*(tangent+mu)/(1-mu*tangent)


def detent(mu, upper=False):
    # Equivalent free length must be checked on the finished, mounted leaf.
    # The strong corner is the opposite of the power-off retention test.
    E, span, width, thick, height, radius = (
        (210000, 2.35, .50, .10, .10, .28) if upper else (200000, 2.40, .48, .09, .08, .29)
    )
    stiffness=E*width*thick**3/(4*span**3)
    travel=np.linspace(0,height,101)
    normal=stiffness*travel
    sin=(np.sqrt(np.maximum(0,radius**2-(radius-height+travel)**2)))/radius
    tang=sin/np.sqrt(1-sin**2)
    return np.max(normal*(tang+mu)/(1-mu*tang))*5.94


def output_torque(planetary_eff,mesh_eff):
    return min(.013*125*planetary_eff,.88)*18*mesh_eff**2


def initial_guide_clearance(float_rows):
    # At full registration, three equally spaced pilot centers share a common
    # translation in the guide model. Their mean-square error bounds the
    # rotation chord at R4.28 irrespective of that translation.
    elastic=max(float(r["max_elastic_overlap_mm"]) for r in float_rows)
    end_offset=max(float(r["terminal_relative_offset_mm"]) for r in float_rows)
    crown_radius=5.91
    reverse=end_offset+crown_radius/4.28*(.042+.010+elastic)+.010
    with (ROOT/"pole_tolerance.csv").open() as f:
        pole=max(float(r["conservative_pin_error_mm"]) for r in csv.DictReader(f)
                 if float(r["single_pattern_radial_error_mm"])==.010 and float(r["gap_mm"])==.01)
    with (ROOT/"capture_to_pilots.csv").open() as f:
        handoff=max(float(r["pin_mismatch_mm"]) for r in csv.DictReader(f) if r["status"]=="pilot_handoff")
    forward=crown_radius/5*(pole+handoff)+.02875+.010
    # Zero face gap, upper axial size error and residual tilt maximize overlap.
    penetration=.70*3/30+.010+crown_radius*np.sin(np.deg2rad(.08))
    crown_clearance=.065-.010+.160-penetration
    # Even the narrowest hole and largest pin tip encountered before 3 degrees
    # have at least this radial gap throughout the tapered entrance.
    pilot_clearance=.380+.1255*(1-penetration/.16)-(.170+.175*penetration/.182)-.005
    return float(min(crown_clearance,pilot_clearance)-max(forward,reverse))


def analyze(release_table):
    residual_table=release_table.with_name("rotor_release_residual.csv")
    bearing_by_load={}
    for path in (release_table,residual_table):
        with path.open() as f:
            for row in csv.DictReader(f):
                load=float(row["load_N"])
                moment=sum(float(row[k+"_friction_torque_per_mu_Nmm"]) for k in ("front","rear"))
                bearing_by_load[load]=max(bearing_by_load.get(load,0.),moment)
    if set(bearing_by_load)!={.10,.20,.40}:
        raise ValueError("Missing a supported-release load case")
    guide_table=ROOT/"guide_float.csv"
    with guide_table.open() as f:
        float_rows=list(csv.DictReader(f))
    guide_force=np.ceil(100*max(float(row["max_guide_force_N"]) for row in float_rows))/100
    entrance_clearance=initial_guide_clearance(float_rows)
    poses={p["name"]:p for p in json.loads((ROOT.parent/"Geometry/poses.json").read_text())}
    locked=poses["Locked"]["active_drive_rot_deg"]
    ejection_angle=abs(poses["Ejected"]["active_drive_rot_deg"])
    assert abs(cam_travel(ejection_angle)-poses["Ejected"]["ejector_lift_mm"])<1e-7
    with (ROOT/"magnetic_wrench.csv").open() as f:
        strongest=[r for r in csv.DictReader(f) if r["case"]=="strong"]
    gaps=[float(r["gap_mm"]) for r in strongest]
    pull=-np.array([float(r["Fz_N"]) for r in strongest])
    traces=[];summary=[];strength=[]
    for mu,planetary,mesh,label in [(.10,.55,.90,"low_drag"),(.18,.45,.85,"nominal"),(.25,.35,.80,"adverse")]:
        available=output_torque(planetary,mesh)
        seat=detent(mu, upper=label=="adverse")
        cases=[(v,.10,.50,.25,"supported") for v in (0.,.05,.10,.15,.25,.50)]
        cases += [(v,.05,.20,.10,"supported_and_seated") for v in (.025,.035,.05)]
        for residual,shear,bend,twist,profile in cases:
            for op in ("insert_turn","unturn_retract","unseat_after_load","eject"):
                seq=[]
                limit={"eject":ejection_angle,"unseat_after_load":5.}.get(op,locked)
                for a in np.arange(0,limit+.001,.25):
                    gap=0.; axial=0.;loaded=0.; shoe_drag=0.
                    # Bound residual axial load, bending and guide friction in
                    # the specified supported release. The .50 N overload is
                    # screened on the basic return cam alone.
                    external=residual+bend/4.97+mu*(shear+twist/4.17)
                    tested=external<=.40
                    proof=next((v for v in sorted(bearing_by_load) if v>=external),None)
                    bearing=bearing_by_load[proof] if tested else 0.
                    if op=="eject":
                        z=cam_travel(a);gap=max(0,z-.04)
                        # Remaining magnetic force at a parallel face gap; before
                        # recess is taken up only the return spring acts.
                        loaded=1.05*np.interp(gap,gaps,pull) if z>=.04 else 0.
                        axial=.03+.28*z+(loaded+residual if z>=.04 else 0.)
                        slope=0. if a<=3 else (.30 if a<=18 else (.52 if a<=34 else .78))
                        # 0.22 mm pin in a 0.65 mm roller. The added 0.015
                        # bounds rolling resistance as a fraction of contact load.
                        contact_mu=mu*.22/.65+.015
                        load=ramp(axial,.90,slope,contact_mu)
                        active_detent=seat if a<3 else 0.
                        ratio=slope/.90
                        normal=axial*np.sqrt(1+ratio**2)/(1-contact_mu*ratio)
                        stress=np.sqrt(normal*115385/(np.pi*.50*.325))
                        pinmoment=normal*(2*.66-.50)/8
                        pinbend=32*pinmoment/(np.pi*.215**3)
                        strength.append([label,residual,a,normal,stress,pinbend,
                                         normal/(np.pi*.215**2/2),.90*loaded,stress*np.sqrt(.50/.20)])
                    elif op=="unseat_after_load":
                        # Return cam peels the positive restraint out axially
                        # before rotation. Limit the residual moment and torsion
                        # on the supported foot to .5 and .25 N mm respectively.
                        axial=.15+external
                        slope=.70/np.deg2rad(30)
                        if 2<=a<=5:slope+=.145/np.deg2rad(3)
                        load=ramp(axial,5.88,slope,mu)
                        if tested:
                            # Allow axial peel and both rubbing faces to spend
                            # their peak torque at the same instant.
                            shoe_drag=mu*(bearing+proof*5.79)
                        active_detent=seat if a<=3 else 0.
                    else:
                        # Unloaded face-to-face contact carries magnet clamp. No
                        # imposed preload from hard pins is credited. The residual
                        # external separation force bounds axial load on the lips.
                        if a<=30:
                            # Guide-correction force includes the tray's lateral play.
                            axial=.15+(0. if a<=3 and entrance_clearance>0 else guide_force)
                            load=ramp(axial,5.88,.70/np.deg2rad(30),mu)
                        else:
                            axial=.15+(proof if tested else residual)
                            slope=.08/np.deg2rad(10) if a<=43 else 0.
                            load=ramp(axial,5.79,slope,mu)
                            if tested:
                                shoe_drag=mu*bearing
                        active_detent=seat if a<3 or a>locked-3 else 0.
                    # Upper lever arm to the outer edge of the 0.66 mm bronze shoe,
                    # including a 0.04 mm positional allowance. The lock still runs
                    # on the large-radius thrust lands.
                    thrust=mu*(1.27 if op=="eject" else 5.94)*axial
                    total=load+thrust+shoe_drag+active_detent+.10
                    seq.append(total)
                    traces.append([label,residual,op,a,gap,loaded,axial,load,thrust,shoe_drag,active_detent,total,available,
                                   profile,shear,bend,twist,proof])
                required=max(seq)
                summary.append([label,residual,op,mu,planetary,mesh,required,available,available/required,
                                required/(.013*125*18*mesh**2),1.05*np.interp(max(0,cam_travel(45)-.04),gaps,pull),
                                profile,shear,bend,twist])
    for file,cols,rows in [
        ("drive_trace.csv","case residual_N motion progress_deg face_gap_mm magnetic_N axial_follower_N cam_Nmm thrust_Nmm additional_sliding_Nmm detent_Nmm total_Nmm available_Nmm support_profile max_shear_N max_bend_Nmm max_twist_Nmm contact_proof_N",traces),
        ("drive_margin.csv","case residual_N motion friction planetary_eff mesh_eff demand_Nmm capacity_Nmm margin min_planetary_eff withdrawal_N support_profile max_shear_N max_bend_Nmm max_twist_Nmm",summary),
        ("roller_stress.csv","case residual_N progress_deg normal_N line_contact_peak_MPa axle_bend_MPa axle_double_shear_MPa leveling_moment_Nmm edge_loaded_0p20mm_peak_MPa",strength)]:
        with (ROOT/file).open("w",newline="") as f:
            w=csv.writer(f);w.writerow(cols.split());w.writerows(rows)
    assert abs(cam_travel(45)-.37350046)<1e-7
    for r in summary:
        if r[1]==.25:print(r[0],r[2],*[round(x,3) for x in r[6:11]])
    # Peak-load 12,000 rpm budget across the supported cycle. Spring, gear
    # mesh and bearing losses external to the gearmotor are already above.
    worst=max((r for r in summary if r[:2]==["adverse",.25]),key=lambda r:r[6])
    need=worst[6];ep=.35;em=.8;speed=12000
    shaft=need/(125*18*ep*em**2)
    friction=.00177+1.09e-7*speed
    current=(shaft+friction)/.32
    output=shaft*speed*2*np.pi/60/1000
    hot_resistance=34*(1+.00393*(60-22))
    copper=hot_resistance*current**2
    internal=friction*speed*2*np.pi/60/1000
    motor_voltage=current*hot_resistance+speed*.033e-3
    radial=need/(18*em**2*.72*np.cos(np.deg2rad(20)))
    # Lewis screening with intentionally short 12-tooth pinion roots, conservative
    # Y=0.17 and load multiplier 1.8. Measured fine tooth form remains necessary.
    root1=1.8*(need/(18*em**2*.72))/(.54*.12*.17)
    root2=1.8*(need/(5.4*em))/(.55*.15*.17)
    rotation_speed=speed*360/(60*125*18)
    sources = (release_table, residual_table, guide_table, ROOT/'pole_tolerance.csv', ROOT/'capture_to_pilots.csv',
               ROOT / 'magnetic_wrench.csv', ROOT.parent / 'Geometry/poses.json', Path(__file__))
    values=dict(input_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
                opposing_detent_adverse_Nmm=detent(.25, upper=True),insertion_guide_force_N=guide_force,
                first_three_degrees_entrance_clearance_mm=entrance_clearance,
                controlling_stage=worst[2],output_torque_Nmm=need,motor_shaft_required_Nmm=shaft,
                release_support_torque_per_mu_by_load_N=bearing_by_load,
                phase_equivalent_current_A=current,hot_equivalent_voltage_V=motor_voltage,
                motor_output_W=output,motor_loss_bound_W=copper+internal,
                insulated_steady_rise_K=360*(copper+internal),
                pinion_nominal_mesh_force_N=radial,stage1_root_screen_MPa=root1,stage2_root_screen_MPa=root2,
                drive_deg_s=rotation_speed,lock_motion_min_s=locked/rotation_speed,
                unlock_plus_eject_min_s=(locked+ejection_angle)/rotation_speed)
    (ROOT/"motor_operating_point.json").write_text(json.dumps(values,indent=2),encoding="utf8")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--release-table",type=Path,default=ROOT.parent/"Loads/rotor_release.csv")
    analyze(p.parse_args().release_table)
