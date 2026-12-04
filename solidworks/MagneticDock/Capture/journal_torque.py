"""Quasistatic torque for the two-journal drive candidate, lengths in millimetres."""

import csv
import hashlib
import json
from functools import lru_cache
from math import cos, pi, radians
from pathlib import Path

from drive_torque import ROOT, output_torque, ramp

FRONT_PLANE=(-1.77,-1.00)
REAR_PLANE=(-4.36,-3.79)


@lru_cache(maxsize=None)
def support_levers(zlo, zhi):
    # Use all corners of the two axial reaction-location tolerances. Front and
    # rear reactions are allowed in opposite directions on overhanging loads.
    fractions = [(z-rear)/(front-rear) for z in (zlo,zhi)
                 for rear in REAR_PLANE for front in FRONT_PLANE]
    return max(map(abs,fractions)), max(abs(1-alpha) for alpha in fractions)


def solve(row, front_mu, rear_mu, pull, axial_offset, collar_mu,leaf_axial=0.,leaf_offset=0.,sector_pitch=5.4):
    motion = row["motion"]
    angle = float(row["progress_deg"])
    friction = float(row["friction"])
    axial = float(row["axial_follower_N"])
    cam = float(row["cam_Nmm"])
    sliding = float(row["additional_sliding_Nmm"])
    seat = float(row["detent_Nmm"])
    eject = motion == "eject"
    if eject:
        # Support traction begins only after the hooks are fully stowed. The
        # 0.25 N guide drag is reserved before crediting commanded traction.
        gap = float(row["face_gap_mm"])
        if gap > 0:
            axial = max(.03+.28*(gap+.04), axial-max(0.,pull-.25))
        slope = 0. if angle<=3 else .30 if angle<=18 else .52 if angle<=34 else .78
        cam = ramp(axial,.90,slope,friction*.22/.65+.015)
    thrust_radius = 1.27 if eject else 6.34
    thrust_mu = friction if eject else collar_mu
    spring_thrust=collar_mu*6.34*leaf_axial
    thrust = thrust_mu*thrust_radius*axial+spring_thrust
    tangent = cam/(.90 if eject else 5.79)
    components = [
        (tangent, -3.81, -3.40) if eject else (tangent, -1.72, -.74),
        (thrust_mu*axial, -4.36, -4.34) if eject else (thrust_mu*axial, -1.795, -.970),
        (sliding/5.55, -1.72, -.74), (seat/5.90, -4.45, -4.32),
        (collar_mu*leaf_axial,-1.795,-.970),
    ]
    # Opposed axial reactions an offset e apart contribute M = e F even when
    # their net axial force is zero. The two journals close that bending couple.
    fr = rr = (axial*axial_offset+leaf_axial*leaf_offset)/(FRONT_PLANE[0]-REAR_PLANE[1])
    for magnitude, zlo, zhi in components:
        f,r = support_levers(zlo,zhi)
        fr += magnitude*f
        rr += magnitude*r
    # The gear force itself grows with demand. Solve the moment balance for
    # T, including the upper bound on normal load T/(R_pitch*cos(pressure)).
    gfront, grear = support_levers(-4.35,-3.80)
    gear_force_per_torque = 1/(sector_pitch*cos(radians(20)))
    spare = 1-(front_mu*6.39*gfront+rear_mu*.29*grear)*gear_force_per_torque
    if spare<=0:
        raise ValueError("Journal losses can consume the full gear torque")
    base = cam+thrust+sliding+seat+.10
    total = (base+front_mu*6.39*fr+rear_mu*.29*rr)/spare
    gear = gear_force_per_torque*total
    front, rear = fr+gfront*gear, rr+grear*gear
    if abs(total-(base+front_mu*6.39*front+rear_mu*.29*rear))>1e-8:
        raise ValueError("Torque balance did not close")
    return dict(required_Nmm=total,front_reaction_N=front,rear_reaction_N=rear,
                front_loss_Nmm=front_mu*6.39*front,rear_loss_Nmm=rear_mu*.29*rear,
                gear_normal_N=gear,axial_N=axial)


def main():
    table = ROOT/"drive_trace.csv"
    with table.open() as handle:
        rows = [dict(r,friction=.25) for r in csv.DictReader(handle) if r["case"]=="adverse"]
    capacity = output_torque(.35,.80)
    results = []
    supports=sorted({(r["support_profile"],float(r["residual_N"])) for r in rows if float(r["residual_N"])<=.25})
    for profile,residual in supports:
        for motion in ("insert_turn","unseat_after_load","unturn_retract","eject"):
            subset = [r for r in rows if float(r["residual_N"])==residual and r["motion"]==motion and r["support_profile"]==profile]
            for front_mu, rear_mu, collar_mu in ((.10,.10,.10),(.18,.18,.18),(.25,.25,.25)):
                for pull in ((0.,2.,2.85,3.20) if motion=="eject" else (0.,)):
                    for offset in ((.15,.67) if motion=="eject" else (.30,1.,3.,12.60)):
                        solved = [(float(r["progress_deg"]),solve(r,front_mu,rear_mu,pull,offset,collar_mu)) for r in subset]
                        angle, peak = max(solved,key=lambda pair:pair[1]["required_Nmm"])
                        results.append(dict(support_profile=profile,residual_axial_N=residual,operation=motion,
                            max_shear_N=subset[0]["max_shear_N"],max_bend_Nmm=subset[0]["max_bend_Nmm"],
                            max_twist_Nmm=subset[0]["max_twist_Nmm"],
                            front_friction=front_mu,rear_friction=rear_mu,collar_friction=collar_mu,
                            post_retract_command_N=pull,axial_reaction_offset_mm=offset,
                            peak_progress_deg=angle,**peak,available_Nmm=capacity,
                            max_front_reaction_N=max(p["front_reaction_N"] for _,p in solved),
                            max_rear_reaction_N=max(p["rear_reaction_N"] for _,p in solved),
                            max_gear_normal_N=max(p["gear_normal_N"] for _,p in solved),
                            capacity_to_demand=capacity/peak["required_Nmm"]))
    path = ROOT/"journal_torque.csv"
    with path.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=results[0]); w.writeheader(); w.writerows(results)
    selected = [r for r in results if r["support_profile"]=="supported_and_seated"
                and r["residual_axial_N"]==.035 and r["front_friction"]==.18
                and ((r["operation"]!="eject" and r["axial_reaction_offset_mm"]==12.6)
                     or (r["operation"]=="eject" and r["axial_reaction_offset_mm"]==.67
                         and r["post_retract_command_N"]==2.85))]
    if len(selected)!=4:
        raise ValueError("Incomplete release cycle")
    speed=12000.
    drag=.00177+1.09e-7*speed
    hot_resistance=34*(1+.00393*(60-22))
    for row in selected:
        shaft=row["required_Nmm"]/(125*18*.35*.80**2)
        current=(shaft+drag)/.32
        row["motor_shaft_Nmm"]=shaft
        row["phase_current_A"]=current
        row["phase_equivalent_voltage_V"]=current*hot_resistance+speed*.033e-3
        loss=hot_resistance*current**2+drag*speed*2*pi/60000
        row["steady_winding_temperature_upper_at_22C"]=22+360*loss
    record={"source_sha256":{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (Path(__file__),table)},
            "external_ratio":18,"planetary_ratio":125,"planetary_efficiency":.35,"mesh_efficiency_each":.80,
            "motor_speed_rpm":speed,"supported_cycle":selected}
    (ROOT/"supported_drive_cycle.json").write_text(json.dumps(record,indent=2),encoding="utf8")
    for r in results:
        if (r["support_profile"]=="supported" and r["residual_axial_N"]==.05 and r["front_friction"]==.18 and
            r["axial_reaction_offset_mm"] in (1.,.67)):
            print(r["operation"], r["post_retract_command_N"],round(r["required_Nmm"],3),
                  round(r["capacity_to_demand"],3))


if __name__=="__main__":
    main()
