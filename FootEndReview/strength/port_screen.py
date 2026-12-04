"""CF12Compact-B static port load envelopes, using the RT28AU minimum load-bearing sections."""
import csv
import itertools
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CFG = ROOT / "solidworks/MagneticDock/Loads/Qualification/BroadFit/RT28AU/Proof/Loads/candidate_assumptions.json"
S = json.loads(CFG.read_bytes())["worst_dimensions_mm"]
# Independent design envelope for the modified four-foot machine at neutral.
MASS_BOUND_KG = .600
COM_RADIUS_MM = 5.
FACE_Z = 162.56
GRAVITY = 9.80665
WEIGHT = MASS_BOUND_KG * GRAVITY
W = 1.5 * WEIGHT
ECC = .15

def section(fz, ft, bend, torsion):
    """Absolute components simultaneously bounded; single engaged lip, no credited friction."""
    r = S["stud_circle_min"]
    L = S["T_contact_length_min"]
    # Sum of k positive triangular reactions. The norm of the sum of k equally
    # spaced in-plane unit directions is [0,1,1,0] for k=[0,1,2,3].
    axial = max(k*fz/3 + 2*(bend*arm_factor + k*err)/(3*r)
                for k,arm_factor in enumerate([0,1,1,0])
                for err in [ECC*math.hypot(fz,ft)])
    torsion += ECC*math.hypot(fz,ft)
    shear = ft + torsion/r
    neck = S["stud_neck_width_min"]
    normal = axial/(L*neck) + 6*(axial*S["outer_shoulder_eccentricity_max"]
                                 +shear*S["stud_unbraced_max"])/(L*neck**2)
    lip = S["lip_thickness_min"]
    head = S["head_thickness_min"]
    head_vm = math.hypot(6*axial*S["head_cantilever_max"]/(L*head**2),
                         math.sqrt(3)*1.5*axial/(L*head))
    lip_vm = math.hypot(6*axial*S["lip_cantilever_max"]/(L*lip**2),
                        math.sqrt(3)*1.5*axial/(L*lip))
    stop = ft+torsion/S["stop_radius_min"]+axial*math.tan(math.radians(1.))
    dia = S["stop_d_min"]
    dowel_vm = math.hypot(32*stop*S["stop_arm_max"]/(math.pi*dia**3),
                          math.sqrt(3)*16*stop/(3*math.pi*dia**2))
    dog = (torsion+axial*r*math.tan(math.radians(1.)))/S["dog_radius_min"]
    dog_area = S["dog_face_width_min"]*S["dog_root_tangent_min"]
    dog_vm = math.hypot(6*dog*S["dog_arm_max"]/(dog_area*S["dog_root_tangent_min"]),
                        math.sqrt(3)*1.5*dog/dog_area)
    wr,throat=S["weld_radius_min"],S["weld_throat_min"]
    weld_normal=fz/(2*math.pi*wr*throat)+(bend+.86*ft+ECC*math.hypot(fz,ft))/(math.pi*wr**2*throat)
    weld_shear=(2*ft+torsion/wr)/(2*math.pi*wr*throat)
    return {"one_hook_N":axial, "one_hook_side_N":shear, "neck_vm_MPa":math.hypot(normal,math.sqrt(3)*1.5*shear/(L*neck)),
            "head_vm_MPa":head_vm,"lip_vm_MPa":lip_vm,"dowel_vm_MPa":dowel_vm,
            "dog_vm_MPa":dog_vm,"weld_nominal_vm_MPa":math.hypot(weld_normal,math.sqrt(3)*weld_shear),
            "lip_mean_pressure_MPa":axial/(L*((S["head_d_min"]-S["slot_width_max"])/2-S["slot_miscenter_max"])),
            "dog_mean_pressure_MPa":dog/(S["dog_face_width_min"]*S["dog_depth_min"])}
def gravity(cone):
    sine=math.sin(math.radians(cone))
    # Enclosure for both polar signs. Separate extrema are combined conservatively.
    return W,W*sine,W*(FACE_Z*sine+COM_RADIUS_MM),W*COM_RADIUS_MM*sine

def monotone_limit(f,low,high,limit):
    for _ in range(48):
        mid=(low+high)/2
        if f(mid)<=limit:low=mid
        else:high=mid
    return low

def main():
    cases = {"supported_centered":(8.,2.,0.,0.),
             "supported_fixture_torsion":(8.,2.,20.,10.),
             "gravity_zero":gravity(0),"gravity_cone5":gravity(5),"gravity_cone10":gravity(10),
             "gravity_all":gravity(90)}
    rows=[]
    for case,load in cases.items():
        rows.append(dict(case=case,Fz_abs_N=load[0],Ft_N=load[1],Mb_Nmm=load[2],Mt_Nmm=load[3],**section(*load)))
    with (HERE/"static_envelope.csv").open("w",newline="",encoding="utf-8-sig") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    lip_limit=1103.
    scale=lip_limit/rows[-1]["lip_vm_MPa"]
    bracket=monotone_limit(lambda a:section(*gravity(a))["lip_vm_MPa"],0,90,lip_limit)
    summary=dict(design_mass_bound_kg=MASS_BOUND_KG,neutral_COM_radius_limit_mm=COM_RADIUS_MM,gravity_multiplier=1.5,
                 face_radius_mm=FACE_Z,single_lip_nominal_yield_screen_MPa=lip_limit,
                 section_only_max_cone_deg=bracket,section_only_residual_weight_factor=scale,
                 section_only_residual_factored_force_N=W*scale,
                 required_support_at_COM_factored_N=W*(1-scale),
                 required_support_at_COM_static_N=WEIGHT*(1-scale))
    (HERE/"static_limits.json").write_text(json.dumps(summary,indent=2)+"\n")
    print(summary)

if __name__=="__main__":main()
