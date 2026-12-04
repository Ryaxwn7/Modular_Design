"""Apply the same weld-land six-load solver to the OE shell at its actual radius."""
from pathlib import Path
import hashlib,csv,json,sys
OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(OUT.parents[1]/"strength"))
from housing_fem import run
from port_screen import section

def main():
    step=OUT.parent/"oe_head_spine.step";digest=hashlib.sha256(step.read_bytes()).hexdigest();rows=[]
    for h in [.8,.52]:
        for r in run(step,h,face_radius_mm=99.91,check_distal_cog=True):
            # The elasticity operator is linear; the externally specified fixture wrench is independent of mass.
            for mass in [.3,.6]:
                f=1. if r["case"]=="supported_rim" else mass/.6
                rows.append({**r,"mass_kg":mass,"vm_upper_MPa":f*r["vm_upper_MPa"],"p99_vm_MPa":f*r["p99_vm_MPa"],
                             "away_from_clamp_vm_MPa":f*r["away_from_clamp_vm_MPa"],
                             "simultaneous_wrench_N_Nmm":[f*x for x in r["simultaneous_wrench_N_Nmm"]] if r["simultaneous_wrench_N_Nmm"] else None,
                             "case":r["case"].replace("_600g",""),"step_sha256":digest})
    with (OUT/"housing_p2.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    ports=[]
    for kg in [.3,.6]:
        force=kg*1.5*9.80665
        for cone in [0.,5.,90.]:
            import math
            sine=math.sin(math.radians(cone))
            x=(force,force*sine,force*(99.91*sine+5),force*5*sine)
            ports.append({"mass_kg":kg,"cone_deg":cone,**section(*x)})
    with (OUT/"lock_sections.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=ports[0]);w.writeheader();w.writerows(ports)
    assert digest==hashlib.sha256(step.read_bytes()).hexdigest()
if __name__=="__main__":main()
