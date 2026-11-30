"""Summarize the same-version engineering screens and the deformed single-shoulder overlap."""
import csv
import hashlib
import json
from pathlib import Path

HERE=Path(__file__).resolve().parent


def read(path):
    with path.open(newline="",encoding="utf-8-sig") as f:return list(csv.DictReader(f))


def write(path,rows):
    with path.open("w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)


def confirm_inputs(manifest,paths):
    recorded=json.loads(manifest.read_text())
    for path in paths:
        actual=hashlib.sha256(path.read_bytes()).hexdigest()
        if recorded.get(path.name)!=actual:raise ValueError(f"{manifest.name}: source has changed: {path}")


def run():
    gate=[]
    def screen(item,value,limit,units,source):
        gate.append(dict(item=item,demand=value,screening_limit=limit,units=units,
                         within_screen=value<=limit,source=source))
    port=read(HERE/"port_strength.csv")
    demand=lambda label:max(float(r["upper"]) for r in port if r["metric"]==label and r["case"]=="two_module")
    rotor_allow=json.loads((HERE/"assumptions.json").read_text())["rotor_material"]["yield_MPa"]
    screen("single outer shoulder force",demand("one_stud_tension_N"),64.,"N","port_strength.csv")
    for label in ("stud_vm_upper_MPa","stud_head_root_strip_MPa","receiver_lip_root_strip_MPa",
                  "stop_vm_upper_MPa","stop_bearing_MPa","tray_dog_root_vm_MPa","tray_dog_bearing_MPa","outer_weld_vm_MPa"):
        limit=rotor_allow if label in ("stud_vm_upper_MPa","stud_head_root_strip_MPa") else 828.
        screen(label,demand(label),limit,"MPa","port_strength.csv")
    joint=read(HERE/"bonded_all_attitudes.csv")
    for lab,limit in (("Ti_vm",828.),("CFRP_axial",200.),("CFRP_interlaminar_shear",30.),
                      ("CFRP_transverse_stress_norm",18.),("adhesive_flank_shear_xface",32.),("adhesive_flank_shear_yface",32.),
                      ("adhesive_peel_xface",37.),("adhesive_peel_yface",37.)):
        screen(lab,max(float(r["peak_upper_MPa"]) for r in joint if r["metric"]==lab),limit,"MPa","bonded_all_attitudes.csv")
    for label in ("CFRP_quadratic_index","adhesive_xface_index","adhesive_yface_index"):
        screen(label,max(float(r["peak_upper"]) for r in read(HERE/"joint_interaction.csv") if r["metric"]==label),
               1.,"dimensionless","joint_interaction.csv")
    evidence=HERE/"Qualification/Final"
    geometry=HERE.parent/"Geometry"
    shared=[geometry/"Parts/back_body.step",HERE/"port_strength.csv",*sorted((geometry/"Parts").glob("hub_plug_weld_*.step"))]
    confirm_inputs(HERE/"mesh_inputs.json",shared)
    confirm_inputs(HERE/"bonded_inputs.json",shared+[geometry/"ModifiedTube/lower_tube.step",HERE/"cut_frames.csv",
            HERE/"mass_and_inputs.json",HERE/"assumptions.json",HERE/"tube_material.json"])
    config=json.loads((HERE/"qualification_model.json").read_text())
    confirm_inputs(evidence/"receiver_lip_inputs.json",[HERE/config["cap"],HERE/config["back"],
                               *evidence.glob("*weld*.step")])
    passive=read(evidence/"receiver_lip_mesh.csv")
    proof=read(HERE/"rotor_proof.csv");release=read(HERE/"rotor_release.csv")
    combined=read(HERE/"rotor_combined.csv")
    differential=read(HERE/"rotor_differential.csv")
    active=proof+read(HERE/"rotor_sensitivity.csv")+read(HERE/"rotor_root_refinement.csv")+combined+[
             r for r in differential if float(r["load_N"])==64.]
    if len(proof)!=12 or len(release)<12 or len(combined)<27 or len(passive)!=5 or len(differential)!=12:
        raise ValueError("Incomplete contact position / load direction / clearance coverage")
    if not all(abs(float(r["E_MPa"])-109600.)<1 and r["material"]=="Ti-10V-2Fe-3Al AMS 4984" for r in active):
        raise ValueError("Unmatched rotor material")
    if demand("one_stud_tangential_N")>min(float(r["lateral_bound_N"]) for r in passive):
        raise ValueError("Transverse proof load below design demand")
    for angle in (0,120,240):
        manifest=HERE/f"Qualification/Rotor/combined_{angle}_reference.json"
        confirm_inputs(manifest,[HERE/config["rotor"],HERE/config["cap"],HERE/config["back"],HERE/"assumptions.json"])
    screen("receiver outer lip including arbitrary transverse direction",max(float(r["combined_cap_upper_MPa"]) for r in passive),828.,"MPa","Qualification/Final/receiver_lip_mesh.csv")
    screen("receiver weld and backing under combined single hook",max(float(r["combined_back_weld_upper_MPa"]) for r in passive),828.,"MPa","Qualification/Final/receiver_lip_mesh.csv")
    screen("active hook and rotor",max(float(r["peak_MPa"]) for r in active),rotor_allow,"MPa","rotor_proof/combined/differential/root_refinement/sensitivity.csv")
    envelope={r["feature"]:float(r["worst_margin"]) for r in read(HERE.parent/"Geometry/tolerance_stack.csv")}
    overlaps=[]
    for ang in (0.,120.,240.):
        a=[r for r in active if float(r["orientation_deg"])==ang]
        # Identical heads may face different clock positions. Cross all three opposing
        # contact sets instead of assuming that equal clock labels always pair.
        for clk in (0.,120.,240.):
            p=[r for r in passive if float(r["clock_offset_deg"])==clk]
            dw=min(float(r.get("outer_stud_radial_absolute_min_mm") or r["outer_stud_radial_min_mm"]) for r in a)
            dl=max(float(r["combined_outer_radial_upper_mm"]) for r in p)
            overlap=envelope["Outer lip radial overlap"]+dw-dl
            overlaps.append(dict(active_location_deg=ang,opposing_location_deg=clk,
                         unstrained_worst_overlap_mm=envelope["Outer lip radial overlap"],
                         active_outer_edge_min_dr_mm=dw,passive_outer_lip_max_dr_mm=dl,
                         deformed_worst_overlap_mm=overlap,required_pressure_width_mm=.055,residual_mm=overlap-.055))
    write(HERE/"deformed_overlap.csv",overlaps)
    screen("pressure width divided by minimum available deformed overlap",
           .055/min(r["deformed_worst_overlap_mm"] for r in overlaps),1.,"dimensionless","deformed_overlap.csv")
    write(HERE/"qualification.csv",gate)
    print(f"{sum(r['within_screen'] for r in gate)}/{len(gate)} engineering screens")
    if any(not r["within_screen"] for r in gate):
        raise SystemExit("Exceeded engineering screen: "+", ".join(r["item"] for r in gate if not r["within_screen"]))


if __name__=="__main__":run()
