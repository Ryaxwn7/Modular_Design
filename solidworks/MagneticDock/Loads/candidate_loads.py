"""Calculate the candidate mass and four interface wrenches from its actual CAD solids."""
import argparse
import csv
import hashlib
import json
import sys
from pathlib import Path

import analyze
from analyze import GEO,HERE
sys.path.insert(0,str(GEO))
from build_heads import metrics, read_servo


def run(rotor,cap,output,use_mp,drive=GEO.parent/"DriveJournal",model=None,key_allowance=None):
    output.mkdir(parents=True,exist_ok=True)
    broad=HERE/"Qualification"/"BroadFit"
    sources={"lift_rotor":rotor,"receiver_plate":cap,"back_body":broad/"broadfit26_back_body.step"}
    for name in ["rim_laser_weld"]+["hub_plug_weld_"+str(i) for i in range(1,7)]:
        sources[name]=next(broad.glob("*_"+name+".step"))
    if model:
        config=json.loads(model.read_bytes())
        if (HERE/config["cap"]).resolve()!=cap.resolve():
            raise ValueError("The mass model and the nominal receiver must match")
        if "nominal_back" in config:
            sources["back_body"]=HERE/config["nominal_back"]
            sources["rim_laser_weld"]=HERE/config["rim_laser_weld"]
    for i in range(1,4):
        name="outer_follower_"+str(i)
        sources[name]=broad/("journalpeg26_"+name+".step")
    with (GEO/"geometry.csv").open(encoding="utf-8-sig") as f:
        parts=list(csv.DictReader(f))
    for row in parts:
        if row["part"] in sources:
            shape=read_servo(sources[row["part"]])[0]
            v,c=metrics(shape)
            row.update(volume_mm3=v,com_x_mm=c[0],com_y_mm=c[1],com_z_pitch_mm=c[2])
        if row["part"]=="lift_rotor":
            row["material_basis"]="mp35n" if use_mp else "ti1023"
        if row["part"]=="receiver_plate":
            row["material_basis"]="ti1023"
    geometry=output/"candidate_geometry.csv"
    with geometry.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=parts[0]);w.writeheader();w.writerows(parts)
    assumptions=json.loads((HERE/"assumptions.json").read_bytes())
    if key_allowance is not None:
        depth=output.parent/"torque_key_depth.json"
        measured=json.loads(depth.read_bytes())
        for part in (rotor,cap):
            if measured["inputs"][part.name]!=hashlib.sha256(part.read_bytes()).hexdigest():
                raise ValueError("The measured torque keys belong to another candidate")
        minimum=measured["measured_minimum_mm"]-key_allowance
        if key_allowance<0. or minimum<=0.:
            raise ValueError("No guaranteed torque-key engagement at this allowance")
        assumptions["worst_dimensions_mm"]["dog_depth_min"]=minimum
        assumptions["torque_key_fit"]=dict(source_sha256=hashlib.sha256(depth.read_bytes()).hexdigest(),
            measured_minimum_mm=measured["measured_minimum_mm"],assumed_axial_allowance_mm=key_allowance)
    if use_mp:
        alloy=json.loads((HERE/"rotor_alloy_comparison.json").read_bytes())
        assumptions["density_g_cm3"]["mp35n"]=alloy["density_kg_m3"]/1000.
        assumptions["rotor_material"]=dict(name=alloy["name"],E_MPa=alloy["E_MPa"],
            nu=alloy["E_MPa"]/(2*alloy["G_MPa"])-1,yield_MPa=alloy["minimum_yield_MPa"])
    settings=output/"candidate_assumptions.json"
    settings.write_text(json.dumps(assumptions,indent=2))
    with (drive/"drive.csv").open() as f:
        for row in csv.DictReader(f):
            p=drive/"Parts"/(row["part"]+".step")
            sources[row["part"]]=p
            body=read_servo(p)[0]
            volume,center=metrics(body)
            if abs(volume-float(row["volume_mm3"]))>.004 or any(
                abs(float(row[k])-v)>.002 for k,v in zip(("com_x_mm","com_y_mm","com_z_pitch_mm"),center)):
                raise ValueError("Drive inventory does not match "+p.name)
    (output/"cad_inputs.json").write_text(json.dumps({n:dict(path=p.resolve().relative_to(HERE.parents[0]).as_posix(),
        sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for n,p in sources.items()},indent=2))
    analyze.run(geometry,drive/"drive.csv",settings,output)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("rotor","cap","output"):
        p.add_argument("--"+name,type=Path,required=True)
    p.add_argument("--mp35n",action="store_true")
    p.add_argument("--drive",type=Path,default=GEO.parent/"DriveJournal")
    p.add_argument("--model",type=Path,help="Include this variant's nominal backing and fusion root")
    p.add_argument("--key-allowance",type=float,help="Subtract this axial tolerance in mm from the shallowest measured key flank")
    a=p.parse_args()
    run(a.rotor,a.cap,a.output,a.mp35n,a.drive,a.model,a.key_allowance)
