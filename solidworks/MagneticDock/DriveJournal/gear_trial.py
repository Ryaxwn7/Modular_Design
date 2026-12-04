"""Build the three geared solids for a higher reduction at the two existing centers."""
import argparse
import csv
import hashlib
import json
import shutil
from pathlib import Path

import build_drive as drive
from shapely import Point, Polygon


from check_gear_mesh import contact_ratio


def run(source,output,hub_radius,profiles):
    spec=(13,51,.090,12,87,.120)
    drive.generate(gearset=spec,compound_hub_radius=hub_radius,profiles=profiles)
    names={"ejector_cam_and_sector":"ejector_cam_and_sector",
           "compound_36_12":"compound_51_12","motor_pinion_12":"motor_pinion_13"}
    target=output/"Parts"
    target.mkdir(parents=True,exist_ok=True)
    with (source/"drive.csv").open() as file:rows=list(csv.DictReader(file))
    for row in rows:
        name=row["part"]
        if name not in names:
            shutil.copyfile(source/"Parts"/(name+".step"),target/(name+".step"))
            continue
        new=names[name]
        shape=drive.moved(drive.parts[new][0],dz=drive.FACE)
        solids=drive.TopExp_Explorer(shape,drive.TopAbs_SOLID)
        body=solids.Current();solids.Next()
        if solids.More() or not drive.BRepCheck_Analyzer(body).IsValid():
            raise ValueError("Invalid geared solid: "+new)
        volume,center=drive.metrics(body)
        row.update(part=new,volume_mm3=volume,com_x_mm=center[0],com_y_mm=center[1],com_z_pitch_mm=center[2])
        drive.write_step(target/(new+".step"),[body])
    with (output/"drive.csv").open("w",newline="") as file:
        w=csv.DictWriter(file,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    m,w,m1,p,r,m2=spec
    ratio=w/m*r/p
    report=dict(external_teeth=[m,w],external_module_mm=m1,internal_teeth=[p,r],internal_module_mm=m2,
                compound_per_cam=r/p,motor_pinion_per_cam=-ratio,sector_pitch_radius_mm=r*m2/2,
                compound_hub_radius_mm=hub_radius,
                profiles=profiles,shaft_centers_mm=[(m+w)*m1/2,(r-p)*m2/2],
                minimum_motor_pinion_radial_stock_mm=Polygon(drive.tooth_teeth(m,m1,False,0,range(m),profiles.get("motor"))).exterior.distance(Point(0,0))-.4,
                theoretical_contact_ratios=[contact_ratio(m,w,m1,False,profiles,0),contact_ratio(p,r,m2,True,profiles,0)],
                continuous_capacity_Nmm=min(.013*125*.35,.88)*ratio*.8**2,
                geometry={v:hashlib.sha256((target/(v+".step")).read_bytes()).hexdigest() for v in names.values()})
    (output/"gears.json").write_text(json.dumps(report,indent=2))
    print(report,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--hub-radius",type=float,default=.65)
    p.add_argument("--profiles",type=Path,help="Addendum and dedendum in modules, flank thinning in mm for each gear")
    args=p.parse_args()
    run(args.source,args.output,args.hub_radius,json.loads(args.profiles.read_bytes()) if args.profiles else {})
