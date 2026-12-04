"""Quantify actual occupied envelopes separately from the centered robot sphere."""
import csv
import argparse
import json
from pathlib import Path
import numpy as np
from envelope import HERE, vertices, candidate_paths
from build_heads import FACE, cylinder, read_servo, WORK
from check_stroke import active,drive_manifest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps


def main(candidate=None,output=None):
    if candidate and not output:raise ValueError("Choose a candidate result path")
    replacement=candidate_paths(candidate)
    rows=[]
    shaft = cylinder((0, 0, -60), (0, 0, 1), 6.85, 120)
    old_zone = cylinder((0, 0, 44.5), (0, 0, 1), 6.85, FACE - 44.5)
    def volume(shape):
        gp = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, gp, True)
        return max(0., gp.Mass())
    def clipped(shape, zone, total):
        op = BRepAlgoAPI_Common(shape, zone)
        if not op.IsDone():
            raise RuntimeError("Foot-envelope intersection failed")
        value = volume(op.Shape())
        if value > total + 1e-4:
            raise ValueError("Intersection exceeds part volume")
        return min(value, total)
    def add(origin,name,path):
        sh=read_servo(path)[0];vs=np.array(list(vertices(sh)))
        total=volume(sh)
        x,y,z=vs.T
        inside=clipped(sh,shaft,total)
        old=clipped(sh,old_zone,total)
        rows.append([origin,name,total,np.hypot(x,y).max(),x.min(),x.max(),y.min(),y.max(),z.min(),z.max(),
                     inside,total-inside,old])
    add("datum","datum_foot",WORK/"swarm-bots/runs/mechanical_design_300g/r23_first_article/foot/datum_foot.step")
    drive=drive_manifest(json.loads(candidate.read_bytes()) if candidate else None)
    for manifest in (HERE.parent/"Geometry/geometry.csv",drive,HERE.parent/"Electronics/electronics.csv"):
        for r in csv.DictReader(manifest.open()):
            if active(r["group"],0.):
                name=r["part"]
                add("Drive" if manifest==drive else manifest.parent.name,name,
                    replacement.get(name,manifest.parent/"Parts"/(name+".step")))
    bus=HERE.parent/"Electronics"
    for r in csv.DictReader((bus/"pitch_bus.csv").open()):
        if r["group"] in ("bus_neutral","bus_pitch","bus_yaw"):
            add("PitchBus",r["part"],bus/"BusParts"/(r["part"]+".step"))
    with (output or HERE/"package_occupancy.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow("group part enclosed_or_material_volume_mm3 max_radius_about_port_mm xmin xmax ymin ymax zmin_pitch_mm zmax_pitch_mm volume_inside_OD13p70_mm3 volume_outside_OD13p70_mm3 volume_inside_original_axial_cylinder_mm3".split());w.writerows(rows)
    for group in ("datum","Geometry","Drive","Electronics","PitchBus"):
        group_rows=[r for r in rows if r[0]==group]
        print(group, "total / outside diameter / inside original axial cylinder", 
              [round(sum(r[i] for r in group_rows),3) for i in (2,11,12)], max(group_rows,key=lambda r:r[3])[:4])
    if candidate:return
    geometry=HERE.parent/"Geometry"
    density=json.loads((HERE.parent/"Loads/assumptions.json").read_bytes())["density_g_cm3"]
    with (HERE/"core_variants.csv").open("w",newline="") as f:
        writer=csv.writer(f)
        writer.writerow(("core_source","lock_angle_deg","core_items","core_material_mm3","core_mass_g"))
        for folder in (geometry/"Comparison22_5",geometry):
            manifest=list(csv.DictReader((folder/"geometry.csv").open()))
            vol=sum(float(r["volume_mm3"]) for r in manifest)
            mass=sum(float(r["volume_mm3"])*density[r["material_basis"]]/1000 for r in manifest)
            locked=next(p for p in json.loads((folder/"poses.json").read_bytes()) if p["name"]=="Locked")
            writer.writerow((folder.name,locked["active_tray_rot_deg"],len(manifest),vol,mass))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--candidate",type=Path)
    parser.add_argument("--output",type=Path)
    args=parser.parse_args()
    main(args.candidate,args.output)
