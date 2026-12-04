"""Signed three-seat load cases from one factored gravity vector per interface."""
import argparse
import csv
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np


def reactions(force, moment, xy, first):
    radius = np.linalg.norm(xy[0])
    tangent = xy[:, ::-1]*[-1.,1.]/radius
    z = force[2]/3 + 2*(moment[0]*xy[:,1]-moment[1]*xy[:,0])/(3*radius**2)
    shear = np.zeros((3,2))
    if first is None:
        shear[:] = force[:2]/3
    else:
        shear[first] = force[:2]
    torque_left = moment[2]-np.sum(xy[:,0]*shear[:,1]-xy[:,1]*shear[:,0])
    shear += torque_left*tangent/(3*radius)
    forces = np.column_stack((shear,z))
    offsets = np.column_stack((xy,np.zeros(3)))
    if not (np.allclose(forces.sum(axis=0),force) and
            np.allclose(np.cross(offsets,forces).sum(axis=0),moment)):
        raise ValueError("Seat forces do not balance the interface wrench")
    radial = xy/radius
    return np.column_stack((z,(shear*radial).sum(axis=1),(shear*tangent).sum(axis=1)))


def run(folder):
    cuts = folder/"cut_frames.csv"
    settings = folder/"candidate_assumptions.json"
    config = json.loads(settings.read_bytes())
    radius = config["worst_dimensions_mm"]["stud_circle_min"]
    clock = config["locked_tray_deg"]
    angles = np.deg2rad(clock+np.arange(3)*120)
    xy = radius*np.column_stack((np.cos(angles),np.sin(angles)))
    rows = []
    with cuts.open() as f:
        frames = [row for row in csv.DictReader(f) if row["case"]=="two_module"]
    # For each signed projection the maximizing gravity direction is the
    # normalized transpose of its linear force map, exactly on the sphere.
    directions = [("axial",np.array([1.,0.,0.]))]
    for az in range(0,360,45):
        theta = np.deg2rad(az)
        directions.append((f"axial_plus_shear_{az}",np.array([1/64,np.cos(theta)/5.4,np.sin(theta)/5.4])))
    for cut in frames:
        arm = np.array([float(cut[k+"_mm"]) for k in ("cx","cy","cz")])
        weight = float(cut["weight_factored_N"])
        for site in range(3):
            # All transverse force at the selected guide is an alternate load
            # path. Each model balances the remaining twist with a pure couple.
            for label,first in (("shared",None),("first_guide",site)):
                mapping = np.column_stack([reactions(f,np.cross(arm,f),xy,first)[site] for f in np.eye(3)])
                for name,direction in directions:
                    signed = direction@mapping
                    force = weight*signed/np.linalg.norm(signed)
                    moment = np.cross(arm,force)
                    axial,radial,tangential = reactions(force,moment,xy,first)[site]
                    rows.append(dict(port=cut["port"],side=cut["side"],site_deg=120*site,
                        shear_path=label,criterion=name,
                        **dict(zip(("Fx_N","Fy_N","Fz_N"),force)),
                        **dict(zip(("Mx_Nmm","My_Nmm","Mz_Nmm"),moment)),
                        axial_N=axial,radial_N=radial,tangential_N=tangential,
                        score=direction@np.array([axial,radial,tangential])))
    if len(frames)!=16:
        raise ValueError("Expected four ports in entering and three opposing clock frames")
    with (folder/"hook_wrenches.csv").open("w",newline="") as stream:
        writer = csv.DictWriter(stream,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    (folder/"hook_wrenches.json").write_text(json.dumps(dict(
        rows=len(rows),seat_radius_mm=radius,locked_angle_deg=clock,
        scope="Nominal COM, signed axial seats including face compression. Shared and first-guide in-plane paths. Separate clearance redistribution and COM tolerance proofs still apply.",
        inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (settings,cuts,Path(__file__))}),indent=2))


def solve_witness(folder, reference, output, site, criterion):
    source=folder/"hook_wrenches.csv"
    with source.open() as stream:
        row=max((r for r in csv.DictReader(stream) if int(r["site_deg"])==site and r["criterion"]==criterion),
                key=lambda r:float(r["score"]))
    settings=json.loads(reference.read_bytes())
    if float(row["axial_N"])<=0:
        raise ValueError("The selected hook must be in tension")
    output.mkdir(exist_ok=True,parents=True)
    args=[sys.executable,str(Path(__file__).with_name("mating_contact.py"))]
    for key in ("model","formed_rotor","mesh","face_mesh","radial_cells","arc_cells","radial_offset",
                "tangential_offset","roll","master_side","rotor_alloy"):
        args.extend(["--"+key.replace("_","-"),str(settings[key])])
    if settings.get("land_step"):
        args.extend(["--land-step",str(settings["land_step"])])
    for key in ("beta_cap","distributed_stops","vertex_stress"):
        if not settings[key]:
            raise ValueError("Reference must include "+key)
        args.append("--"+key.replace("_","-"))
    args+=["--output",str(output),"--active-site",str(site),"--passive-site",str(site),"--load",row["axial_N"],
           "--shear-xy",row["radial_N"],row["tangential_N"]]
    (output/"selected_wrench.json").write_text(json.dumps(dict(wrench=row,
        inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (source,reference,Path(__file__))}),indent=2))
    subprocess.run(args,check=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("load_directory",type=Path)
    parser.add_argument("--reference",type=Path,help="Use the reference contact geometry to solve a signed six-component witness")
    parser.add_argument("--site",type=int,choices=(0,120,240),default=240)
    parser.add_argument("--criterion",default="axial")
    parser.add_argument("--output",type=Path)
    args=parser.parse_args()
    if args.reference:
        if not args.output:
            parser.error("--reference requires --output")
        solve_witness(args.load_directory,args.reference,args.output,args.site,args.criterion)
    else:
        run(args.load_directory)
