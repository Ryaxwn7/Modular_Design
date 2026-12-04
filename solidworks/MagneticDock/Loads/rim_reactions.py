"""Screen unilateral axial load paths between the cap front faces and three engaged hooks."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import linprog
from hook_wrenches import reactions


def read_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def axial_rows(xy):
    return np.column_stack([np.ones(len(xy)),xy[:,1],-xy[:,0]])


def screen(folder,study,seating,jaw_table=None):
    footprints=folder.parent/"compression_rim.csv"
    wrenches=folder/"seat_centroid_bounds.csv"
    cfg=folder/"candidate_assumptions.json"
    cells=study/"contact_cells.csv"
    outputs=[footprints,wrenches,cfg,cells,seating]
    if jaw_table:
        outputs.append(jaw_table)
    digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    hashes={p.name:digest(p) for p in outputs}
    settings=json.loads(cfg.read_bytes())
    loaded=json.loads(seating.read_bytes())["loaded_seating"]
    axial_gap=loaded["face_gap_mm"]
    lift=loaded.get("lift_mm",.83)
    flat=[r for r in read_csv(cells) if r["profile"]=="flat"]
    centroid=np.average([[float(r[k]) for k in ("x","y")] for r in flat],axis=0,
                        weights=[float(r["axial_N"]) for r in flat])
    angles=np.deg2rad(np.arange(3)*120+settings["locked_tray_deg"])
    cs,sn=np.cos(angles),np.sin(angles)
    hook=np.column_stack([cs*centroid[0]-sn*centroid[1],sn*centroid[0]+cs*centroid[1]])
    guides=settings["worst_dimensions_mm"]["stud_circle_min"]*np.column_stack((cs,sn))
    rims=read_csv(footprints)
    moving_pads=read_csv(jaw_table) if jaw_table else []
    records=[]
    load_cases=read_csv(wrenches)
    for radius in (6.15,6.25,6.35):
        for clock in (60,180,300):
            pads=[r for r in rims if float(r["radius_mm"])==radius and int(r["clock_deg"])==clock
                  and float(r["guaranteed_disk_radius_mm"])>=.05]
            if len(pads)<3:
                continue
            face=np.array([[float(r["x_mm"]),float(r["y_mm"])] for r in pads])
            constraints=np.vstack([axial_rows(hook),-axial_rows(face)])
            gaps=np.r_[np.full(3,axial_gap),np.zeros(len(face))]
            jaws=[r for r in moving_pads if int(r["clock_deg"])==clock and int(r["offset_sign"])==0]
            if jaw_table:
                if len(jaws)!=3:
                    raise ValueError("Expected all three measured moving compression lands")
                jaw_xy=np.array([[float(r["x_mm"]),float(r["y_mm"])] for r in jaws])
                jaw_gap=[lift+float(r["rotor_top_z_mm"])-float(r["face_datum_mm"]) for r in jaws]
                constraints=np.vstack([constraints,-axial_rows(jaw_xy)])
                gaps=np.r_[gaps,-np.array(jaw_gap)]
            # Rigid approach at three hook centroids and finite verified face sites.
            # The actual sleeve, guide, and rim flexibilities must be checked separately.
            for wrench in load_cases:
                if wrench["side"].startswith("opposing_") and int(wrench["side"].split("_")[1])!=clock:
                    continue
                f=np.array([float(wrench["F"+axis+"_N"]) for axis in "xyz"])
                m=np.array([float(wrench["M"+axis+"_Nmm"]) for axis in "xyz"])
                site=int(wrench["site_deg"])//120
                shear=reactions(f,m,guides,site)[site,1:]
                generalized=np.r_[f[2],m[:2]]
                sol=linprog(-generalized,A_ub=constraints,b_ub=gaps,bounds=(None,None),method="highs")
                if not sol.success:
                    raise ValueError(sol.message)
                forces=-sol.ineqlin.marginals
                if (np.max(abs(constraints.T@forces-generalized))>1e-6 or np.min(forces)<-1e-7
                        or abs(forces@sol.ineqlin.residual)>1e-6):
                    raise ValueError("Unbalanced contact or finite force at an open constraint")
                dz,rx,ry=sol.x
                rec=dict(port=wrench["port"],side=wrench["side"],clock_deg=clock,rim_radius_mm=radius,
                    site_deg=wrench["site_deg"],criterion=wrench["criterion"],selected_hook_N=forces[site],
                    hook0_N=forces[0],hook120_N=forces[1],hook240_N=forces[2],
                    compression_sum_N=sum(forces[3:]),closed_rim_points=int(np.count_nonzero(forces[3:3+len(face)]>1e-6)),
                    moving_jaw_total_N=forces[3+len(face):].sum(),
                    radial_N=shear[0],tangential_N=shear[1],center_opening_mm=dz,slope_x_rad=rx,slope_y_rad=ry,
                    tilt_deg=np.rad2deg(np.arctan(np.hypot(rx,ry))))
                rec.update({k:wrench[k] for k in ("Fx_N","Fy_N","Fz_N","Mx_Nmm","My_Nmm","Mz_Nmm")})
                for jaw,reaction in zip(jaws,forces[3+len(face):],strict=True):
                    rec[f"jaw{jaw['site_deg']}_N"]=float(reaction)
                records.append(rec)
    if not records or any(hashes[p.name]!=digest(p) for p in outputs):
        raise ValueError("No supported orientation or source files changed during the screen")
    with (folder/"rim_reactions.csv").open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=records[0])
        writer.writeheader()
        writer.writerows(records)
    worst=max(records,key=lambda r:r["selected_hook_N"])
    compression=max(records,key=lambda r:max((r.get(f"jaw{a}_N",0.) for a in (0,120,240))))
    (folder/"rim_reactions.json").write_text(json.dumps(dict(worst_selected_hook=worst,
        worst_compression_jaw_witness=compression if moving_pads else None,
        largest_tilt_deg=max(r["tilt_deg"] for r in records),cases=len(records),
        hook_centroid_local_mm=centroid.tolist(),measured_seat_gap_mm=axial_gap,loaded_lift_mm=lift,inputs=hashes,
        scope="Rigid axial contact diagnostic at sampled finite face sites and one measured hook centroid. "
              "Uses concurrent six-component load witnesses. Excludes elastic seat redistribution, tilt interference, "
              "independent fit errors and additional compression surfaces; cannot qualify hook capacity."),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("folder","study","seating"):
        p.add_argument(key,type=Path)
    p.add_argument("--jaw-table",type=Path)
    a=p.parse_args()
    screen(a.folder,a.study,a.seating,a.jaw_table)
