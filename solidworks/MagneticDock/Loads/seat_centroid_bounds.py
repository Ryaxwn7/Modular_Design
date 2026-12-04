"""Bound three-seat reactions over admissible bearing centroids and all gravity directions."""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path

import numpy as np
from hook_wrenches import reactions


def sector_vertices(low, high, half_angle):
    angles=np.linspace(-half_angle,half_angle,9)
    directions=np.column_stack([np.cos(angles),np.sin(angles)])
    # The chord at the inner radius and circumscribed outer chords enclose
    # the curved sector, including points between the sampled radial lines.
    return np.vstack([low*directions[0],high*directions/math.cos((angles[1]-angles[0])/2),
                      low*directions[-1]])


def run(folder,low,high,half_angle):
    cfg=json.loads((folder/"candidate_assumptions.json").read_bytes())
    com=json.loads((folder/"mass_and_inputs.json").read_bytes())["active_passive_com_shift_bound_mm"]
    locked=cfg["locked_tray_deg"]
    angles=np.deg2rad(locked+np.arange(3)*120)
    base=sector_vertices(low,high,math.radians(half_angle))
    polygons=[base@np.array([[np.cos(a),np.sin(a)],[-np.sin(a),np.cos(a)]]) for a in angles]
    xy=np.array(list(itertools.product(*polygons)))
    matrix=np.stack([np.ones_like(xy[:,:,0]),xy[:,:,1],-xy[:,:,0]],axis=1)
    if np.min(np.linalg.det(matrix))<=0:
        raise ValueError("Seat triangles exchange orientation within the geometric enclosure")
    inv=np.linalg.inv(matrix)
    # For fixed gravity each reaction is a ratio of determinants, affine
    # separately in each seat. With positive denominator its extrema occur
    # at vertices of each convex polygon. Maximizing over gravity commutes
    # with maximizing over the finite set of enclosing triangles.
    guides=cfg["worst_dimensions_mm"]["stud_circle_min"]*np.column_stack([np.cos(angles),np.sin(angles)])
    rows=[]
    with (folder/"cut_frames.csv").open() as stream:
        for cut in csv.DictReader(stream):
            if cut["case"]!="two_module":
                continue
            arm=np.array([float(cut[k+"_mm"]) for k in ("cx","cy","cz")])
            gravity=np.eye(3)*float(cut["weight_factored_N"])
            moments=np.cross(arm,gravity)
            normals=inv@np.vstack([gravity[:,2],moments[:,0],moments[:,1]])
            for site in range(3):
                trans=np.array([reactions(f,m,guides,site)[site,1:] for f,m in zip(gravity,moments)]).T
                dirs=[("axial",1.,np.zeros(2))]
                for angle in range(0,360,45):
                    a=math.radians(angle)
                    dirs.append((f"axial_plus_shear_{angle}",1/64,np.array([math.cos(a),math.sin(a)])/5.4))
                for criterion,k,s in dirs:
                    coefficients=k*normals[:,site]+s@trans
                    magnitude=np.linalg.norm(coefficients,axis=1)
                    j=np.argmax(magnitude)
                    direction=coefficients[j]/magnitude[j]
                    f=direction@gravity;m=direction@moments
                    z=normals[j]@direction
                    if not np.allclose(matrix[j]@z,[f[2],m[0],m[1]]):
                        raise ValueError("Recovered forces do not balance the same wrench")
                    # This separate bound covers COM motion for the axial term.
                    axial_upper=np.max(np.linalg.norm(normals[:,site],axis=1)+
                                       np.linalg.norm(inv[:,site,1:],axis=1)*com*gravity[0,0])
                    rows.append(dict(port=cut["port"],side=cut["side"],site_deg=site*120,
                        criterion=criterion,score=magnitude[j],axial_N=z[site],
                        radial_N=trans[0]@direction,tangential_N=trans[1]@direction,
                        axial_enclosure_with_COM_N=axial_upper,**dict(zip(("Fx_N","Fy_N","Fz_N"),f)),
                        **dict(zip(("Mx_Nmm","My_Nmm","Mz_Nmm"),m)),
                        **{f"seat_{i}_{axis}_mm":xy[j,i,c] for i in range(3) for c,axis in enumerate("xy")}))
    if len(rows)!=432:
        raise ValueError("Expected 16 port frames, three seats and nine signed objectives")
    with (folder/"seat_centroid_bounds.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
    (folder/"seat_centroid_bounds.json").write_text(json.dumps(dict(radius_mm=[low,high],half_angle_deg=half_angle,
        triangle_count=len(xy),com_uncertainty_mm=com,peak_axial_with_COM_N=max(r["axial_enclosure_with_COM_N"] for r in rows),
        scope="Three signed axial seats on the enclosed shoulder sectors, first-guide in-plane path at the inherited stud circle. This broad bound also permits independent extreme edge centroids."),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("--radii",nargs=2,type=float,default=[4.12,5.95])
    p.add_argument("--half-angle",type=float,default=14.)
    args=p.parse_args()
    run(args.folder,*args.radii,args.half_angle)
