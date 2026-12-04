"""Bound the free-running clearance between the actual polygonal tooth profiles."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from shapely import Polygon
from shapely.affinity import rotate,translate
from build_drive import tooth_teeth,xy


def contact_ratio(z1,z2,module,internal,profiles,shift,tip_loss=0.):
    phi=math.radians(20)
    dist=(z2-z1 if internal else z1+z2)*module/2
    line=math.sqrt((dist+shift)**2-(dist*math.cos(phi))**2)
    def tangent(z,sign,key):
        R=z*module/2
        h=profiles.get(key,(.72,))[0]*module-tip_loss
        return math.sqrt((R+sign*h)**2-(R*math.cos(phi))**2)
    if internal:
        path=tangent(z1,1,"planet")-max(0,tangent(z2,-1,"ring")-line)
    else:
        path=min(line,tangent(z1,1,"motor"))+min(line,tangent(z2,1,"wheel"))-line
    return path/(math.pi*module*math.cos(phi))


def mesh_pairs(spec,profiles):
    a,b=spec["external_teeth"]
    p,r=spec["internal_teeth"]
    m1,m2=spec["external_module_mm"],spec["internal_module_mm"]
    ratio=spec["compound_per_cam"]
    def gear(z,m,angle,key):return Polygon(tooth_teeth(z,m,False,angle,range(z),profiles.get(key)))
    wheel=gear(b,m1,0.,"wheel")
    motor=Polygon(spec["motor_section_xy_mm"]) if "motor_section_xy_mm" in spec else gear(a,m1,180+180/a,"motor")
    spindle=gear(p,m2,0.,"planet")
    # An entire annulus conservatively extends the finite toothed sector.
    rim=Polygon([xy(6.3,x) for x in np.linspace(0.,360.,721)[:-1]],
                [tooth_teeth(r,m2,True,180/r,range(r),profiles.get("ring"))])
    return (
            ("external",wheel,motor,2.88,ratio,spec["motor_pinion_per_cam"],b,m1),
            ("internal",rim,spindle,4.50,1.,ratio,r,m2))


def check(directory,trial=None,profile_allowance=0.,center_intervals=0):
    spec=json.loads((directory/"gears.json").read_bytes())
    a,b=spec["external_teeth"]
    p,r=spec["internal_teeth"]
    profiles=trial or spec.get("profiles",{})
    rows=[]
    for name,A,B,dist,speed1,speed2,z1,module in mesh_pairs(spec,profiles):
        period=360/abs(speed1*z1)
        def radius(shape):
            return max(math.hypot(*xy) for xy in shape.exterior.coords)
        rate=math.radians(abs(speed1)*radius(A)+abs(speed2)*radius(B))
        shifts=np.linspace(-.040,.040,center_intervals+1) if center_intervals else (-.040,-.025,0.,.025,.040)
        # For every intermediate center, distance can decrease by at most its
        # translation from the nearest sample. Each flank can grow independently.
        center_radius=.040/center_intervals if center_intervals else 0.
        required=2*profile_allowance+center_radius
        for shift in shifts:
            center=dist+shift
            lo=float("inf");min_dist=float("inf");max_pen=0.;stop=0
            stack=[(0.,period)]
            while stack:
                left,right=stack.pop()
                theta=(left+right)/2
                fixed=rotate(A,theta*speed1,origin=(0,0))
                rolling=translate(rotate(B,theta*speed2,origin=(0,0)),xoff=center)
                value=fixed.distance(rolling)
                min_dist=min(min_dist,value)
                bound=value-rate*(right-left)/2
                if bound>max(.001,required+.0006):
                    lo=min(lo,bound)
                elif value==0 and fixed.intersection(rolling).area>1e-9:
                    max_pen=fixed.intersection(rolling).area
                    stop=1
                    break
                elif right-left>period/4096:
                    stack.extend([(left,theta),(theta,right)])
                else:
                    lo=min(lo,bound)
            internal=name=="internal"
            pair=(p,r) if internal else (a,b)
            # The clipped external path is piecewise concave in line of action
            # length, the internal path monotone. Endpoints bound each interval.
            edge_ratios=[contact_ratio(*pair,module,internal,profiles,
                         float(np.clip(shift+side*center_radius,-.040,.040)), profile_allowance) for side in (-1,1)]
            rows.append(dict(mesh=name,center_delta_mm=shift,cam_period_deg=period,
                             continuous_clearance_lower_mm=lo if not stop else "",
                             minimum_sampled_clearance_mm=min_dist,
                             witness_intersection_mm2=max_pen,
                             theoretical_contact_ratio=contact_ratio(*pair,module,internal,profiles,shift),
                             center_interval_radius_mm=center_radius,flank_allowance_each_mm=profile_allowance,
                             clearance_after_allowances_mm=lo-required if not stop else "",
                             theoretical_ratio_with_tip_loss=min(edge_ratios)))
    if trial:return rows
    with (directory/"rolling_clearance.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    for name in ("external","internal"):
        rr=[r for r in rows if r["mesh"]==name]
        print(name, "center samples", len(rr), "max intersection area",max(r["witness_intersection_mm2"] for r in rr),
              "min theoretical ratio with tip loss",min(r["theoretical_ratio_with_tip_loss"] for r in rr))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("drive",type=Path)
    parser.add_argument("--profile-allowance",type=float,default=0.)
    parser.add_argument("--center-intervals",type=int,default=0)
    args=parser.parse_args()
    check(args.drive,profile_allowance=args.profile_allowance,center_intervals=args.center_intervals)
