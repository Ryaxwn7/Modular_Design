"""Bound free reversal before the two sets of manufactured tooth flanks meet."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from shapely import Polygon
from shapely.affinity import rotate, translate
from check_gear_mesh import mesh_pairs


def witness_bound(pair,angle,flank_loss=.006,nphase=64,ncenter=16):
    name,large,small,center,large_speed,small_speed,teeth,_=pair
    period=360/abs(large_speed*teeth)
    def motion(shape,speed):
        radius=max(math.hypot(*p) for p in shape.exterior.coords)
        return radius*math.radians(abs(speed)*period/(2*nphase))
    big_depth=flank_loss+motion(large,large_speed)
    small_depth=flank_loss+motion(small,small_speed)+.040/ncenter
    # Insets locate a witness only. Distances to the actual unbuffered tooth
    # boundaries below certify that this point survives both shape and pose errors.
    inset_big=large.buffer(-big_depth-.00002)
    inset_small=small.buffer(-small_depth-.00002)
    limit=math.tan(math.radians(3.5))
    sector_window=Polygon([(0,0),(7,-7*limit),(7,7*limit)])
    worst=float("inf")
    for i in range(nphase):
        theta=(i+.5)*period/nphase
        big=rotate(large,theta*large_speed,origin=(0,0))
        inner=rotate(inset_big,theta*large_speed,origin=(0,0))
        # Witnesses in this window remain on actual sector teeth for the
        # entire -45 to +56 degree cam stroke (local polar angle 12-cam +/-3.5).
        if name=="internal":inner=inner.intersection(sector_window)
        for sign in (-1,1):
            roll=theta*small_speed+sign*angle
            pin=rotate(small,roll,origin=(0,0))
            core=rotate(inset_small,roll,origin=(0,0))
            for j in range(ncenter):
                dx=center-.040+(j+.5)*.080/ncenter
                cross=inner.intersection(translate(core,xoff=dx))
                if cross.is_empty:return None
                pt=cross.representative_point()
                local=translate(pt,xoff=-dx)
                reserve=min(big.boundary.distance(pt)-big_depth,pin.boundary.distance(local)-small_depth)
                if reserve<=0 or not big.contains(pt) or not pin.contains(local):return None
                worst=min(worst,reserve)
    return dict(pinion_angle_each_side_deg=angle,cam_reversal_upper_deg=2*angle/abs(small_speed),
                minimum_interior_witness_reserve_mm=worst,phase_intervals=nphase,center_intervals=ncenter)


def main(directory):
    gear_file=directory/"gears.json"
    spec=json.loads(gear_file.read_bytes())
    data={}
    for pair in mesh_pairs(spec,spec["profiles"]):
        for delta in np.arange(3.,14.1,.5):
            result=witness_bound(pair,delta)
            if result:
                data[pair[0]]=result
                print(pair[0],result,flush=True)
                break
        else:raise ValueError("No two-sided flank encounter bound for "+pair[0])
    reducer=4/abs(spec["motor_pinion_per_cam"])
    report=dict(meshes=data,upstream_reducer_backlash_assumed_deg=4.,upstream_at_cam_deg=reducer,
                total_cam_reversal_upper_deg=reducer+sum(r["cam_reversal_upper_deg"] for r in data.values()),
                radial_center_error_mm=.040,contour_loss_each_mm=.006,cam_stroke_deg=[-45,56],
                internal_witness_window_half_deg=3.5,gear_sha256=hashlib.sha256(gear_file.read_bytes()).hexdigest())
    (directory/"reversal.json").write_text(json.dumps(report,indent=2))
    print("total reversal at cam including reducer",report["total_cam_reversal_upper_deg"])


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("drive",type=Path)
    main(parser.parse_args().drive)
