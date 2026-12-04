"""Remove the replaced OEM drive-side retaining screw at each original R29 module placement."""
import csv
import hashlib
import json
import sys
from itertools import product
from pathlib import Path

import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Iterator

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
sys.path.insert(0,str(OUT.parent/"cad"))
import design as cad


def children(s):
    it=TopoDS_Iterator(s);result=[]
    while it.More():result.append(it.Value());it.Next()
    return result


def signature(body):
    p=GProp_GProps(); BRepGProp.SurfaceProperties_s(body,p)
    v,com=cad.metrics(body)
    return np.r_[cad.bounds(body),com,v,p.Mass()]


def matrix(s):
    tr=s.Location().Transformation()
    return [[tr.Value(i,j) for j in range(1,5)] for i in range(1,4)]


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def sector(cartridge,plug):
    pivot=np.array([0.,0.,20.6]);best=floor=1e6
    for i,s in cartridge+[(109,plug)]:
        bounds=cad.bounds(s);pts=np.array(list(product(*zip(bounds[:3],bounds[3:]))));v=pts-pivot
        active=88<=i<=97
        pad=2*np.linalg.norm(v[:,[0,2]],axis=1).max()*np.sin(np.deg2rad(.125)) if active else 0.
        for q in np.arange(-120.,120.01,.5) if active else [0.]:
            c=np.cos(np.deg2rad(q));a=np.sin(np.deg2rad(q));p=v@np.array([[c,0,-a],[0,1,0],[a,0,c]])+pivot
            gap=(np.sqrt(2)*(70.+p[:,2])-np.linalg.norm(p[:,:2],axis=1))/np.sqrt(3.)
            best=min(best,float(gap.min()-pad))
            if not 98<=i<=103:floor=min(floor,float(p[:,2].min()+45.-pad))
    return best,floor


def main():
    src=ROOT/"R29_N20/four_leg_N20.step";bench_path=ROOT/"R29_N20/bench_N20.step"
    root=cad.read(src);old=children(root)
    assert len(old)==5 and len(cad.solids(old[0]))==1
    bench=cad.solids(cad.read(bench_path));assert len(bench)==109
    removed_signature=signature(bench[68]); assert np.allclose(removed_signature[[1,4]],[9.20,15.10],atol=.002)
    local=cad.solids(old[1].Located(TopLoc_Location()));assert len(local)==108
    assert np.allclose(signature(local[68]),removed_signature,rtol=0.,atol=2.e-4)
    shell=cad.group([p for i,p in enumerate(local) if i!=68])
    assembly=cad.group([old[0],*[shell.Located(node.Location()) for node in old[1:]]]);target=OUT/"four_leg_datum_corrected.step"
    if "--verify-existing" not in sys.argv:cad.write(target,assembly)
    newroot=cad.read(target);new=children(newroot)
    assert len(new)==5 and len(cad.solids(newroot))==429
    ref=[cad.solids(s) for s in old];result=[cad.solids(s) for s in new]
    rows=[];errors=[];drop=[]
    for leg in range(5):
        if leg:
            assert len(ref[leg])==108 and len(result[leg])==107
            assert np.allclose(matrix(old[leg]),matrix(new[leg]),rtol=0.,atol=2.e-8)
            measured=signature(ref[leg][68]);expected=signature(bench[68].Moved(old[leg].Location()))
            assert np.allclose(measured,expected,rtol=0.,atol=2.e-4),(leg,measured,expected)
            drop.append(dict(leg=leg,original_flat_index=1+108*(leg-1)+68,cartridge_index=68,position_mm=measured[6:9].tolist(),volume_mm3=measured[9],area_mm2=measured[10],module_transform=matrix(old[leg])))
        remaining=[(i,s) for i,s in enumerate(ref[leg]) if not leg or i!=68]
        for new_idx,((old_idx,s),t) in enumerate(zip(remaining,result[leg],strict=True)):
            err=abs(signature(s)-signature(t));assert err[:9].max()<2e-5 and err[9]<2e-4 and err[10]<2e-3,(leg,old_idx,err)
            vals=[float(err[:6].max()),float(err[6:9].max()),float(err[9]),float(err[10])];errors.append(vals);rows.append([leg,old_idx,new_idx,*vals])
    with (OUT/"retained_parts.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow(["leg_0_is_chassis","original_module_index","new_module_index","max_bbox_mm","max_com_mm","volume_error_mm3","area_error_mm2"]);w.writerows(rows)
    published=json.loads((ROOT/"R29_N20/four_leg_verified.json").read_bytes());bounds=cad.bounds(newroot)
    assert np.allclose(bounds,published["neutral_robot_bounds_mm"],rtol=0.,atol=6e-5)
    full=[(i,s) for i,s in enumerate(bench) if i not in (68,100)]
    clearance,plane=sector(full,cad.read(ROOT/"R29_N20/plug_service_space.step"))
    assert clearance>=published["minimum_cartridge_to_sector_boundary_mm"]-.0001 and plane>=published["minimum_leg_or_service_to_housing_plane_mm_excluding_mount_posts"]-.0001
    report=dict(model_sha256=sha(target),source_model_sha256=sha(src),source_bench_sha256=sha(bench_path),removed=drop,retained_solids=len(rows),component_extrema_error=np.max(errors,axis=0).tolist(),
        component_extrema_units=["bounds_mm","centroid_mm","volume_mm3","surface_area_mm2"],neutral_bounds_mm=bounds.tolist(),neutral_size_mm=(bounds[3:]-bounds[:3]).tolist(),yaw_deg="all",pitch_deg=[-120,120],
        pitch_step_deg=.5,sector_boundary_lower_mm=clearance,inter_leg_lower_mm=2*clearance,foot_or_service_to_housing_plane_lower_mm=plane)
    (OUT/"verification.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":main()
