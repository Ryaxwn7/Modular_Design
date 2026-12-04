"""Check B-rep fit, insertion and a conservative continuous Yaw/Pitch clearance bound."""
import csv
from itertools import product

import numpy as np

from build import OUT, OE, R29, PIVOT, OFFSET, cad, translated, write_json, fork, digest


def common(a,b):
    op=cad.BRepAlgoAPI_Common(a,b)
    assert op.IsDone()
    return abs(cad.metrics(op.Shape())[0])


def intersections(first,second):
    hits=[];booleans=0
    for n,s,b in first:
        for m,t,c in second:
            if min(np.minimum(b[3:],c[3:])-np.maximum(b[:3],c[:3]))<1.e-6:
                continue
            booleans+=1
            vol=common(s,t)
            if vol>2.e-6:hits.append([n,m,vol])
    return dict(pairs=len(first)*len(second),brep_candidates=booleans,overlaps=hits)


def tagged(key,s):
    return key,s,cad.bounds(s)


def verify_mesh(part):
    data=(OUT/"r29_oe_fork.stl").read_bytes()
    n=int.from_bytes(data[80:84],"little")
    assert len(data)==84+n*50
    rec=np.dtype([("normal","<f4",3),("points","<f4",(3,3)),("attribute","<u2")]);points=np.frombuffer(data,rec,offset=84)["points"].astype(float)
    _,inv=np.unique(points.reshape(-1,3),axis=0,return_inverse=True);faces=inv.reshape(-1,3)
    edges=np.concatenate([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]]);owners=np.tile(np.arange(n),3)
    sorted_e=np.sort(edges,axis=1);idx=np.lexsort((sorted_e[:,1],sorted_e[:,0]));even,odd=idx[::2],idx[1::2]
    assert np.array_equal(edges[even],edges[odd][:,::-1]) and not np.any(np.all(sorted_e[even][1:]==sorted_e[even][:-1],axis=1))
    neighbors=[[] for _ in range(n)]
    for a,b in zip(owners[even],owners[odd]):neighbors[a].append(b);neighbors[b].append(a)
    seen={0};stack=[0]
    while stack:
        for b in neighbors[stack.pop()]:
            if b not in seen:seen.add(b);stack.append(b)
    assert len(seen)==n
    vol=np.einsum("ij,ij->i",points[:,0],np.cross(points[:,1],points[:,2])).sum()/6.
    assert vol>0
    return dict(components=1,watertight=True,consistent_winding=True,triangles=n,absolute_volume_error_mm3=abs(vol-cad.metrics(part)[0]))


def corners(limits):
    return np.array(list(product(*zip(limits[:3],limits[3:]))))


def xy_intervals(lo,hi):
    rlo=np.linalg.norm(np.maximum(0.,np.maximum(lo,-hi)),axis=-1)
    rhi=np.linalg.norm(np.maximum(abs(lo),abs(hi)),axis=-1)
    return rlo,rhi


def motion(moving,old):
    # Moving corners in Pitch coordinates, original bench corners about the same pivot.
    regions=[]
    for n,s,b in moving:
        # A long tilted stem cannot occupy the far tip and near root simultaneously.
        # Cover it by consecutive sub-boxes before rotation to preserve that correlation.
        z=np.linspace(b[2],b[5],int(np.ceil((b[5]-b[2])/1.5))+1)
        for a,c in zip(z,z[1:]):regions.append((n,corners([b[0],b[1],a,b[3],b[4],c])))
    pts=np.array([v for n,v in regions])
    ids=np.array([n for n,s,b in old]); lim=np.array([b for n,s,b in old]);lo=lim[:,:3]-PIVOT;hi=lim[:,3:]-PIVOT
    upper=(ids>=56)&(ids<=87)
    # R29 n20motion indices refer to R23 before removal of the old motor at index 6.
    # R29 88..95 are on the same Pitch member; their relative fit was checked in neutral.
    stable=(ids<88)|(ids>95)
    fixed_rlo,fixed_rhi=xy_intervals(lo[:,:2],hi[:,:2]);results=[]
    halfstep=np.max(np.linalg.norm(pts[:,:,[0,2]],axis=2),axis=1)*2*np.sin(np.deg2rad(.25)/2)
    for angle in np.arange(-120.,120.01,.5):
        co=np.cos(np.deg2rad(angle));si=np.sin(np.deg2rad(angle))
        rotated=pts@np.array([[co,0,-si],[0,1,0],[si,0,co]])
        a=rotated.min(axis=1); b=rotated.max(axis=1)
        r0,r1=xy_intervals(a[:,:2],b[:,:2]);
        zsep=np.maximum(0,np.maximum(a[:,None,2]-hi[None,:,2],lo[None,:,2]-b[:,None,2]))
        rsep=np.maximum(0,np.maximum(r0[:,None]-fixed_rhi[None,:],fixed_rlo[None,:]-r1[:,None]))
        clearance=np.hypot(rsep,zsep)
        # Shared Yaw rotates upper and distal together, retaining full XYZ box separation.
        cart=np.maximum(0,np.maximum(a[:,None,:]-hi[None,:,:],lo[None,:,:]-b[:,None,:]))
        clearance[:,upper]=np.maximum(clearance[:,upper],np.linalg.norm(cart[:,upper,:],axis=2))
        # For any Pitch, cylinders about the common Y axis give an additional independent bound.
        local_lo=pts.min(axis=1);local_hi=pts.max(axis=1)
        t0,t1=xy_intervals(local_lo[:,[0,2]],local_hi[:,[0,2]]);u0,u1=xy_intervals(lo[:,[0,2]],hi[:,[0,2]])
        rings=np.maximum(0,np.maximum(t0[:,None]-u1[None,:],u0[None,:]-t1[:,None]))
        ysep=np.maximum(0,np.maximum(local_lo[:,None,1]-hi[None,:,1],lo[None,:,1]-local_hi[:,None,1]))
        clearance[:,upper]=np.maximum(clearance[:,upper],np.hypot(rings,ysep)[:,upper]);clearance[:,~stable]=np.inf
        clearance-=halfstep[:,None]+.002  # half-angle translation and B-rep numerical allowance
        i,j=np.unravel_index(clearance.argmin(),clearance.shape)
        results.append((angle,float(clearance[i,j]),regions[i][0],int(ids[j])))
    with (OUT/"pitch_clearance.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow(["pitch_deg","conservative_clearance_mm","moving_bound","original_bench_solid"]);w.writerows(results)
    # Only the connected, symmetric interval about zero receives an operating range.
    for limit in range(120,-1,-1):
        found=min((r for r in results if abs(r[0])<=limit),key=lambda r:r[1]);
        if found[1]>.25:break
    assert limit>0,found
    return dict(yaw_deg="all",certified_symmetric_pitch_deg=[-limit,limit],checked_pitch_deg=[-120,120],angle_step_deg=.5,
        min_conservative_clearance_mm=found[1],worst_certified_pitch_deg=found[0],worst_new_region=found[2],worst_original_index=found[3],
        working_model="Rigid bench, OE head, full installed ring envelopes. Bounds use enclosing B-rep boxes, entire Yaw revolution, and half-step Pitch travel; flexible test wires and tools excluded.")


def main():
    original=cad.solids(cad.read(R29/"bench_N20.step"));assert len(original)==109
    old=[tagged(i,s) for i,s in enumerate(original) if i not in (68,92,96,97)]
    adapter=cad.read(OUT/"r29_oe_fork.step"); stock=cad.read(R29/"pitch/pitch_fork.step")
    _,ext=fork(stock)
    root=translated(cad.read(OE/"oe_head_spine.step"),OFFSET)
    heads=[tagged("head_"+str(i),translated(p,OFFSET)) for i,p in enumerate(cad.solids(cad.read(OE/"oe_foot.step")))]
    pins=[tagged("hardware_"+str(i),translated(p,OFFSET)) for i,p in enumerate(cad.solids(cad.read(OE/"oe_retained_pins.step")))]
    upper=tagged("new_fork",adapter)
    checks={"fork_to_head_and_pins":intersections([upper],heads+pins),"head_to_hardware":intersections(heads,pins)}
    for i,p in enumerate(pins):
        checks["hardware_"+str(i)]=intersections([p],pins[i+1:])
    assembly_extra=[tagged("fork_addition",ext),*heads,*pins]
    checks["added_vs_existing_bench"]=intersections([tagged(n,translated(s,PIVOT)) for n,s,b in assembly_extra],old)
    assert all(not v["overlaps"] for v in checks.values()),checks
    # Axial approach of the lug: throughout +Z approach all other head parts lie beyond the cheeks.
    root_bounds=cad.bounds(root)
    other_heads=[p for p in heads if not np.allclose(p[2],root_bounds,rtol=0.,atol=.001)]
    assert len(other_heads)==54
    fork_top=cad.bounds(ext)[5]; other_margin=min(b[2] for _,_,b in other_heads)-fork_top
    engaged=cad.BRepAlgoAPI_Common(root,cad.box(-20,-20,35,40,40,fork_top-35+.01)).Shape()
    lug_xy=cad.bounds(engaged)
    slot_gap=min(lug_xy[1]+5.43,-1.07-lug_xy[4]); floor_gap=root_bounds[2]-37.55
    max_old=max(b[5] for n,s,b in old)-PIVOT[2]
    assert min(slot_gap,floor_gap,other_margin,root_bounds[2]-max_old)>.05
    # Pins insert axially through all three coaxial bores. Sweep a conservative cylinder
    # through the entire OD; head stays on the outer side of the fork. Retainer snaps on last.
    pin_fits=[]; ring_env=[]
    for z in (43.65,51.65):
        shaft_sweep=cad.tube((-2,-18.9,z),(0,1,0),1.345,21.15)
        assert common(shaft_sweep,adapter)<2.e-6 and common(shaft_sweep,root)<2.e-6
        ring=tagged("ring_max_"+str(z),cad.tube((-2,.64,z),(0,1,0),2.4,.56));ring_env.append(ring)
        swept_clip=cad.box(-17.4,.64,z-2.4,17.8,.56,4.8)
        pin_fits.append({"z_mm":z,"straight_pin_path_mm":12.,"pin_shank_to_fork_radial_mm":.03,"pin_shank_to_lug_radial_mm":.005,
            "clip_exterior_path_mm":13.,"swept_clip_to_fork_mm3":common(swept_clip,adapter),"swept_clip_to_head_mm3":sum(common(swept_clip,t) for n,t,b in heads if b[2]<z+2.4 and b[5]>z-2.4)})
    assert all(v["swept_clip_to_fork_mm3"]<2.e-6 and v["swept_clip_to_head_mm3"]<2.e-6 for v in pin_fits)
    plug=tagged(109,cad.read(R29/"plug_service_space.step"))
    ranges=motion(assembly_extra+ring_env,old+[plug])
    write_json("fit.json",dict(adapter_sha256=digest(OUT/"r29_oe_fork.step"),assembly_sha256=digest(OUT/"bench_oe_head.step"),checks=checks,
        insertion=dict(head_direction="from distal +Z, straight approach",head_lug_to_cheek_min_mm=slot_gap,
            head_lug_to_floor_mm=floor_gap,other_head_solids_to_fork_end_mm=other_margin,head_to_other_old_bench_z_gap_mm=root_bounds[2]-max_old,pin_and_retainer=pin_fits),
        rigid_motion=ranges,stl=verify_mesh(adapter)))


if __name__ == "__main__":
    main()
