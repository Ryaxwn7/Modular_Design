"""Bound the distance of every deformed P2 rotor boundary patch from the rigid peer cam."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.gp import gp_Pnt

from build_heads import FACE,HERE,read_servo,rz
from check_stroke import FLIP,bounds
from tilted_lock_check import tilt


def split(net):
    # Restrict the quadratic polynomial to four subtriangles using its
    # symmetric bilinear form. The convex hull of each new net encloses it.
    index=np.array([[0,3,5],[3,1,4],[5,4,2]])
    vertices=np.vstack((np.eye(3),[[.5,.5,0],[0,.5,.5],[.5,0,.5]]))
    children=np.array([[0,3,5],[3,1,4],[5,4,2],[3,4,5]])
    bary=vertices[children]
    pairs=np.array([[0,0],[1,1],[2,2],[0,1],[1,2],[2,0]])
    return np.einsum("cpi,ijd,cpj->cpd",bary[:,pairs[:,0]],net[index],bary[:,pairs[:,1]])


def run(study,joint,margin):
    case=json.loads(joint.read_bytes())
    surface=joint.with_name("deformed_rotor_surface.npz")
    digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    if digest(surface)!=case["deformed_rotor_sha256"] or margin<=0:
        raise ValueError("The deformed mesh and equilibrium record must match and the requested margin must be positive")
    inventory=study/"Loads/cad_inputs.json"
    cam_info=json.loads(inventory.read_bytes())["follower_cam_ring"]
    path=HERE.parent/cam_info["path"]
    if digest(path)!=cam_info["sha256"]:
        raise ValueError("The cam geometry changed")
    cam=read_servo(path)[0];cam_lo,cam_hi=bounds(cam)
    clock=float(case["case"]["clock_deg"])
    orientation=tilt(*case["slopes_rad"])@rz(clock)@FLIP
    with np.load(surface) as data:
        net=data["controls"]@rz(26.).T
    net[:,:,2]+=case["rotor_pose"]["reference_lift_mm"]-case["center_opening_mm"]
    net=net@orientation+[0.,0.,FACE]
    stats=dict(exact_box_queries=0,unresolved_patches=0,minimum_proven_mm=float("inf"))
    def separated(lo,hi):
        # Include a small numerical pad even for planar boxes.
        lo=lo-1e-6;hi=hi+1e-6
        distance=np.linalg.norm(np.maximum(np.maximum(cam_lo-hi,lo-cam_hi),0.))
        if distance<margin:
            box=BRepPrimAPI_MakeBox(gp_Pnt(*lo),gp_Pnt(*hi)).Shape()
            query=BRepExtrema_DistShapeShape(box,cam)
            if not query.IsDone():
                raise ValueError("Cam distance query failed")
            distance=max(0.,query.Value()-1e-6)
            stats["exact_box_queries"]+=1
        if distance>=margin:
            stats["minimum_proven_mm"]=min(stats["minimum_proven_mm"],distance)
            return True
        return False
    def patch(p,depth):
        if separated(p.min(axis=0),p.max(axis=0)):
            return
        if depth==6:
            stats["unresolved_patches"]+=1
            return
        for child in split(p):
            patch(child,depth+1)
            if stats["unresolved_patches"]:
                break
    def visit(ids):
        p=net[ids];lo=p.min(axis=(0,1));hi=p.max(axis=(0,1))
        if separated(lo,hi):
            return
        if len(ids)==1:
            patch(p[0],0)
            return
        axis=np.argmax(hi-lo);order=np.argsort(p[:,:,axis].mean(axis=1))
        for group in np.array_split(ids[order],2):
            visit(group)
            if stats["unresolved_patches"]:
                break
    visit(np.arange(len(net)))
    verified=not stats["unresolved_patches"]
    if not verified:
        stats["minimum_proven_mm"]=None
    report=dict(**stats,margin_mm=margin,verified=verified,total_surface_triangles=len(net),
        scope="Solved elastic mesh surface at full applied load against the rigid cam CAD solid. CAD-to-mesh chord error, cam compliance, and manufacturing offsets beyond the input geometry are excluded.",
        inputs={p.name:digest(p) for p in (path,surface,joint,inventory,Path(__file__))})
    joint.with_name("deformed_cam_gap.json").write_text(json.dumps(report,indent=2))
    print(report,flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path);parser.add_argument("joint",type=Path)
    parser.add_argument("--margin",type=float,default=.005)
    args=parser.parse_args()
    run(args.study,args.joint,args.margin)
