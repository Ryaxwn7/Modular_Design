"""Plan 17 fold segments and measure complete four-leg poses from the selected single-leg CAD."""
import argparse
import copy
import csv
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import layout
from layout import FRAMES, HERE, ID, OPTIONS, ry, rz, use
from native_study import Scene, table


def set_bounds(points):
    return np.array([points.min(axis=0),points.max(axis=0)])


def merged(bounds):
    return np.array([np.min([x[0] for x in bounds],axis=0),np.max([x[1] for x in bounds],axis=0)])


def generate(folder,variant,write_cad):
    scene=Scene(folder,variant)
    R0=scene.F
    car=[];dist=[];fixed=[];face_other=[]
    for n,k,xyz,*_ in scene.leaves:
        if n.startswith("CC_Distal-"):
            dist.append((xyz-scene.pivot)@R0)
            if "RT28AU_Common_Head" not in n:face_other.append((xyz-scene.pivot)@R0)
        elif n.startswith(f"CC_{variant}_carrier-"):car.append((xyz-scene.pivot)@R0)
        else:fixed.append(xyz)
    # Deduplicate shared facet vertices, preserving exact bounding vertices.
    car,dist,fixed=(np.unique(np.vstack(v),axis=0) for v in (car,dist,fixed))
    length=sum(OPTIONS[variant])+17
    radius=max(np.linalg.norm(car,axis=1).max(),np.linalg.norm(dist,axis=1).max())
    def clouds(i,y,p):
        F=FRAMES[i];pivot=F[:,2]*length;R=F@rz(y)
        return car@R.T+pivot, dist@(R@ry(p)).T+pivot
    def bounds(i,y,p):
        return merged([set_bounds(v) for v in clouds(i,y,p)])
    fixed_box=set_bounds(fixed)
    options=[[(y,p,bounds(i,y,p)) for y in range(-180,180,15) for p in (-100,100)] for i in range(4)]
    choice=[0,0,0,0]
    for _ in range(4):
        for i in range(4):
            def score(j):
                ext=merged([fixed_box,*[options[k][j if k==i else choice[k]][2] for k in range(4)]])
                dims=np.diff(ext,axis=0)[0]
                return round(max(dims),3),round(np.prod(dims),1),abs(options[i][j][0])
            choice[i]=min(range(len(options[i])),key=score)
    targets=[options[i][j][:2] for i,j in enumerate(choice)]
    q=np.zeros((4,2));path=[q.copy()]
    for i,(y,p) in enumerate(targets):
        pre=y-30 if y>0 else y+30
        if pre==0:pre=45
        for a,b in [(pre,0),(pre,.45*p),(y,.45*p),(y,.94*p)]:
            q[i]=[a,b];path.append(q.copy())
    path.append(np.array(targets,dtype=float))
    table(HERE/f"{variant}_fold17.csv",["stage",*[f"L{i}_{key}" for i in range(1,5) for key in ("yaw","pitch")]],
          [(i,*q.ravel()) for i,q in enumerate(path)])
    def envelope(q):
        clouds_all=[fixed,*[cloud for i,(y,p) in enumerate(q) for cloud in clouds(i,y,p)]]
        xyz=np.vstack(clouds_all);dims=np.ptp(xyz,axis=0)
        return {"xyz_mm":dims.tolist(),"centered_diameter_mm":float(2*np.linalg.norm(xyz,axis=1).max())}
    pitch=np.clip(-np.arctan2(dist[:,0],dist[:,2]),-np.deg2rad(100),np.deg2rad(100))
    tip_r=np.sqrt((dist**2).sum(axis=1)+length**2+2*length*(dist[:,2]*np.cos(pitch)-dist[:,0]*np.sin(pitch)))
    swept_r=max(tip_r.max(),np.linalg.norm(car+[0,0,length],axis=1).max(),np.linalg.norm(fixed,axis=1).max())
    separation=min(np.linalg.norm((a[:,2]-b[:,2])*length) for i,a in enumerate(FRAMES) for b in FRAMES[i+1:])-2*radius
    # All non-mating material of both neutral robots remains behind its own port plane.
    P=scene.foot;normal=R0[:,2]
    external=[fixed,car@R0.T+scene.pivot,np.vstack(face_other)@R0.T+scene.pivot]
    for i in (1,2,3):external.extend(clouds(i,0,0))
    rear=float(-np.max((np.vstack(external)-P)@normal))
    result={"variant":variant,"central_and_fixed_shoulders_xyz_mm":np.ptp(fixed,axis=0).tolist(),
            "neutral":envelope(path[0]),"folded":envelope(path[-1]),
            "full_swept_centered_diameter_mm":2*swept_r,"moving_leg_sphere_radius_mm":radius,
            "independent_leg_pair_gap_lower_mm":separation,"non_head_recess_at_selected_port_mm":rear,
            "neutral_port_face_mm":P.tolist(),"poses_deg":targets,"segments":len(path)-1}
    (HERE/f"{variant}_fold_results.json").write_text(json.dumps(result,indent=2)+"\n")
    if not write_cad:return
    with (HERE/"native_motion.csv").open() as stream:
        audit=[r for r in csv.DictReader(stream) if r["option"]==variant]
    if len(audit)!=6 or any(int(r["total_hits"]) for r in audit):
        raise ValueError("Full native assembly requires six clear layout configurations")
    tree=ET.parse(HERE/"layout.xml")
    source=tree.find(f"assembly[@name='CC_{variant}_Layout']")
    layout.root=ET.Element("layout",servo=tree.getroot().get("servo"),audit="full_checks.csv")
    name=variant+"_FourLeg"
    cfgs=["Neutral",*[f"Step_{i:02d}" for i in range(1,17)],"Folded"]
    full=layout.assembly(name,cfgs)
    for node in source.findall("use"):
        if node.get("id") in ("carrier","Distal"):continue
        node=copy.deepcopy(node)
        for cfg in node.findall("at"):node.remove(cfg)
        full.append(node)
    for i,(y,p) in enumerate(targets):
        F=FRAMES[i];pivot=F[:,2]*length
        for key,src in [("YawCarrier",variant+"_carrier.SLDASM"),("Distal","Distal.SLDASM")]:
            poses={}
            for cfg,q in zip(cfgs[1:],path[1:]):
                a,b=q[i]
                poses[cfg]=(F@rz(a)@(ry(b) if key=="Distal" else ID),pivot)
            use(full,src,t=pivot,R=F,label=f"L{i+1}_{key}",alt=poses)
    pair=layout.assembly(variant+"_Pair",("Approach","Face","Retreat"))
    use(pair,name+".SLDASM",label="Supported",ref="Neutral")
    rot=R0@rz(60)@np.diag([1.,-1.,-1.])@R0.T
    home=P-rot@P
    use(pair,name+".SLDASM",t=home+3*normal,R=rot,label="Peer",ref="Neutral",
        alt={"Face":(rot,home),"Retreat":(rot,home+5*normal)})
    ET.indent(layout.root)
    ET.ElementTree(layout.root).write(HERE/"full_layout.xml",encoding="utf-8",xml_declaration=True)


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("folder",type=Path);p.add_argument("--variant",choices=OPTIONS,required=True)
    p.add_argument("--cad",action="store_true");a=p.parse_args()
    generate(a.folder,a.variant,a.cad)
