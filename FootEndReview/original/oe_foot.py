"""Build the head and check it in the neutral coordinate systems of OE_Neutral."""
from pathlib import Path
import csv
import hashlib
import json
import math
import sys
import itertools
import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
DOCK = ROOT / "solidworks/MagneticDock"
OE = ROOT / "solidworks/OriginalEnvelope"
PROOF = DOCK / "Loads/Qualification/BroadFit/RT28AU/Proof"
sys.path.insert(0, str(OUT.parent/"cad"))
import design as cad
sys.path.insert(0,str(DOCK/"Geometry"))
import check_stroke as stroke
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace,BRepBuilderAPI_MakePolygon
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism,BRepPrimAPI_MakeSphere
from OCP.gp import gp_Pnt,gp_Vec
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopAbs import TopAbs_FACE
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.TopExp import TopExp_Explorer
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.StlAPI import StlAPI_Writer

FACE=np.array([0.,0.,53.56])
ID=np.eye(3)
def read_csv(p):
    return list(csv.DictReader(p.open(encoding="utf-8-sig")))
def write_rows(name,rows):
    with (OUT/name).open("w",newline="",encoding="utf-8-sig") as f:
        w=csv.DictWriter(f,rows[0]);w.writeheader();w.writerows(rows)

def shank(back):
    # Cross section in the X/Z plane; the chipboard sticks to the original x=0 flat.
    vertices=[(-7,8),(3,8),(3,25),(0,31),(0,51.47),(-4,51.47),(-4,31),(-7,25)]
    poly=BRepBuilderAPI_MakePolygon()
    for x,z in vertices:poly.Add(gp_Pnt(x,-5.25,z))
    poly.Close()
    s=BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(),gp_Vec(0,4,0)).Shape()
    for z in [14,22]:
        s=cad.cut(s,cad.tube((-2,-5.26,z),(0,1,0),1.35,4.02))
    s=cad.fusion(s,cad.box(-4.16,-5.41,44.15,4.32,4.32,1.0))
    s=cad.cut(s,cad.box(-1.2,-5.30,48.80,1.24,.70,1.24))
    s=cad.fusion(s,back)
    for angle in (0,120,240):
        support=cad.box(6.52,-1.3,51.96,2.08,2.6,.58)
        pad=cad.tube((8.58,0,51.96),(0,0,1),1.30,2.)
        land=cad.pose(cad.fusion(support,pad),stroke.rz(angle),np.zeros(3))
        s=cad.fusion(s,land)
    assert BRepCheck_Analyzer(s).IsValid() and len(cad.solids(s))==1
    return s

def inventory():
    paths=json.loads((PROOF/"Loads/cad_inputs.json").read_bytes())
    drive=(DOCK/paths["motor_carrier"]["path"]).parents[1]/"drive.csv"
    sources={}
    for manifest in (DOCK/"Geometry/geometry.csv", drive,DOCK/"Electronics/electronics.csv"):
        for row in read_csv(manifest):
            name=row["part"]
            # Encapsulation boundary is the distal control board and its motor cable.
            if name.startswith("pitch_bus") or name.startswith("stator_") or name.startswith("body_"):continue
            sources[name]=(manifest.parent/"Parts"/(name+".step"),row["group"])
    for name,rec in paths.items():
        p=DOCK/rec["path"]; assert hashlib.sha256(p.read_bytes()).hexdigest()==rec["sha256"]
        sources[name]=(p,sources[name][1])
    return {name:(cad.read(p),g) for name,(p,g) in sources.items()}

def facet_points(s):
    BRepMesh_IncrementalMesh(s,.003,False,.055,True)
    pts=[];e=TopExp_Explorer(s,TopAbs_FACE)
    while e.More():
        loc=TopLoc_Location();m=BRep_Tool.Triangulation_s(TopoDS.Face_s(e.Current()),loc)
        if m is None:
            b=cad.bounds(e.Current()); pts.extend(itertools.product(*zip(b[:3],b[3:])))
        else: pts.extend([m.Node(i).Transformed(loc.Transformation()).Coord() for i in range(1,m.NbNodes()+1)])
        e.Next()
    return np.unique(np.asarray(pts),axis=0)

def state_geometry(inv,row,ratios):
    parts={}
    for name,(s,g) in inv.items():
        if not stroke.active(g,row["drive_deg"]):continue
        R,t=stroke.transform_state(g,row["drive_deg"],row["lift_mm"],row["turn_deg"],ratios)
        parts[name]=cad.pose(s,R,t+FACE-R@FACE)
    return parts

def nearest_overlap(first,peers):
    a=cad.bounds(first)
    hits={}
    for n,s in peers.items():
        b=cad.bounds(s)
        if (np.minimum(a[3:],b[3:])-np.maximum(a[:3],b[:3])).min()<1e-7:continue
        v=abs(stroke.interference(first,s))
        if v>1.e-6:hits[n]=v
    return hits

def main():
    inv=inventory()
    # Only the AU distal package is retained, not older flex or root routing proxies.
    published={r["part"] for r in read_csv(PROOF/"package_occupancy.csv") if float(r["zmin_pitch_mm"])>34.8 and r["group"]!="datum"}
    inv={n:r for n,r in inv.items() if n in published or r[1] in {"detent_flex","spring_out"}}
    orig=inv["back_body"][0];mount=shank(orig);added=cad.cut(mount,orig)
    cad.write(OUT/"oe_head_spine.step",mount)
    BRepMesh_IncrementalMesh(mount,.015,False,.08,True);writer=StlAPI_Writer();writer.ASCIIMode=False;assert writer.Write(mount,str(OUT/"oe_head_spine.stl"))
    target=json.loads((PROOF/"SeatedPair/full_head_check.json").read_bytes())
    states=target["states"]
    frames=json.loads((OE/"baseline.json").read_bytes())["neutral_link_to_base_transforms_mm"]
    native={r["urdf_link"]:r for r in read_csv(OE/"Native/reopen_check.csv")}
    neutral=state_geometry(inv,states[0],target["gear_ratios"])
    neutral["back_body"]=mount
    neutral_group=cad.group(list(neutral.values()))
    cad.write(OUT/"oe_foot.step",neutral_group)
    actual=len(cad.solids(cad.read(OUT/"oe_foot.step")))
    assert actual==len(neutral)>=53
    ref_parts=[BRepPrimAPI_MakeSphere(25.75).Shape()]
    for leg in range(1,5):
        lower=np.array(frames[f"leg_{leg}_lower"]);upper=np.array(frames[f"leg_{leg}_upper"]);face=lower[:3,:3]@FACE+lower[:3,3]
        ref=np.array([float(native[f"leg_{leg}_dock_frame"][k+"_mm"]) for k in "xyz"])
        assert np.linalg.norm(face-ref)<1e-6
        ref_parts.extend([cad.tube(upper[:3,3],upper[:3,2],10.,20.60),cad.pose(neutral_group,lower[:3,:3],lower[:3,3])])
    cad.write(OUT/"oe_neutral.step",cad.group(ref_parts))
    assert len(cad.solids(cad.read(OUT/"oe_neutral.step")))==5+4*actual
    envelope=[];pairs=[]
    inv_cloud={k:facet_points(s) for k,(s,_) in inv.items()};inv_cloud["back_body"]=facet_points(mount)
    for row in states:
        parts=state_geometry(inv,row,target["gear_ratios"]);parts["back_body"]=mount
        clouds={}
        for k in parts:
            R,t=stroke.transform_state(inv[k][1],row["drive_deg"],row["lift_mm"],row["turn_deg"],target["gear_ratios"])
            clouds[k]=(inv_cloud[k]-FACE)@R.T+FACE+t
        radial={k:np.linalg.norm(p[:,:2],axis=1).max() for k,p in clouds.items()}
        axial={k:p[:,2].max() for k,p in clouds.items()}
        pk=max(radial,key=radial.get);ak=max(axial,key=axial.get)
        print("state",row["state"],flush=True)
        own=nearest_overlap(added,{k:s for k,s in parts.items() if k!="back_body"})
        for clock in (60,180,300):
            R=stroke.rz(clock)@stroke.FLIP;t=FACE-R@FACE+[0.,0.,row["face_gap_mm"]]
            peer=cad.pose(added,R,t)
            hits=nearest_overlap(peer,parts)
            invR=R.T;invt=-invR@t
            reciprocal=nearest_overlap(cad.pose(added,invR,invt),neutral)
            pairs.append(dict(state=row["state"],clock_deg=clock,own_added_intersections=json.dumps(own),
                              added_peer_to_active=json.dumps(hits),added_active_to_peer=json.dumps(reciprocal)))
        allpts=np.vstack(list(clouds.values()))
        for i in range(1,5):
            F=np.array(frames[f"leg_{i}_lower"]);q=allpts@F[:3,:3].T+F[:3,3]
            # A sweep about local Y preserves each point's Y, while the first link offset is on +Z.
            # Maximum radial distance occurs at the Pitch phase placing the x/z projection along +Z.
            theta=np.clip(np.arctan2(-allpts[:,0],allpts[:,2]),-math.radians(120),math.radians(120))
            zheight=allpts[:,2]*np.cos(theta)-allpts[:,0]*np.sin(theta)
            swept=np.sqrt(46.35**2+np.einsum("ij,ij->i",allpts,allpts)+2*46.35*zheight)
            envelope.append(dict(state=row["state"],leg=i,face_radius_mm=99.91,max_cross_radius_mm=radial[pk],radial_component=pk,
                max_z_from_pitch_mm=axial[ak],z_component=ak,beyond_face_mm=axial[ak]-53.56,
                beyond_lower_cylinder_mm=axial[ak]-51.50,neutral_sphere_radius_mm=np.linalg.norm(q,axis=1).max(),
                swept_sphere_radius_mm=swept.max(),pitch_radial_max_deg=math.degrees(theta[np.argmax(swept)])))
    write_rows("port_envelope.csv",envelope);write_rows("new_material_pair_check.csv",pairs)
    report=dict(mount_volume_mm3=cad.metrics(mount)[0],mount_mass_ti64_g=cad.metrics(mount)[0]*.00443,
                stowed_solids=actual,neutral_reference_solids=5+4*actual,part_count=list(neutral),new_interference_rows=sum(any(r[k]!="{}" for k in list(r)[2:]) for r in pairs),
                source_native_sha256=hashlib.sha256((OE/"Native/OE_Neutral.SLDASM").read_bytes()).hexdigest(),
                head_spine_sha256=hashlib.sha256((OUT/"oe_head_spine.step").read_bytes()).hexdigest())
    (OUT/"summary.json").write_text(json.dumps(report,indent=2))
    assert report["new_interference_rows"]==0
    print(report["new_interference_rows"],report["stowed_solids"],report["mount_volume_mm3"],flush=True)
if __name__=="__main__":main()
