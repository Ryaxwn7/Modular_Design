"""Check all 16 synchronous signed folds after the R19 yaw maneuver on the original joint centers."""
from pathlib import Path
import csv,math,hashlib,json,sys
import numpy as np
from scipy.spatial import ConvexHull
import fcl
from oe_foot import OUT,ROOT,OE,FACE,cad,facet_points,write_rows
def hull_mesh(points):
    hull=ConvexHull(points); verts=points[hull.vertices]
    idx=np.zeros(len(points),dtype=np.int32);idx[hull.vertices]=np.arange(len(verts))
    tris=idx[hull.simplices].astype(np.int32)
    b=fcl.BVHModel();b.beginModel(len(tris),len(verts));b.addSubModel(verts,tris);b.endModel()
    return b
def move(obj,r,t):obj.setTransform(fcl.Transform(np.ascontiguousarray(r),t))
def distance(a,b):return fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
def rot(z,y):
 c,s=np.cos(np.radians(z)),np.sin(np.radians(z));rz=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
 c,s=np.cos(np.radians(y)),np.sin(np.radians(y));ry=np.array([[c,0,s],[0,1.,0],[-s,0,c]])
 return rz@ry
def main():
 source=OUT/"oe_foot.step";body=cad.read(source)
 retained="--retained" in sys.argv
 if retained:
  from oe_keepers import ring_keepouts
  body=cad.group([body,cad.read(OUT/"oe_square_clevis.step"),cad.read(OUT/"oe_retained_pins.step"),*ring_keepouts()])
 pts=facet_points(body)
 # Convex hull includes all head material within mesh tolerance and fills voids.
 # Its separation from another hull is a lower bound on separation of their materials.
 hull=hull_mesh(pts); moving=[fcl.CollisionObject(hull) for i in range(4)]
 radius=float(np.linalg.norm(pts,axis=1).max())+.003
 org=json.loads((OE/"baseline.json").read_bytes())["neutral_link_to_base_transforms_mm"]
 frames=[np.array(org[f"leg_{i+1}_lower"]) for i in range(4)]
 upper=[];sphere=fcl.CollisionObject(fcl.Sphere(25.75))
 for i in range(4):
  u=np.array(org[f"leg_{i+1}_upper"])
  obj=fcl.CollisionObject(fcl.Cylinder(10.,20.60));move(obj,u[:3,:3],u[:3,3]+10.30*u[:3,2]);upper.append(obj)
 path=ROOT/"swarm-bots/runs/mechanical_design_300g/r19_assembly_motion/r19_verified_motion.json"
 rows=[];collision_witnesses=[];cache={}
 for stage in json.loads(path.read_bytes())["stages"]:
  a=np.array(stage["from_deg"],dtype=float).reshape(4,2);b=np.array(stage["to_deg"],dtype=float).reshape(4,2);intervals=int(np.ceil(np.abs(b-a).max()))
  groups=("head_head","other_upper","sphere") if retained else ("head_head","other_upper","own_upper","sphere")
  values={g:(1e6,0.,0,0) for g in groups};first_own=None
  for t in np.linspace(0,1,intervals+1):
   q=a+t*(b-a)
   for i,f in enumerate(frames):move(moving[i],f[:3,:3]@rot(*q[i]),f[:3,3])
   for i in range(4):
    for g,j,o in [("sphere",0,sphere)]+[("own_upper" if i==j else "other_upper",j,k) for j,k in enumerate(upper)]+[("head_head",j,moving[j]) for j in range(i)]:
     if g not in values:continue
     key=(g,i,j,*np.round(q[i],7),*(np.round(q[j],7) if g=="head_head" else []))
     if key not in cache:cache[key]=distance(moving[i],o)
     gap=max(0.,cache[key])
     if gap<=0.0001 and g=="own_upper" and first_own is None:first_own=[i,t,*q[i]]
     if gap<values[g][0]:values[g]=(gap,t,i,j)
  for g,(gap,t,i,j) in values.items():
   n=2 if g=="head_head" else 1
   # Each stage changes one coordinate per leg; add ±0.5 degree error independently on both.
   motion=n*2*radius*math.sin(math.radians(.5)/2); errors=2*n*2*radius*math.sin(math.radians(.5)/2)
   rows.append(dict(stage=stage["stage"],group=g,nominal_convex_lower_mm=gap,
       path_lower_mm=gap-motion-.006,
       size_and_angle_lower_mm=gap-motion-errors-.206,
       phase=t,leg=i+1,other=(0 if g=="sphere" else j+1)))
  if first_own:
   i,t,y,p=first_own; collision_witnesses.append(dict(stage=stage["stage"],leg=i+1,yaw_deg=y,pitch_deg=p,phase=t))
 if retained:
  write_rows("fold_installed.csv",rows)
  (OUT/"fold_installed.json").write_text(json.dumps(dict(r19_stages=len(rows)//3,unique_pair_tests=len(cache),
   radius_mm=radius,source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in
     [source,OUT/"oe_retained_pins.step",OUT/"oe_square_clevis.step",path]},
   own_upper="upper_installed_retained.json",worst_lower_mm={g:min(r["size_and_angle_lower_mm"] for r in rows if r["group"]==g) for g in groups}),indent=2))
  return
 write_rows("fold_clearance.csv",rows)
 # Exact CAD witness: own upper in the local lower frame ends at z=0.
 # Rotate the physical foot spine about its actual pitch axis; yaw does not change cylindrical upper geometry.
 stock=cad.tube((0,0,-20.6),(0,0,1),10.,20.6)
 mount=cad.read(OUT/"oe_head_spine.step");exact=[]
 for p in (-120,-104,-100,-90,0,90,100,104,120):
  part=cad.pose(mount,rot(0,p),np.zeros(3))
  overlap=abs(cad.metrics(cad.BRepAlgoAPI_Common(stock,part).Shape())[0])
  exact.append(dict(pitch_deg=p,upper_to_spine_mm3=overlap))
 write_rows("upper_cutback.csv",exact)
 (OUT/"fold_basis.json").write_text(json.dumps(dict(foot_step_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
  path_source_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),radius_mm=radius,
  r19_stages=len(rows)//4,unique_pair_tests=len(cache),first_convex_contacts=collision_witnesses),indent=2))
if __name__=="__main__":main()
