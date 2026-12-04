"""Build the removable distal bridge in native B/Pitch millimetres."""
from pathlib import Path
import math,sys,json,csv
import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse,BRepAlgoAPI_Cut,BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder,BRepPrimAPI_MakeBox,BRepPrimAPI_MakeCone
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.gp import gp_Ax2,gp_Dir,gp_Pnt,gp_Trsf
from OCP.STEPControl import STEPControl_Reader,STEPControl_Writer,STEPControl_AsIs
from OCP.TopoDS import TopoDS_Compound
from OCP.BRep import BRep_Builder
D=Path(__file__).resolve().parent
ROOT=D.parents[1]
PART=D/"parts"
PART.mkdir(exist_ok=True)
def box(x,y,z,dx,dy,dz):return BRepPrimAPI_MakeBox(gp_Pnt(x,y,z),dx,dy,dz).Shape()
def tube(p,n,r,h):return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*p),gp_Dir(*n)),r,h).Shape()
def cone(p,n,r,rr,h):return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(*p),gp_Dir(*n)),r,rr,h).Shape()
def metrics(s):
 g=GProp_GProps();BRepGProp.VolumeProperties_s(s,g)
 return g.Mass(),g.CentreOfMass().Coord()
def bounds(s):
 b=Bnd_Box();BRepBndLib.AddOptimal_s(s,b,False,False);return np.array(b.Get())
def solids(s):
 e=TopExp_Explorer(s,TopAbs_SOLID);p=[]
 while e.More():p.append(e.Current());e.Next()
 return p
def read(p):
 r=STEPControl_Reader();assert r.ReadFile(str(p))==1 and r.TransferRoots();return r.OneShape()
def write(p,s):
 w=STEPControl_Writer();w.Transfer(s,STEPControl_AsIs);assert w.Write(str(p))==1
def group(parts):
 s=TopoDS_Compound();b=BRep_Builder();b.MakeCompound(s)
 for p in parts:b.Add(s,p)
 return s
def pose(s,R,t):
 T=gp_Trsf();T.SetValues(*np.column_stack((R,t)).ravel());return BRepBuilderAPI_Transform(s,T,False).Shape()
def fusion(a,b):
 op=BRepAlgoAPI_Fuse(a,b);assert op.IsDone();op.SimplifyResult();return op.Shape()
def cut(a,b):
 op=BRepAlgoAPI_Cut(a,b);assert op.IsDone();op.SimplifyResult();return op.Shape()
def finish(name,s):
 p=PART/(name+".step");write(p,s);restored=read(p);assert BRepCheck_Analyzer(restored).IsValid() and len(solids(restored))==len(solids(s))
 assert abs(metrics(restored)[0]-metrics(s)[0])<1e-3
 BRepMesh_IncrementalMesh(s,.015,False,.10,True);w=StlAPI_Writer();w.ASCIIMode=False;assert w.Write(s,str(PART/(name+".stl")))
 return {"solids":len(solids(s)),"volume_mm3":metrics(s)[0],"centroid_mm":metrics(s)[1],"bounds_mm":bounds(s).tolist()}
def build():
 back=read(ROOT/"solidworks/MagneticDock/Loads/Qualification/BroadFit/RT28J/Nominal/broadfit26_back_body.step")
 assert abs(metrics(back)[0]-261.659)<.02,metrics(back)
 s=box(-5,-22,29,10,40,4)
 # Preserve the controller adhesive datum at x=0. Keep the entire original stiff tube envelope.
 beam=box(-4,-5.25,32.9,4,4,18.58)
 s=fusion(s,beam)
 from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
 from OCP.TopAbs import TopAbs_EDGE
 from OCP.TopoDS import TopoDS
 from OCP.TopTools import TopTools_IndexedMapOfShape
 from OCP.TopExp import TopExp
 edges=TopTools_IndexedMapOfShape();TopExp.MapShapes_s(s,TopAbs_EDGE,edges);fillet=BRepFilletAPI_MakeFillet(s);count=0
 for i in range(1,edges.Extent()+1):
  edge=TopoDS.Edge_s(edges.FindKey(i));b=bounds(edge)
  if abs(b[2]-33)<1e-4 and abs(b[5]-33)<1e-4 and b[0]>=-4.001 and b[3]<=.001 and b[1]>=-5.251 and b[4]<=-1.249:
   fillet.Add(.7,edge);count+=1
 assert count==4;fillet.Build();assert fillet.IsDone();s=fillet.Shape()
 # Transition into the original solid rim of the Ti socket below the moving gear plane.
 s=fusion(s,box(-4.16,-5.41,44.15,4.32,4.32,1.00))
 s=fusion(s,back)
 # External force path from the rim to the solid stem, bypassing the thin rear diaphragm.
 band=cut(tube((0,0,51.56),(0,0,1),7.95,1.10),tube((0,0,51.53),(0,0,1),6.53,1.16))
 s=fusion(s,band)
 from OCP.BRepPrimAPI import BRepPrimAPI_MakeSphere
 for points in [
  [(-2.4,-4.65,41.0),(-2.2,-7.9,45.5),(-1.05,-7.45,52.0)],
  [(-3.55,-2.10,41.4),(-6.95,-1.15,45.3),(-7.10,2.35,52.0)],
  [(-1.85,-4.75,40.7),(-1.70,-7.85,43.5),(5.60,-5.05,52.0)]]:
  for p,q in zip(points[:-1],points[1:]):
   direction=np.subtract(q,p);length=np.linalg.norm(direction)
   s=fusion(s,tube(p,direction/length,1.12,length))
  s=fusion(s,BRepPrimAPI_MakeSphere(gp_Pnt(*points[1]),1.12).Shape())
 # Continuous fixed radial load lands; mate pockets are open sectors between the three lands.
 for deg in (0,120,240):
  ang=math.radians(deg);cs,sn=math.cos(ang),math.sin(ang)
  R=np.array([[cs,-sn,0],[sn,cs,0],[0,0,1]])
  arm=box(6.52,-1.3,51.96,2.5,2.6,.58)
  pad=tube((9,0,51.96),(0,0,1),1.3,2.)
  s=fusion(s,pose(fusion(arm,pad),R,np.zeros(3)))
 # Effective M2 tapped blind holes, pilot minor diameter. Fastener reference models omit the helix.
 screws=[]
 for side,base in [(1,-22),(-1,18)]:
  n=(0,side,0)
  for x in (-3,3):
   s=cut(s,tube((x,base-.01*side,31),n,.8,4.8))
   p=(x,base-2*side,31)
   screw=cone(p,n,1.9,.77,1.13);screw=fusion(screw,tube((x,p[1]+side*1.12,31),n,.77,4.88))
   screws.append(screw)
 assert len(solids(s))==1,len(solids(s))
 out={"spine":finish("spine",s),"fasteners":finish("fasteners",group(screws))}
 for name,side,base in [("cheek_left",1,-24),("cheek_right",-1,20)]:
  # Preserve original Ø5 axle and stock centre hole; pitch horn bolt pattern only on driven cheek.
  y0=min(base,base+side*2);c=box(-6,y0,-7,12,2,41.5)
  n=(0,side,0);bores=[(0,0,2.5),(0,29,1.1)]
  if name=="cheek_right":bores += [(x,z,.85) for x in [-6/math.sqrt(2),6/math.sqrt(2)] for z in [-6/math.sqrt(2),6/math.sqrt(2)]]
  for x,z,r in bores:c=cut(c,tube((x,base-side*.01,z),n,r,2.02))
  for x in [-3,3]:
   c=cut(c,tube((x,base-side*.01,31),n,1.1,2.02))
   c=cut(c,cone((x,base-side*.01,31),n,1.96,1.06,.90))
  out[name]=finish(name,c)
 (D/"manufactured.json").write_text(json.dumps(out,indent=2));print(out)
if __name__=="__main__":build()






