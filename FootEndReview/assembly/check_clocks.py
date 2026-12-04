"""Check the added head material at each native docking state and all three clockings."""
from functools import lru_cache
from check_motion import *
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.STEPControl import STEPControl_Writer,STEPControl_AsIs
import tempfile

@lru_cache(maxsize=None)
def cached(path):
 try:
  return triangles(path)
 except AttributeError as exc:
  if "NbNodes" not in str(exc):raise
  # Use the native part facets already exported from the same SolidWorks document.
  with (native_mesh/"parts.tsv").open(encoding="utf-8-sig") as f:
   matches=[r for r in csv.DictReader(f,delimiter="\t") if Path(r["path"]).stem==path.stem]
  if len(matches)!=1:raise ValueError(f"No unique native facets for {path}") from exc
  src=native_mesh/(matches[0]["id"]+".f32")
  print("Native surface facets",path.stem,src.name,flush=True)
  return np.fromfile(src,dtype=np.float32).reshape(-1,3,3)

def load(path):
 r=STEPControl_Reader();assert r.ReadFile(str(path))==IFSelect_RetDone and r.TransferRoots();return r.OneShape()

def matrix(row):
 a=np.fromstring(row,sep=" ")
 return a[:9].reshape(3,3).T,1000*a[9:12]

def inspect(folder):
 parts=OUT.parent/"cad/parts"
 with tempfile.TemporaryDirectory() as tmp:
  added=BRepAlgoAPI_Cut(load(parts/"spine.step"),load(folder/"RT28AU_back_body.step")).Shape()
  w=STEPControl_Writer();w.Transfer(added,STEPControl_AsIs);p=Path(tmp)/"added.step";w.Write(str(p))
  new_tri=np.concatenate([triangles(p)]+[triangles(parts/(k+".step")) for k in ("fasteners","cheek_left","cheek_right")])
 new1=obj(new_tri);new2=obj(new_tri);records=[]
 for file in sorted(folder.glob("RT28AU_Docking_Pair_*.tsv")):
  byhead={};bases={}
  for line in file.read_text(encoding="utf-8-sig").splitlines():
   name,path,tr=line.split("\t");group=name.split("/")[0];part=Path(path).stem;R,t=matrix(tr)
   byhead.setdefault(group,[]).append(cached(folder/(part+".step"))@R.T+t)
   if part=="RT28AU_back_body":bases[group]=(R,t)
  g1,g2=sorted(byhead);base1=obj(np.concatenate(byhead[g1]));base2=obj(np.concatenate(byhead[g2]))
  R1,t1=bases[g1];R2,t2=bases[g2];assert np.allclose(R1,np.eye(3)) and np.linalg.norm(t1)<1e-5
  move(new1,R1,t1)
  for angle in (60,180,300):
   # The native pair mates about its Z axis. Extra clocks rigidly rotate only the peer.
   clock=rz(angle-60);move(base2,clock,[0,0,0]);move(new2,clock@R2,clock@t2)
   distances=[gap(new1,base2),gap(new2,base1),gap(new1,new2)]
   records.append([file.stem.removeprefix("RT28AU_Docking_Pair_"),angle,*distances])
 with (OUT/"three_clock_fit.csv").open("w",newline="") as f:
  w=csv.writer(f);w.writerow(["state","clock_deg","new_active_to_peer_mm","new_peer_to_active_mm","new_to_new_mm"]);w.writerows(records)
 assert len(records)==27
 print(min(min(x[2:]) for x in records))
if __name__=="__main__":
 native_mesh=Path(sys.argv[2]); inspect(Path(sys.argv[1]))
