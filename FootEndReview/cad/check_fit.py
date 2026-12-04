"""Check the changed manufactured solids against native, located STEP leaf geometry."""
from design import *
from itertools import combinations
from functools import lru_cache
import os,hashlib
snapshot=Path(os.environ["TEMP"])/"FE_current_snapshot"
original={"CC_Fork_cheek","CC_Driven_cheek","CC_Fork_bridge","CC_Tube_socket","CC_Tube_extension","MD_lower_tube","RT28AU_back_body"}
@lru_cache(None)
def shape(key):return read(snapshot/(key+".step"))
def rows(f):
 for line in f.read_text(encoding="utf-8-sig").splitlines():
  path,src,tr=line.split("\t"); a=np.fromstring(tr,sep=" ");yield path,Path(src).stem,a[:9].reshape(3,3).T,a[9:12]*1000
def check(parts,changed,tol=.000002):
 bb={n:bounds(s) for n,s in parts.items()};checks=0;hits={}
 for (n,s),(m,t) in combinations(parts.items(),2):
  if not (n in changed or m in changed):continue
  checks+=1
  if np.min(np.minimum(bb[n][3:],bb[m][3:])-np.maximum(bb[n][:3],bb[m][:3]))<.000001:continue
  v=abs(metrics(BRepAlgoAPI_Common(s,t).Shape())[0])
  if v>tol:hits[n+" / "+m]=round(v,8)
 return {"pairs_checked":checks,"overlap_mm3":hits}
def main():
 nodes=list(rows(snapshot/"CC_Distal_Neutral.tsv"));assert len(nodes)>60
 base={n:pose(shape(k),R,t) for n,k,R,t in nodes if k not in original}
 changed={k:read(PART/(k+".step")) for k in ("spine","fasteners","cheek_left","cheek_right")}
 parts={**base,**changed};report={"part_sha256":{k:hashlib.sha256((PART/(k+".step")).read_bytes()).hexdigest() for k in changed},"distal":check(parts,set(changed))}
 write(D/"distal.step",group(parts.values()));report["distal"]["readback_solids"]=len(solids(read(D/"distal.step")))
 print(report,flush=True)
 # Only supplemental volume relative to the AU back concerns prevalidated internal motion.
 added=cut(changed["spine"],shape("RT28AU_back_body")); cfgs={}
 for f in sorted(snapshot.glob("RT28AU_Docking_Pair_*.tsv")):
  pose_rows=list(rows(f));assert len(pose_rows)>75
  cfg=f.stem.replace("RT28AU_Docking_Pair_","");parts={n:pose(shape(k),R,t) for n,k,R,t in pose_rows if k!="RT28AU_back_body"}
  new={}
  for name,k,R,t in pose_rows:
   if k=="RT28AU_back_body":new[name]=pose(added,R,t);parts[name+"_old"]=pose(shape(k),R,t)
  assert len(new)==2
  cfgs[cfg]=check({**parts,**new},set(new));print(cfg,cfgs[cfg],flush=True)
 report["pair_states"]=cfgs
 (D/"fit.json").write_text(json.dumps(report,indent=2))
 assert len(cfgs)==9 and all(not v["overlap_mm3"] for v in cfgs.values()) and not report["distal"]["overlap_mm3"]
if __name__=="__main__":main()
