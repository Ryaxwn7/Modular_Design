"""Rebuild the pre-clearance witness, verify its historical digest, and test the domains reused in FEM."""
from pathlib import Path
import csv
import hashlib
import json
import re
import tempfile
import numpy as np
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
SOURCE = BASE / "cad/design.py"
STEP = BASE / "cad/parts/spine.step"
sha = lambda data: hashlib.sha256(data).hexdigest()
archived = "868efd87d87ece7c10969744256f68f02a8a70e16658ae5e1a5a04f1b6e3ff09"
final_before_relief = "fc35f5a82e342ee907473477ce74e64abc5110a2eb9e2f080a2d005e9e4e79b3"
def restamp(data, time):
    old = rb"(FILE_NAME\('[^']*',')([0-9]{4}-\d\d-\d\dT\d\d:\d\d:\d\d)(')"
    result,n=re.subn(old,lambda m:m[1]+time.encode()+m[3],data,count=1)
    assert n==1
    return sha(result)
def solid_volume(shape, metrics):
    ex=TopExp_Explorer(shape,TopAbs_SOLID);vol=0.
    while ex.More():
        vol+=abs(metrics(ex.Current())[0]);ex.Next()
    return vol
def run():
    script=SOURCE.read_text(encoding="utf-8-sig")
    edit="beam=cut(beam,relief)"
    assert script.count(edit)==1
    ns={"__name__":"archive_reconstruction","__file__":str(SOURCE)}
    with tempfile.TemporaryDirectory() as tmp:
        exec(compile(script.replace(edit,"pass"),str(SOURCE),"exec"),ns)
        ns["D"]=Path(tmp); ns["PART"]=Path(tmp)
        ns["build"]()
        oldstep=Path(tmp)/"spine.step";data=oldstep.read_bytes()
        assert restamp(data,"2026-12-02T22:05:53")==archived
        assert restamp(data,"2026-12-04T13:54:04")==final_before_relief
        old=ns["read"](oldstep);new=ns["read"](STEP);cut=ns["cut"];metrics=ns["metrics"]
        removed=cut(old,new);added=cut(new,old)
        plus,minus=[solid_volume(s,metrics) for s in (added,removed)]
        assert plus<1e-6 and .1<minus<30
        # The void is the only change. Check its positive-volume intersection with each solved domain.
        tests={}
        domains={"lower_bridge_to_z43.5":ns["box"](-70,-70,-30,140,140,73.5)}
        land_box=ns["box"](6.2,-2.75,50.5,4.4,5.5,3.8)
        for deg in (0,120,240):
            angle=np.radians(deg);cs,sn=np.cos(angle),np.sin(angle)
            rot=np.array([[cs,-sn,0],[sn,cs,0],[0,0,1]])
            domains["land_"+str(deg)]=ns["pose"](land_box,rot,np.zeros(3))
        for k,dom in domains.items():
            common=ns["BRepAlgoAPI_Common"](dom,removed).Shape()
            tests[k]=solid_volume(common,metrics)
        assert max(tests.values())<1e-7
    land = list(csv.DictReader((BASE/"contact/land_fem.csv").open(encoding="utf-8-sig")))
    assert len(land)==27 and all(r["source_sha256"]==archived for r in land)
    proof={"final_spine_sha256":sha(STEP.read_bytes()),"reconstructed_archived_sha256":archived,
       "reconstructed_before_clearance_sha256":final_before_relief,"added_mm3":plus,"removed_mm3":minus,
       "removed_bounds_mm":ns["bounds"](removed).tolist(),"removed_volume_in_reused_domains_mm3":tests,
       "land_fem_rows":len(land),"archived_land_csv_sha256":sha((BASE/"contact/land_fem.csv").read_bytes()),
       "archived_lower_local_fem_csv_sha256":sha((HERE/"backbone_local_fem.csv").read_bytes()),
       "geometry_rule":"Only the pre-clearance witness reproduces the historical entire-file hashes. The final geometry is equivalent solely within the four named clipped domains."}
    (HERE/"geometry_equivalence.json").write_text(json.dumps(proof,indent=2))
    print(json.dumps(proof))
if __name__=="__main__":run()
