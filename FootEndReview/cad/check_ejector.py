"""Check working travel of the original ejector cam against added spine material."""
import csv
import hashlib
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"assembly"))
from check_motion import triangles, obj, move, gap, rz
from design import D,PART,read,cut,write

def main(snapshot):
    original=snapshot/"RT28AU_back_body.step"
    cam_path=snapshot/"RT28AU_ejector_cam_and_sector.step"
    with tempfile.TemporaryDirectory() as tmp:
        extra=Path(tmp)/"added.step"
        write(extra,cut(read(PART/"spine.step"),read(original)))
        fixed=obj(triangles(extra))
    mesh=triangles(cam_path);cam=obj(mesh)
    radius=np.hypot(mesh[:,:,0],mesh[:,:,1]).max()
    data=[]
    for angle in np.arange(-45.,56.001,.25):
        move(cam,rz(angle),[0,0,0])
        data.append((angle,gap(cam,fixed)))
    angle,worst=min(data,key=lambda p:p[1])
    travel=2*radius*np.sin(np.radians(.125)/2)
    result={"incremental_spine_sha256":hashlib.sha256((PART/"spine.step").read_bytes()).hexdigest(),"native_cam_sha256":hashlib.sha256(cam_path.read_bytes()).hexdigest(),
        "angles_deg":[-45,56],"samples":len(data),"min_sample_angle_deg":angle,"mesh_gap_mm":worst,"max_half_step_motion_mm":travel,
        "combined_mesh_allowance_mm":.04,"estimated_gap_after_sampling_and_mesh_mm":worst-travel-.04}
    (D/"ejector_clearance.json").write_text(json.dumps(result,indent=2))
    print(result)
if __name__=="__main__":main(Path(sys.argv[1]))
