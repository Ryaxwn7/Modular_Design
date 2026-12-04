"""Rebuild both contact meshes and inspect element shapes at the reported peaks."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import receiver_lip_fem as passive
from rotor_contact import rotor_mesh


def audit(study):
    parameters=json.loads((study/"parameters.json").read_bytes())
    cfg=json.loads(Path(parameters["model"]).read_bytes())
    height,face,angle=(parameters[k] for k in ("mesh","face_mesh","passive_site"))
    passive.STEP=passive.HERE/cfg["cap"]
    passive.BACK=passive.HERE/cfg["back"]
    passive.WELD_FILES=[next(passive.BACK.parent.glob("*rim_laser_weld.step")),
                        *sorted(passive.BACK.parent.glob("*hub_plug_weld_*.step"))]
    passive.OUTER_ONLY=passive.NEAR_RIM_BAND=True
    passive.RIM_IN,passive.RIM_OUT=cfg["weld_radii_mm"]
    passive.RIM_MESH=.10
    passive.LIP_THICKNESS=cfg["lip_thickness_mm"]
    passive.OUTER_EDGE=cfg["receiver_edge_max_mm"]
    passive.LIP_MESH=face
    passive.START_DEG,passive.BEARING_LENGTH,passive.BEARING_WIDTH=20.5,2.2,.085
    # Gmsh can return an undefined node tag inside the sorted tag range.
    # Verify identity before searchsorted in both mesh importers.
    api=passive.gmsh.model.mesh
    original=api.getElementsByType
    def checked_elements(*args,**kwargs):
        ids,connectivity=original(*args,**kwargs)
        missing=np.setdiff1d(connectivity,api.getNodes()[0])
        if len(missing):
            raise ValueError(f"Connectivity refers to unknown nodes {missing[:12]}")
        return ids,connectivity
    api.getElementsByType=checked_elements
    try:
        receiver,split=passive.grid(height,angle,split_flat=False)
        rotor=rotor_mesh(Path(parameters["formed_rotor"]),height,parameters["active_site"],
                         5.67,.06,2.05,3.5,.085,face,split_flat=False,advance=cfg["hook_advance_mm"])
    finally:
        api.getElementsByType=original
    with (study/"mating_contact.csv").open() as stream:
        cases=list(csv.DictReader(stream))
    results=[]
    for name,mesh in (("rotor",rotor),("cap",receiver),("back_and_weld",receiver)):
        xyz=mesh.p[:,mesh.t].transpose(2,1,0)
        for row in cases:
            idx=int(row[name+"_vertex_tet"])
            if name=="cap" and idx>=split or name=="back_and_weld" and idx<split:
                raise ValueError("Wrong material at peak")
            pt=xyz[idx]
            hot=np.array([float(row[name+"_vertex_"+k+"_mm"]) for k in "xyz"])
            if np.linalg.norm(pt-hot,axis=1).min()>1e-7:
                raise ValueError("Regenerated peak element is different")
            lengths=np.array([np.linalg.norm(pt[i]-pt[j]) for i in range(4) for j in range(i)])
            det=abs(np.linalg.det(pt[1:]-pt[0]))
            if det<=0:
                raise ValueError("Zero-volume peak tet")
            # Mean-ratio quality is one for a regular tet and approaches zero for a sliver.
            quality=12*(det/2)**(2/3)/(lengths@lengths)
            results.append(dict(body=name,profile=row["profile"],vertex_MPa=float(row[name+"_vertex_MPa"]),
                element=idx,volume_mm3=det/6,mean_ratio=quality,min_edge_mm=lengths.min(),max_edge_mm=lengths.max()))
    (study/"mesh_quality.json").write_text(json.dumps(dict(hot_elements=results,
        inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in
                (study/"inputs.json",study/"parameters.json",study/"mating_contact.csv",Path(__file__))}),indent=2))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    audit(parser.parse_args().study)
