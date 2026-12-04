"""Measure the affine tetrahedra where a completed combined proof found peak stress."""
import argparse
import csv
import itertools
import json
from pathlib import Path

import numpy as np

from rotor_contact import rotor_mesh
import receiver_lip_fem as passive


def report(study, component="rotor"):
    params = json.loads((study / "parameters.json").read_bytes())
    model = json.loads(Path(params["model"]).read_bytes())
    bearing=model.get("inner_bearing",{})
    extension=bearing.get("inward_extension_mm",0.)
    if component == "rotor":
        mesh = rotor_mesh(Path(params["formed_rotor"]), params["mesh"], params["active_site"],
                          5.67, .06, 2.05, 3.5, .085, params["face_mesh"],
                          split_flat=False, advance=model["hook_advance_mm"],inner_land="inner_bearing" in model,inner_extension=extension)
    else:
        loads=Path(__file__).resolve().parent
        passive.STEP,passive.BACK=loads/model["cap"],loads/model["back"]
        passive.WELD_FILES=[next(passive.BACK.parent.glob("*rim_laser_weld.step")),
                            *sorted(passive.BACK.parent.glob("*hub_plug_weld_*.step"))]
        passive.OUTER_ONLY=passive.NEAR_RIM_BAND=True
        passive.INNER_LAND="inner_bearing" in model
        passive.INNER_EXTENSION=extension
        passive.REFINE_PEER_LANDS=bool(extension or bearing.get("radial_relief"))
        passive.RIM_IN,passive.RIM_OUT=model["weld_radii_mm"]
        passive.RIM_MESH=.10
        passive.LIP_THICKNESS=model["lip_thickness_mm"]
        passive.OUTER_EDGE=model["receiver_edge_max_mm"]
        passive.LIP_MESH=params["face_mesh"]
        passive.START_DEG,passive.BEARING_LENGTH,passive.BEARING_WIDTH=20.5,2.2,.085
        mesh,_=passive.grid(params["mesh"],params["passive_site"],split_flat=not model["formed_receiver"])
    with (study / "mating_contact.csv").open() as f:
        peaks = list(csv.DictReader(f))
    result = []
    for peak in peaks:
        prefix=component+"_vertex_"
        points = mesh.p[:, mesh.t[:, int(peak[prefix+"tet"])]].T
        witness = np.array([float(peak[prefix+k+"_mm"]) for k in "xyz"])
        if np.min(np.linalg.norm(points-witness,axis=1)) > 1.e-7:
            raise ValueError("Regenerated mesh does not match the stress witness")
        edges = np.array([np.linalg.norm(a-b) for a,b in itertools.combinations(points,2)])
        volume = abs(np.linalg.det(points[1:]-points[0]))/6
        faces = [np.linalg.norm(np.cross(b-a,c-a))/2 for a,b,c in itertools.combinations(points,3)]
        result.append([peak["profile"],peak[prefix+"tet"],peak[prefix+"MPa"],
                       volume,edges.min(),edges.max(),3*volume/max(faces),
                       12*(3*volume)**(2/3)/sum(edges**2)])
    filename="hook_hotspot_mesh.csv" if component=="rotor" else "cap_hotspot_mesh.csv"
    with (study / filename).open("w", newline="") as f:
        writer=csv.writer(f)
        writer.writerow("profile element vertex_MPa volume_mm3 min_edge_mm max_edge_mm min_altitude_mm mean_ratio".split())
        writer.writerows(result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    parser.add_argument("--component",choices=("rotor","cap"),default="rotor")
    args=parser.parse_args()
    report(args.study,args.component)
