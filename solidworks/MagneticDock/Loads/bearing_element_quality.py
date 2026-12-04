"""Inspect the actual tetrahedron supplying each receiver stress maximum."""
import argparse
import csv
import hashlib
import io
import itertools
import json
from pathlib import Path

import numpy as np


def check(study,output):
    path=study/"pressure_mesh.npz"
    with np.load(path) as data:
        xyz=data["peer_xyz"].T
        cells=data["peer_tets"].T
        count=int(data["cap_elements"])
    verts=xyz[cells[:count]]
    lengths=np.stack([np.linalg.norm(verts[:,i]-verts[:,j],axis=1)
                      for i,j in itertools.combinations(range(4),2)],axis=1)
    volumes=abs(np.linalg.det(verts[:,1:]-verts[:,:1]))/6
    quality=12*(3*volumes)**(2/3)/(lengths*lengths).sum(axis=1)
    table=(study/"mating_contact.csv").read_bytes()
    rows=[]
    for record in csv.DictReader(io.StringIO(table.decode("utf-8-sig"))):
        i=int(record["cap_vertex_tet"])
        if not 0<=i<count: raise ValueError("Stress element is outside the receiver region")
        witness=verts[i]
        peak=np.array([float(record["cap_vertex_"+k+"_mm"]) for k in "xyz"])
        if np.min(np.linalg.norm(witness-peak,axis=1))>1e-8:
            raise ValueError("Peak location does not belong to the stored element")
        areas=np.array([.5*np.linalg.norm(np.cross(witness[b]-witness[a],witness[c]-witness[a]))
                        for a,b,c in itertools.combinations(range(4),3)])
        rows.append(dict(profile=record["profile"],peak_MPa=float(record["cap_vertex_MPa"]),
                    element=i,short_edge_mm=lengths[i].min(),long_edge_mm=lengths[i].max(),
                    min_altitude_mm=3*volumes[i]/areas.max(),volume_mm3=volumes[i],
                    mean_ratio=quality[i],percentile_in_receiver=100*np.mean(quality<quality[i])))
    with output.open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
    output.with_suffix(".json").write_text(json.dumps(dict(
        source_table_sha256=hashlib.sha256(table).hexdigest(),mesh_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        cap_elements=count,minimum_mean_ratio=quality.min(),median_mean_ratio=np.median(quality),
        scope="Mean-ratio shape measure equals one for an equilateral tet. All computed stress extrema are retained."),
        indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("study",type=Path);p.add_argument("output",type=Path)
    a=p.parse_args();check(a.study,a.output)
