"""Verify the four binary print meshes after merging vertices on a 0.0001 mm grid."""
import csv
import struct
from pathlib import Path
import numpy as np

root=Path(__file__).resolve().parent
rows=[]
for path in sorted(root.glob("*.stl")):
    raw=path.read_bytes()
    n=struct.unpack_from("<I",raw,80)[0]
    assert len(raw)==84+50*n
    record=np.dtype([("normal","<f4",(3,)),("xyz","<f4",(3,3)),("att","<u2")])
    xyz=np.frombuffer(raw,dtype=record,offset=84)["xyz"].astype(float)
    pts,idx=np.unique(np.rint(xyz.reshape(-1,3)*10000).astype(int),axis=0,return_inverse=True)
    tri=idx.reshape(-1,3)
    good=np.all(tri!=np.roll(tri,1,axis=1),axis=1)
    tri=tri[good]
    edges=np.vstack([tri[:,[0,1]],tri[:,[1,2]],tri[:,[2,0]]])
    _,edge_idx,count=np.unique(np.sort(edges,axis=1),axis=0,return_inverse=True,return_counts=True)
    winding=np.bincount(edge_idx,weights=np.sign(edges[:,1]-edges[:,0]))
    volume=np.einsum("ij,ij->i",xyz[:,0],np.cross(xyz[:,1],xyz[:,2])).sum()/6
    rows.append(dict(stl=path.name,triangles=n,degenerate_welded=n-len(tri),
                     edges_without_two_faces=np.count_nonzero(count!=2),
                     inconsistent_edges=np.count_nonzero(winding),volume_mm3=volume))
with (root/"print_mesh.csv").open("w",newline="") as f:
    w=csv.DictWriter(f,rows[0]);w.writeheader();w.writerows(rows)
assert all(r["edges_without_two_faces"]==0 and r["inconsistent_edges"]==0 and r["volume_mm3"]>0 for r in rows)
