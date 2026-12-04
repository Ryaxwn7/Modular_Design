"""Route the two limiting inboard braces around supplier solids, using native neutral meshes."""
import itertools
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import fcl
import numpy as np
from native_study import Scene, gap
from layout import HERE


def prism(sections):
    tris=[[0,1,2],[2,3,0]]
    for i in range(len(sections)-1):
        for k in range(4):
            a=4*i+k;b=4*i+(k+1)%4
            tris.extend([[a,b,b+4],[a,b+4,a+4]])
    start=4*(len(sections)-1)
    tris.extend([[start,start+2,start+1],[start,start+3,start+2]])
    mesh=fcl.BVHModel()
    mesh.beginModel(len(tris),4*len(sections))
    mesh.addSubModel(np.vstack(sections),np.array(tris,dtype=np.int32));mesh.endModel()
    return fcl.CollisionObject(mesh)


def search(folder,variant):
    scene=Scene(folder,variant)
    root=ET.parse(HERE/"layout.xml")
    node=root.find(f"part[@name='CC_{variant}_brace_1']")
    ss=[np.fromstring(s.text,sep=" ").reshape(-1,3) for s in node.findall("section")]
    env=scene.object(lambda n,k:k not in {"CC_Drawer",f"CC_{variant}_brace_1"} and
                     not (k=="CC_Shoulder_anchor" and n.startswith(f"CC_{variant}_fixed-1/")))
    start,mid,end=ss[0],ss[1],ss[-1]
    best=None
    for y,dx,dy in itertools.product(range(-14,15,4),(0,4),(-4,0,4)):
        s=start+[0,y-start[:,1].mean(),0]
        m=s+[dx,dy,12]
        if gap(prism([s,m]),env)<.7:continue
        for offset in itertools.product((-10,0,10),repeat=3):
            center=(m.mean(axis=0)+end.mean(axis=0))/2+offset
            waypoint=end-end.mean(axis=0)+center
            sections=[s,m,waypoint,end]
            g=gap(prism(sections),env)
            length=sum(np.linalg.norm((a-b).mean(axis=0)) for a,b in zip(sections,sections[1:]))
            if g>.7 and (best is None or best[0]>length):
                best=(length,g,y,dx,dy,center.tolist())
    print(variant,best,flush=True)


if __name__=="__main__":
    for variant in ("A","B"):search(Path(sys.argv[1]),variant)
