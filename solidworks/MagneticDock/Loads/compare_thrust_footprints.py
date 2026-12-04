"""Locate baseline thrust reactions on the machined rotor stock before re-solving equilibrium."""
import argparse
import csv
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Dir,gp_Lin,gp_Pnt

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"Geometry"))
from build_heads import read_servo,rz


def datum_query(file):
    q=IntCurvesFace_ShapeIntersector();q.Load(read_servo(file)[0],1e-8)
    @lru_cache(maxsize=None)
    def height(x,y):
        q.Perform(gp_Lin(gp_Pnt(x,y,52.135),gp_Dir(0,0,1)),-.045,.025)
        if not q.IsDone():
            raise ValueError("Rotor wing height query failed")
        hits=[q.Pnt(i).Z() for i in range(1,q.NbPnt()+1)]
        return max(hits,default=None)
    return height


def run(joint,before,after,output):
    height,new_height=map(datum_query,(before,after))
    hashes={}
    for p in (before,after,Path(__file__)):
        hashes[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
    rows=[]
    for d in [joint,*sorted((joint/"Form").iterdir())]:
        path=d/"engaged_thrust_seats.csv";load=d/"joint_faces.json"
        source=json.loads(load.read_bytes())["inputs"]
        if hashes[str(before)] not in source.values():
            raise ValueError("The reference calculation used a different rotor")
        hashes[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
        sums=dict(relieved_N=0.,unchanged_N=0.,unmapped_N=0.)
        with path.open() as stream:
            for r in csv.DictReader(stream):
                if float(r["normal_sign"])<0:continue
                x,y,_=rz(-26.)@np.array([float(r["x_mm"]),float(r["y_mm"]),0.])
                a,b=height(x,y),new_height(x,y)
                delta=None if a is None or b is None else a-b
                key="unmapped_N" if delta is None else ("relieved_N" if delta>.025 else "unchanged_N")
                sums[key]+=float(r["reaction_N"])
        rows.append(dict(profile="flat" if d==joint else d.name,**sums))
    output.parent.mkdir(exist_ok=True,parents=True)
    with output.open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
    output.with_suffix(".json").write_text(json.dumps(dict(inputs=hashes,
        scope="Original positive thrust samples projected onto both exact pre-lift solids. Forces are baseline weights, not the trial rotor's redistributed reactions."),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("joint","before","after","output"):p.add_argument(name,type=Path)
    a=p.parse_args();run(a.joint,a.before,a.after,a.output)
