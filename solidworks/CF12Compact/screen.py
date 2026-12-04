"""Oriented-box checks tied to the same component transforms as the native assemblies."""
import csv
import itertools
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from layout import DOCK, FRAMES, HERE, ID, OPTIONS, PITCH, ry, rz

sys.path.insert(0,str(HERE.parents[1]/"swarm-bots"))
from examples.mechanical_cad_screen import projected_gap


def rows(path):
    with path.open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


class Layout:
    def __init__(self):
        data=ET.parse(HERE/"layout.xml").getroot()
        self.groups={g.get("name"):g for g in data.findall("assembly")}
        self.bounds={"CC_CF12_6":([-10,-24.5,-22.9],[10,9.5,7.3]),
                     "MD_lower_tube":([-4,-5.25,36.05],[0,-1.25,51.5])}
        for part in data.findall("part"):
            points=[]
            for section in part.findall("section"):
                points.extend(np.fromstring(section.text,sep=" ").reshape(-1,3))
            for profile in part.findall("profile"):
                start=float(profile.get("start"))
                for loop in profile:
                    v=np.fromstring(loop.text,sep=" ")
                    if loop.tag=="circle":
                        xy=np.array([v[:2]-v[2],v[:2]+v[2]])
                    else: xy=v.reshape(-1,2)
                    for zz in (start,start+float(profile.get("depth"))):
                        points.extend([x,y,zz] for x,y in xy)
            self.bounds[part.get("name")]=(np.min(points,axis=0),np.max(points,axis=0))
        occ=rows(DOCK/"Verification/package_occupancy.csv")
        for row in occ:
            if row["group"]=="Electronics":
                self.bounds["MD_"+row["part"]]=self.row_box(row)
        # Outward-rounded enclosure of the Captured RT28AU mechanics incl. motor.
        # Validate against the exact native assembly if it becomes a limiting pair.
        self.bounds["RT28AU_Common_Head"]=([-10,-10,34],[10,10,54])

    @staticmethod
    def row_box(row):
        return ([float(row[k]) for k in ("xmin","ymin","zmin_pitch_mm")],
                [float(row[k]) for k in ("xmax","ymax","zmax_pitch_mm")])

    def boxes(self, name, R=ID,t=None, label=""):
        if t is None:t=np.zeros(3)
        if name in self.groups:
            out=[]
            for item in self.groups[name].findall("use"):
                tr=np.fromstring(item.get("pose"),sep=" ")
                out+=self.boxes(Path(item.get("src")).stem,R@tr[:9].reshape(3,3).T,
                                t+R@(tr[9:12]*1000),label+"/"+item.get("id"))
            return out
        a,b=map(np.array,self.bounds[name])
        return [(label,t+R@((a+b)/2),R,(b-a)/2)]


def transform(boxes,R,t):
    return [(n,t+R@p,R@f,h) for n,p,f,h in boxes]


def compare(left,right):
    # Vectorize both lists to keep the roll / radius search inexpensive.
    _,a,A,h=zip(*left)
    _,b,B,k=zip(*right)
    return projected_gap(np.array(a)[:,None],np.array(A)[:,None],np.array(h)[:,None],
                         np.array(b)[None,:],np.array(B)[None,:],np.array(k)[None,:])


def center_obstacles(model):
    fixed=model.boxes("CC_Electronics")
    fixed+=model.boxes("CC_Drawer",np.array([[0,0,1],[1,0,0],[0,1,0]]),np.array([-32.5,0,0]),"Drawer")
    fixed+=model.boxes("CC_Battery_cassette")
    for name,p,R,h in model.boxes("CC_Battery_cassette"):
        fixed.append(("Pull"+name,p+[45,0,0],R,h+[45,0,0]))
    return fixed


def choose_phase(model,variant):
    local=model.boxes("CC_"+variant+"_fixed")
    center=center_obstacles(model)
    for radius in range(48,95,2):
        kept=[]
        for n,F in enumerate(FRAMES):
            poses=[]
            for angle in range(0,360,15):
                R=F@rz(angle)
                boxes=transform(local,R,F[:,2]*radius)
                gap=compare(boxes,center).min()
                if gap>=.6:
                    poses.append((gap,angle,boxes))
            kept.append(sorted(poses,key=lambda x:-x[0]))
        if any(not v for v in kept):continue
        def fit(i,used):
            if i==4:return used
            for p in kept[i]:
                if all(compare(p[2],q[2]).min()>=.6 for q in used):
                    out=fit(i+1,used+[p])
                    if out:return out
            return None
        answer=fit(0,[])
        if answer:
            return radius,[p[1] for p in answer],min(p[0] for p in answer)
    raise RuntimeError("No static packaging candidate inside search")


if __name__=="__main__":
    model=Layout()
    for variant in OPTIONS:
        print(variant,choose_phase(model,variant),flush=True)
