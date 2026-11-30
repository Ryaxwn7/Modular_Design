"""Mechanical packaging of the foot controller in Pitch coordinates (mm)."""
import csv
import math
from pathlib import Path
import sys

import numpy as np
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakePolygon
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe
from OCP.GC import GC_MakeArcOfCircle
from OCP.gp import gp_Pnt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Drive"))
from build_drive import FACE, M, block, combine, metrics, moved, write_step


def box(lo, hi):
    lo, hi = np.asarray(lo), np.asarray(hi)
    return block((lo+hi)/2, (hi-lo)/2)


def motor_print():
    # A cut length of the stock 2.2 mm wide three-phase flex. It leaves the
    # motor radially, then uses three tangent quarter bends outside its body.
    y=M[1];z0=FACE-5.91-12.60-.08
    end_x=1.33
    r1,r2,r3=1.04,1.04,1.09
    x0=end_x+r1+r2+r3
    wire=BRepBuilderAPI_MakeWire()
    def point(x,z):return gp_Pnt(x,y,z)
    def line(a,b):wire.Add(BRepBuilderAPI_MakeEdge(point(*a),point(*b)).Edge())
    def arc(cx,cz,r,a,b):
        p=[point(cx+r*math.cos(t),cz+r*math.sin(t)) for t in np.deg2rad([a,(a+b)/2,b])]
        wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(*p).Value()).Edge())
    line((M[0],z0),(x0,z0))
    arc(x0,z0+r1,r1,-90,-180)
    x1=x0-r1; mid=36.78
    line((x1,z0+r1),(x1,mid))
    arc(x1-r2,mid,r2,0,90)
    x2=x1-r2;z2=mid+r2
    arc(x2,z2+r3,r3,-90,-180)
    line((end_x,z2+r3),(end_x,40.55))
    p=BRepBuilderAPI_MakePolygon()
    for dy,dz in [(-1.10,-.08),(1.10,-.08),(1.10,.08),(-1.10,.08)]:
        p.Add(gp_Pnt(M[0],y+dy,z0+dz))
    p.Close()
    return BRepOffsetAPI_MakePipe(wire.Wire(),BRepBuilderAPI_MakeFace(p.Wire()).Face()).Shape()


def controller():
    # U1 MCU; U2 reversible BLDC bridge; U3 adjustable 3 V buck; L1 and passives.
    # Envelopes include mounted height, solder and package tolerances.
    bodies = {
        "controller_substrate": (box((.15,-6.25,37.95),(.65,.25,48.25)), "pcb_fr4", 2.1),
        "controller_bond_film": (box((0.,-5.15,38.1),(.075,-1.35,43.55)), "adhesive", 1.4),
        "controller_insulator": (box((.075,-5.15,38.1),(.675,-1.35,43.55)), "polymer", 1.45),
        "controller_bond_outer": (box((.675,-5.15,38.1),(.75,-1.35,43.55)), "adhesive", 1.4),
    }
    sites = {
        "mcu": (-3.55,40.69,4.1,4.1,.70),
        "bridge": (-1.55,45.49,3.1,3.1,1.10),
        "buck": (-4.82,44.05,2.08,2.08,.90),
        "inductor": (-4.80,46.82,2.18,2.18,1.20),
        "input_caps": (-.50,41.72,.95,1.90,1.05),
        "output_caps": (-2.0,47.68,2.20,.82,.85),
        "logic_passives": (-.50,39.65,.95,1.65,.65),
        "current_shunts": (-3.44,38.27,2.4,.48,.37),
        "sense_network": (.93,39.75,.80,1.45,.50),
    }
    for name,(y,z,w,l,h) in sites.items():
        bodies["controller_"+name]=(box((.65,y-w/2,z-l/2),(.65+h,y+w/2,z+l/2)),"populated_package",5.)
    tab=box((.15,.19,38.89),(.65,M[1]+1.44,40.72))
    pcb,material,density=bodies["controller_substrate"]
    bodies["controller_substrate"]=(combine(pcb,tab),material,density)
    # Bonded overcap provides strain relief beyond the three exposed copper lands.
    cap=box((.65,M[1]-1.41,39.43),(.99,M[1]+1.41,40.18))
    cap=combine(cap,box((.64,M[1]-1.105,39.40),(.814,M[1]+1.105,40.22)),cut=True)
    bodies["controller_flex_clamp"]=(cap,"polymer",1.45)
    for name,(sh,mat,density) in list(bodies.items()):
        if name not in ("controller_bond_film","controller_bond_outer","controller_insulator"):
            bodies[name]=(moved(sh,dx=.60),mat,density)
    bodies["controller_motor_flex"]=(motor_print(),"copper_polyimide_bound",3.0)
    return bodies


def main():
    parts = HERE / "Parts"
    parts.mkdir(exist_ok=True)
    records=[]
    for name,(body,material,density) in controller().items():
        if not BRepCheck_Analyzer(body).IsValid():
            raise ValueError(f"{name} is invalid")
        volume,center=metrics(body)
        if volume<=0: raise ValueError(name)
        write_step(parts/(name+".step"),[body])
        records.append([name,"fixed",material,volume,*center,volume*density/1000])
    with (HERE/"electronics.csv").open("w",newline="") as f:
        w=csv.writer(f)
        w.writerow("part group material_basis volume_mm3 com_x_mm com_y_mm com_z_pitch_mm mass_bound_g".split())
        w.writerows(records)


if __name__=="__main__":
    main()
