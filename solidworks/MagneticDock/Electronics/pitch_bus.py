"""Three-net rolling flex across Pitch, including both terminations (Pitch pivot mm).

Roll centre angle satisfies constant developed length at every joint angle.
Positive pitch is rotation about +Y. Yaw-side parts are expressed at the Pitch
pivot with zero Pitch, for placement on the parent Yaw link.
"""
import csv
import math
from pathlib import Path
import numpy as np
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeWire
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe
from OCP.GC import GC_MakeArcOfCircle
from OCP.gp import gp_Pnt
from build_electronics import HERE, box, metrics, write_step
from build_drive import cylinder, combine
from examples.mechanical_pitch_harness import cable_path

RI, RO, Y = 6.3,12.5,-21.25
WIDTH, THICK = 1.50,.075
RROLL=(RO-RI)/2
T_FIXED=math.pi
T_TURN0=math.radians(245)


def radial(a):
    return np.array([math.sin(a),0.,math.cos(a)])


def tangent(a):
    return np.array([math.cos(a),0.,-math.sin(a)])


def flex_parameters(degrees):
    start=math.radians(degrees)
    turn=T_TURN0+RI*start/(RI+RO)
    return start,turn,RI*(turn-start)+math.pi*RROLL+RO*(turn-T_FIXED)


def arc_wire(w,fn,start,end):
    stops=np.linspace(start,end,math.ceil(abs(end-start)/(math.pi/2))+1)
    for a,b in zip(stops,stops[1:]):
        curve=GC_MakeArcOfCircle(*[gp_Pnt(*fn(t)) for t in (a,(a+b)/2,b)]).Value()
        w.Add(BRepBuilderAPI_MakeEdge(curve).Edge())


def flex(degrees):
    start,turn,_=flex_parameters(degrees)
    base=np.array([0.,Y,0.])
    mid=base+.5*(RI+RO)*radial(turn)
    path=BRepBuilderAPI_MakeWire()
    arc_wire(path,lambda a:base+RI*radial(a),start,turn)
    arc_wire(path,lambda a:mid-RROLL*math.cos(a)*radial(turn)+RROLL*math.sin(a)*tangent(turn),0,math.pi)
    arc_wire(path,lambda a:base+RO*radial(a),turn,T_FIXED)
    poly=BRepBuilderAPI_MakePolygon()
    for t,y in ((-1,-1),(-1,1),(1,1),(1,-1)):
        poly.Add(gp_Pnt(*(base+(RI+t*THICK/2)*radial(start)+[0,y*WIDTH/2,0])))
    poly.Close()
    return BRepOffsetAPI_MakePipe(path.Wire(),BRepBuilderAPI_MakeFace(poly.Wire()).Face()).Shape()


def washer(ri,ro,y0,y1):
    return combine(cylinder((0,y0,0),(0,1,0),ro,y1-y0),
                   cylinder((0,y0-.01,0),(0,1,0),ri,y1-y0+.02),cut=True)


def fixed_and_moving():
    # Open at the fork side for the moving termination. A radial yoke foot
    # supports the two-track guide behind the negative-Y fork arm.
    side=washer(5.88,12.94,-22.45,-22.17)
    outer=washer(12.66,12.94,-22.32,-20.31)
    outer=combine(outer,box((-.45,-22.43,-13.02),(5.,-20.22,-11.4)),cut=True)
    side=combine(side,outer)
    # Stay inside the dynamic ring's hollow centre or behind its backing disk.
    # At z=-8.8 the moving ribbon can cross; route support forward on the inside,
    # then along the Yoke's outward surface. Keep narrow fork-side clearance.
    rail=box((-.94,-20.23,-9.26),(.94,-17.30,-8.34))
    post=box((-.75,-22.34,-13.48),(.75,-19.98,-12.99))
    back=box((-.75,-22.44,-13.4),(.75,-22.20,-12.64))
    link=box((-.80,-20.25,-13.28),(.80,-19.98,-8.35))
    side=combine(combine(combine(combine(side,back),post),link),rail)
    # The rotor guide bonds to the negative-Y face of the fork. The cleat at
    # z=4.8 avoids the existing support cross-pin and joins the inner guide.
    inner=washer(5.80,6.15,-22.02,-20.32)
    inner=combine(inner,box((-1.76,-22.12,6.02),(.35,-20.22,6.46)),cut=True)
    inner=combine(inner,box((-.72,-20.55,5.68),(.72,-19.10,6.06)))
    # AWG-sized insulated trifilar harness modeled by its common outer diameter.
    # Orthogonal sections use true tangent arcs. Nonmoving solder tails join the flex.
    move_pts=np.array([[0.,Y,RI],[-1.35,Y,RI],[-1.35,-19.45,RI],[-1.35,-19.45,37.69],[-1.35,-6.51,37.69],
                       [1.44,-6.51,37.69],[1.44,-6.51,38.24],[1.44,-5.62,38.24]])
    moving=cable_path(move_pts,.22,.19)[0]
    # Joint to the original R15 rotating-side loom via an in-line three-net tap.
    # The last end reaches the surface of the R15 jacket centred at (13,-11.95,-2).
    static_pts=np.array([[0.,Y,-RO],[2.75,-21.25,-12.50],[2.75,-8.75,-12.50],
                         [13.,-8.75,-12.50],[13.,-8.75,-3.10]])
    static=cable_path(static_pts,.45,.19)[0]
    # Three lands clip the fixed loom to the moving fork and crossbar.
    parts={
        "pitch_bus_guide":(side,"bus_yaw",1.45),
        "pitch_bus_rotor":(inner,"bus_pitch",1.45),
        "pitch_bus_moving_tail":(moving,"bus_pitch",8.96),
        "pitch_bus_fixed_tail":(static,"bus_yaw",8.96),
    }
    for i,z in enumerate([10.0,30.0]):
        clip=box((-1.76,-19.80,z-.44),(-.94,-19.10,z+.44))
        parts[f"pitch_bus_fork_clip_{i+1}"]=(combine(clip,moving,cut=True),"bus_pitch",1.45)
    for deg,label in [(0,"neutral"),(120,"plus120"),(-120,"minus120")]:
        parts["pitch_bus_flex_"+label]=(flex(deg),"bus_"+label,3.0)
    return parts


def main():
    parts=HERE/"BusParts";parts.mkdir(exist_ok=True)
    rows=[]
    for name,(shape,group,density) in fixed_and_moving().items():
        if not BRepCheck_Analyzer(shape).IsValid():raise ValueError(name)
        volume,center=metrics(shape)
        write_step(parts/(name+".step"),[shape])
        rows.append([name,group,density,volume,*center,volume*density/1000])
    with (HERE/"pitch_bus.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow("part group density_g_cm3 volume_mm3 com_x_mm com_y_mm com_z_pitch_mm mass_bound_g".split());w.writerows(rows)
    with (HERE/"flex_motion.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow("pitch_deg inner_arc_deg outer_arc_deg roll_angle_deg developed_length_mm min_bend_radius_mm".split())
        for deg in range(-120,121):
            s,t,length=flex_parameters(deg)
            assert 0<t-s<2*math.pi and T_FIXED<t<T_FIXED+2*math.pi
            assert abs(length-flex_parameters(0)[2])<1e-10
            w.writerow([deg,math.degrees(t-s),math.degrees(t-T_FIXED),math.degrees(t),length,RROLL])


if __name__=="__main__": main()
