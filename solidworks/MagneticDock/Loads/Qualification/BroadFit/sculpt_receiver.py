"""Machine the three passive bearing lands while retaining the flat active hook."""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCP.Geom import Geom_BezierCurve
from OCP.TColgp import TColgp_Array1OfPnt

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[2]/"Geometry"))
from build_heads import BRepCheck_Analyzer, BRepOffsetAPI_ThruSections, combine, gp_Pnt, metrics, read_servo, write_step


def build(model, profile, crown, output, shoulder, outer, first_clock, end_relief=None, release_relief=0., source=None, blend_to_fillet=False, follow_support=False):
    cfg=json.loads(model.read_bytes())
    cap=read_servo(source or HERE.parents[1]/cfg["cap"])[0]
    old_volume=metrics(cap)[0]
    coef=json.loads(profile.read_bytes())["coefficients"]
    z0=53.56-cfg["lip_thickness_mm"]
    outer_height=outer_slope=0.
    cutter_floor=-.055
    if follow_support and not blend_to_fillet:
        raise ValueError("The radial runout needs an existing underside fillet")
    if blend_to_fillet:
        radius=cfg["receiver_underside_fillet_mm"]
        wall=cfg["receiver_fillet_wall_radius_mm"]
        offset=outer-(wall-radius)
        if not 0<offset<radius:
            raise ValueError("The exit must lie on the existing underside radius")
        leg=math.sqrt(radius**2-offset**2)
        # Exit just below the original circular surface, tangent to it.  A
        # cutter ending at the flat lip plane leaves a thin overhanging shelf.
        outer_height=leg-radius-.0003
        outer_slope=-offset/leg
        cutter_floor=-radius-.025
    inner=5.50
    if not inner<shoulder<outer:
        raise ValueError("Incorrect machining radii")
    if end_relief is not None:
        onset, finish, depth = end_relief
        if not 0 < onset < finish < 14 or not 0 < depth < .035:
            raise ValueError("End relief must reach its specified depth on the supported land")
    def nominal(r,deg):
        x=r-5.72
        y=math.radians(deg)*5.66
        height = (coef[0]+coef[1]*x+coef[2]*y+coef[3]*x*x+coef[4]*x*y+coef[5]*y*y
                  -crown*math.cos(math.pi*y/2.15))
        if end_relief is not None:
            fraction = min(1., max(0., (abs(deg)-onset)/(finish-onset)))
            height += depth*fraction**2*(3.-2.*fraction)
        return height
    offsets=np.linspace(-19,19,39)
    if release_relief < 0:
        raise ValueError("Release clearance must remove material")
    allowance=.0003-min(nominal(r,d) for d in offsets for r in np.linspace(inner,shoulder,50))+release_relief
    clocks=[first_clock+i*120 for i in range(3)]
    for clock in clocks:
        tool=BRepOffsetAPI_ThruSections(True,False,1e-7)
        tool.SetMaxDegree(3)
        for deg in offsets:
            a=math.radians(clock-deg)
            s=max(0.,min(1.,(19.-abs(deg))/5.))
            taper=s*s*(3.-2.*s)
            def point(r,z):
                return gp_Pnt(r*math.cos(a),r*math.sin(a),z0+z)
            def elevation(r):
                return (nominal(r,deg)+allowance)*taper-(.012*(1-taper) if blend_to_fillet else 0.)
            def slope(r):
                return (coef[1]+2*coef[3]*(r-5.72)+coef[4]*math.radians(deg)*5.66)*taper
            wire=BRepBuilderAPI_MakeWire()
            def add_curve(pairs):
                poles=TColgp_Array1OfPnt(1,len(pairs))
                for i,(r,z) in enumerate(pairs,1):
                    poles.SetValue(i,point(r,z))
                wire.Add(BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
            add_curve([(inner,elevation(inner)),((inner+shoulder)/2,elevation(inner)+slope(inner)*(shoulder-inner)/2),
                       (shoulder,elevation(shoulder))])
            if follow_support:
                def surface(r):
                    radial=max(0.,r-(wall-radius))
                    leg=math.sqrt(radius*radius-radial*radial)
                    stock=leg-radius-.0003
                    t=(r-shoulder)/(outer-shoulder)
                    blend=t*t*(3-2*t)
                    rate=6*t*(1-t)/(outer-shoulder)
                    height=elevation(r)
                    return ((1-blend)*height+blend*stock,
                            (1-blend)*slope(r)-blend*radial/leg+rate*(stock-height))
                # Include the exact tangent station where the flat stock gives
                # way to the circular support, then follow the radius to the exit.
                stops=sorted({shoulder,outer,*[r for r in (wall-radius,wall-.050,wall-.020,wall-.009)
                                              if shoulder<r<outer]})
                for left,right in zip(stops,stops[1:]):
                    third=(right-left)/3
                    zl,sl=surface(left);zr,sr=surface(right)
                    add_curve([(left,zl),(left+third,zl+third*sl),(right-third,zr-third*sr),(right,zr)])
            else:
                third=(outer-shoulder)/3
                add_curve([(shoulder,elevation(shoulder)),(shoulder+third,elevation(shoulder)+third*slope(shoulder)),
                           (outer-third,outer_height-third*outer_slope),(outer,outer_height)])
            chain=[(outer,outer_height),(outer,cutter_floor),(inner,cutter_floor),(inner,elevation(inner))]
            for p,q in zip(chain,chain[1:]):
                wire.Add(BRepBuilderAPI_MakeEdge(point(*p),point(*q)).Edge())
            tool.AddWire(wire.Wire())
        tool.Build()
        if not tool.IsDone():
            raise ValueError("Receiver cutter failed to loft")
        cap=combine(cap,tool.Shape(),cut=True)
    loss=old_volume-metrics(cap)[0]
    if loss<=0. or not BRepCheck_Analyzer(cap).IsValid():
        raise ValueError("Invalid machined receiver")
    output.mkdir(parents=True,exist_ok=True)
    target=output/"receiver_plate.step"
    write_step(target,[cap])
    cfg["cap"]=target.resolve().relative_to(HERE.parents[1]).as_posix()
    cfg["formed_receiver"]=True
    cfg["face_dimensions"]={"clock_deg":clocks,"coefficients":coef,"crown_mm":crown,
                            "radial_fade_mm":[shoulder,outer],
                            "uniform_allowance_mm":allowance,"removed_mm3":loss}
    if end_relief is not None:
        cfg["face_dimensions"]["end_relief"] = dict(start_deg=onset, full_depth_deg=finish, depth_mm=depth)
    if release_relief:
        cfg["lip_thickness_mm"]-=release_relief
        cfg["machined_release_clearance"]=dict(axial_mm=release_relief,source_plane_z_mm=z0,
                                                full_radial_limit_mm=shoulder,fade_radial_limit_mm=outer)
    if blend_to_fillet:
        cfg["release_cutter_exit"]=dict(radius_mm=outer,z_mm=z0+outer_height,slope=outer_slope,
                                        cutter_floor_z_mm=z0+cutter_floor,radial_blend_start_mm=shoulder)
        if follow_support:
            cfg["release_cutter_exit"]["follows_stock_radius_mm"]=radius
    (output/"model.json").write_text(json.dumps(cfg,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model",type=Path,required=True)
    p.add_argument("--profile",type=Path,required=True)
    p.add_argument("--crown",type=float,default=.009)
    p.add_argument("--transition-start",type=float,default=5.84)
    p.add_argument("--transition-end",type=float,default=5.88)
    p.add_argument("--clock",type=float,default=34.)
    p.add_argument("--end-relief", type=float, nargs=3, metavar=("START_DEG","FULL_DEG","DEPTH_MM"))
    p.add_argument("--release-relief",type=float,default=0.,help="Lift the bearing surface to clear the unloading stroke, mm")
    p.add_argument("--source",type=Path,help="Matching unfinished stock when building an editable receiver")
    p.add_argument("--blend-to-fillet",action="store_true",help="Run the cutter tangentially out into the underside fillet")
    p.add_argument("--follow-support",action="store_true",help="Blend into the actual circular support along its radial arc")
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    build(a.model,a.profile,a.crown,a.output,a.transition_start,a.transition_end,a.clock,a.end_relief,a.release_relief,a.source,a.blend_to_fillet,a.follow_support)
