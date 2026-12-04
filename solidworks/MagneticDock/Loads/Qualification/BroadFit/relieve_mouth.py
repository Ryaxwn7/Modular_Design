"""Machine the twelve outer mouth corners using an axial circular cutter."""
import argparse
import json
import math
import sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "Geometry"))
from build_heads import BRepCheck_Analyzer, combine, cylinder, metrics, placed, read_servo, ring, write_step, xy
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire
from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol
from OCP.Geom import Geom_BezierCurve
from OCP.GC import GC_MakeArcOfCircle
from OCP.TColgp import TColgp_Array1OfPnt
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt


def support_band(start, thickness, transition, land, hook_clearance):
    # Increase depth only outside the hook sweep. The radial transition
    # meets both flats tangentially to avoid a step at the supported lip.
    z=53.56-.334
    end=start+transition
    def pt(r,h):return gp_Pnt(r,0.,h)
    w=BRepBuilderAPI_MakeWire()
    if hook_clearance:
        # Match the rounded outer envelope of the translating hook. Continue
        # axially outside its largest radius, then blend into the thick rim.
        rad=.038
        low=.040
        wall=start+rad
        end=wall+low
        q=math.sqrt(.5)
        A=pt(start,z-land);B=pt(wall,z-land-rad)
        C=pt(wall,z-thickness+low);D=pt(end,z-thickness)
        w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(A,pt(start+rad*q,z-land-rad+rad*q),B).Value()).Edge())
        w.Add(BRepBuilderAPI_MakeEdge(B,C).Edge())
        w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(C,pt(end-low*q,z-thickness+low*(1-q)),D).Value()).Edge())
    else:
        curve=TColgp_Array1OfPnt(1,4)
        for i,(r,h) in enumerate([(start,z-land),(start+.46*transition,z-land),
                                  (end-.46*transition,z-thickness),(end,z-thickness)],1):
            curve.SetValue(i,pt(r,h))
        w.Add(BRepBuilderAPI_MakeEdge(Geom_BezierCurve(curve)).Edge())
    chain=[(end,z-thickness),(6.14,z-thickness),(6.14,53.405),(5.59,53.405),
           (5.59,z-land),(start,z-land)]
    for a,b in zip(chain,chain[1:]):
        w.Add(BRepBuilderAPI_MakeEdge(pt(*a),pt(*b)).Edge())
    return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire()).Face(),
                                 gp_Ax1(pt(0.,0.),gp_Dir(0.,0.,1.))).Shape()


def carrier_clearance(extra=0.):
    # Upper bound on the moving outer root ellipse, including a .029 mm
    # journal translation and a .009 mm cutting allowance at full take-up.
    def radius(z):
        dz=np.clip((z-(53.56-1.425+.830))/.280,0.,1.)
        return 5.575+.038+extra+.215*(1.-math.sqrt(max(0.,1.-(1.-dz)**2)))
    w=BRepBuilderAPI_MakeWire()
    # Endpoints and quadratic rational midpoint reproduce the actual ellipse.
    from OCP.TColStd import TColStd_Array1OfReal
    lo=53.56-1.425+.830
    hi=lo+.280
    def pt(r,z):return gp_Pnt(r,0.,z)
    poles=TColgp_Array1OfPnt(1,3);weights=TColStd_Array1OfReal(1,3)
    for i,(r,z,weight) in enumerate([(radius(lo),lo,1.),(radius(hi),lo,math.sqrt(.5)),(radius(hi),hi,1.)],1):
        poles.SetValue(i,pt(r,z));weights.SetValue(i,weight)
    w.Add(BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles,weights)).Edge())
    chain=[(radius(hi),hi),(radius(hi),53.40),(5.54,53.40),(5.54,52.94),(radius(lo),52.94),(radius(lo),lo)]
    for a,b in zip(chain,chain[1:]):
        w.Add(BRepBuilderAPI_MakeEdge(pt(*a),pt(*b)).Edge())
    return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire()).Face(),gp_Ax1(pt(0.,0.),gp_Dir(0.,0.,1.))).Shape()


def build(radius, thickness, rib_start=None, transition=.13, land=0., clear_throat=False, hook_clearance=False,
          clear_carrier=False,finish_throat=False):
    cfg = json.loads((HERE/"model.json").read_bytes())
    loads = HERE.parents[1]
    source = read_servo(loads/cfg["cap"])[0]
    cap = source
    if thickness:
        # Copy only the outer load land into the undercut. Its face datum,
        # central hub, outside diameter and weld interface keep their locations.
        band=(support_band(rib_start,thickness,transition,land,hook_clearance) if rib_start is not None
              else ring(5.59,6.14,52.99,53.405))
        material=BRepAlgoAPI_Common(placed(cap,np.eye(3),np.array([0.,0.,-thickness])),band)
        if not material.IsDone():
            raise ValueError("Outer land intersection failed")
        added=material.Shape()
        if clear_carrier:
            added=combine(added,carrier_clearance(),cut=True)
        cap=combine(cap,added)
        cfg["lip_thickness_mm"]=.334+(land if rib_start is not None else thickness)
    for center in (range(0,360,60) if radius else ()):
        for side in (-1,1):
            angle = center+side*math.degrees(1.24/5.)
            cutter = cylinder((*xy(5.91,angle),52.70),(0.,0.,1.),radius,1.0)
            cap = combine(cap,cutter,cut=True)
    if clear_throat:
        # A loaded rotor at its journal clearance touches the lower mouth
        # corner at R5.60, at +/-14.2 degrees and Z53.184..53.205.
        for center in range(0,360,60):
            for side in (-1,1):
                angle=center+side*math.degrees(1.24/5.)
                cap=combine(cap,cylinder((*xy(5.598,angle),53.145),(0.,0.,1.),.082,.067),cut=True)
    if finish_throat:
        # Finish the guide-slot side of the original shoulder where the
        # housing and the reinforced insert both border the moving carrier.
        tool=BRepAlgoAPI_Common(carrier_clearance(.010),ring(5.58,5.66,53.172,53.225))
        if not tool.IsDone():
            raise ValueError("Throat finishing cutter failed")
        cap=combine(cap,tool.Shape(),cut=True)
    if not BRepCheck_Analyzer(cap).IsValid():
        raise ValueError("Invalid relieved receiver")
    out = HERE / f"Mouth_R{round(1000*radius):03d}"
    if thickness:
        out=out.with_name(out.name+f"_T{round(1000*thickness):03d}")
    if rib_start is not None:
        out=out.with_name(out.name+f"_Rib{round(1000*rib_start):04d}")
        if land or transition!=.13 or clear_throat:
            out=out.with_name(out.name+f"_Blend{round(1000*transition)}_Land{round(1000*land)}"+("_Clear" if clear_throat else ""))
        if hook_clearance:
            out=out.with_name(out.name+"_Sweep")
    if clear_carrier:
        out=out.with_name(out.name+"_Carrier")
    if clear_throat and rib_start is None:
        out=out.with_name(out.name+"_Clear")
    if finish_throat:
        out=out.with_name(out.name+"_Slot")
    out.mkdir(exist_ok=True)
    target=out/"receiver_plate.step"
    write_step(target,[cap])
    cfg["cap"]=target.relative_to(loads).as_posix()
    (out/"model.json").write_text(json.dumps(cfg,indent=2))
    print("Removed mm3",metrics(source)[0]-metrics(cap)[0])


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--radius",type=float,default=.16)
    parser.add_argument("--thicken",type=float,default=0.)
    parser.add_argument("--rib-start",type=float,help="Taper the added thickness outside this radius, in mm")
    parser.add_argument("--transition",type=float,default=.13)
    parser.add_argument("--land",type=float,default=0.)
    parser.add_argument("--clear-throat",action="store_true")
    parser.add_argument("--hook-clearance",action="store_true")
    parser.add_argument("--clear-carrier",action="store_true")
    parser.add_argument("--finish-throat",action="store_true")
    args=parser.parse_args()
    build(args.radius,args.thicken,args.rib_start,args.transition,args.land,args.clear_throat,args.hook_clearance,args.clear_carrier,args.finish_throat)
