"""Cut the calculated bearing profile on the three hooks of the isolated tolerance model."""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[2]/"Geometry"))
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCP.Geom import Geom_BezierCurve
from OCP.TColgp import TColgp_Array1OfPnt
from build_heads import BRepCheck_Analyzer, BRepOffsetAPI_ThruSections
from build_heads import combine, gp_Pnt, metrics, read_servo, write_step


def generate(profile, crown, output):
    coef=np.asarray(json.loads(profile.read_bytes())["coefficients"])
    start,blend,end=5.515,5.56,5.846
    radii=np.linspace(blend,end,65)
    angles=np.deg2rad(np.linspace(-13.30,13.30,19))
    def height(r,t):
        x=r-5.72
        y=t*5.66
        return np.array([1,x,y,x*x,x*y,y*y])@coef-crown*math.cos(math.pi*y/2.15)
    # Add a uniform positive allowance so the whole profile can be cut from
    # a flat shoulder. This stock removal adds to the axial take-up budget.
    offset=.0002-min(height(r,t) for r in radii for t in angles)
    rotor=read_servo(HERE/"broadfitworst26_lift_rotor.step")[0]
    original=metrics(rotor)[0]
    for clock in (0.,120.,240.):
        loft=BRepOffsetAPI_ThruSections(True,False,1e-7)
        for t in angles:
            angle=t+math.radians(clock)
            wire=BRepBuilderAPI_MakeWire()
            def point(r,z):
                return gp_Pnt(r*math.cos(angle),r*math.sin(angle),53.225+z)
            def curve(pairs):
                poles=TColgp_Array1OfPnt(1,len(pairs))
                for i,(r,z) in enumerate(pairs,1):
                    poles.SetValue(i,point(r,z))
                wire.Add(BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
            left=height(blend,t)+offset
            right=height(end,t)+offset
            slope=coef[1]+2*(blend-5.72)*coef[3]+t*5.66*coef[4]
            third=(blend-start)/3
            curve([(start,-.001),(start+third,-.001),(blend-third,left-third*slope),(blend,left)])
            curve([(blend,left),((blend+end)/2,left+slope*(end-blend)/2),(end,right)])
            for a,b in [((end,right),(end,-.06)),((end,-.06),(start,-.06)),((start,-.06),(start,-.001))]:
                wire.Add(BRepBuilderAPI_MakeEdge(point(*a),point(*b)).Edge())
            loft.AddWire(wire.Wire())
        loft.Build()
        if not loft.IsDone():
            raise ValueError("Bearing tool failed to loft")
        rotor=combine(rotor,loft.Shape(),cut=True)
    if not BRepCheck_Analyzer(rotor).IsValid():
        raise ValueError("Invalid sculpted hook")
    loss=original-metrics(rotor)[0]
    if loss<=0.:
        raise ValueError("Three-hook machining removed no material")
    output.mkdir(exist_ok=True,parents=True)
    write_step(output/"lift_rotor.step",[rotor])
    (output/"face_dimensions.json").write_text(json.dumps(dict(crown_mm=crown,coefficients=coef.tolist(),
        uniform_allowance_mm=offset,max_shoulder_cut_mm=max(height(r,t)+offset for r in radii for t in angles),
        removed_volume_mm3=loss,angular_station_count=len(angles),blend_radii_mm=[start,blend],
        cutter_outer_radius_mm=end),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--profile",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--crown",type=float,default=.010)
    a=p.parse_args()
    generate(a.profile,a.crown,a.output)
