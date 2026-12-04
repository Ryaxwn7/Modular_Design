"""Lengthen only the three straight stud necks above the original rotor supports."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Plane
from OCP.TopAbs import TopAbs_FACE

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[2]/"Geometry"))
import build_heads as h


def extend(source,target,advance):
    z=52.96
    rotor=h.read_servo(source)[0]
    slab=h.block(np.array([0.,0.,z+1]),np.array([7.,7.,1.]))
    upper=h.BRepAlgoAPI_Common(rotor,slab).Shape()
    result=h.combine(rotor,slab,cut=True)
    tips=h.TopExp_Explorer(upper,h.TopAbs_SOLID)
    count=0
    total_area=0.
    while tips.More():
        tip=tips.Current()
        faces=h.TopExp_Explorer(tip,TopAbs_FACE)
        sections=[]
        while faces.More():
            face=h.TopoDS.Face_s(faces.Current())
            surface=BRepAdaptor_Surface(face)
            if surface.GetType()==GeomAbs_Plane:
                plane=surface.Plane()
                if abs(abs(plane.Axis().Direction().Z())-1)<1e-7 and abs(plane.Location().Z()-z)<1e-7:
                    sections.append(face)
            faces.Next()
        if len(sections)!=1:
            raise ValueError("Missing straight stud-neck section")
        section=sections[0]
        properties=h.GProp_GProps()
        h.BRepGProp.SurfaceProperties_s(section,properties)
        total_area+=properties.Mass()
        neck=h.BRepPrimAPI_MakePrism(section,h.gp_Vec(0.,0.,advance)).Shape()
        result=h.combine(h.combine(result,neck),h.placed(tip,np.eye(3),np.array([0.,0.,advance])))
        count+=1
        tips.Next()
    solids=h.TopExp_Explorer(result,h.TopAbs_SOLID)
    shape=solids.Current()
    solids.Next()
    delta=h.metrics(shape)[0]-h.metrics(rotor)[0]
    if count!=3 or solids.More() or not h.BRepCheck_Analyzer(shape).IsValid() or abs(delta-advance*total_area)>.0001:
        raise ValueError("Stud extension failed the topology or swept-volume check")
    target.parent.mkdir(parents=True,exist_ok=True)
    h.write_step(target,[shape])
    target.with_suffix(".json").write_text(json.dumps(dict(extension_mm=advance,joined_necks=count,
                            neck_section_z_mm=z,added_volume_mm3=delta,added_mass_g=delta*.004650),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source",type=Path,required=True)
    p.add_argument("--target",type=Path,required=True)
    p.add_argument("--advance",type=float,default=.160)
    a=p.parse_args()
    extend(a.source,a.target,a.advance)
