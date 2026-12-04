"""Prepare the rotor up to the plane where its editable SolidWorks tip extrusion starts."""
import argparse
import json
import sys
from pathlib import Path
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[2]/"Geometry"))
from build_heads import BRepAlgoAPI_Common,BRepCheck_Analyzer,block,metrics,read_servo,write_step
from check_stroke import bounds


def blank(source,output,depth):
    rotor=read_servo(source)[0]
    top=bounds(rotor)[1,2]
    bottom=top-depth
    keep=block(np.array([0.,0.,bottom-2.]),np.array([7.,7.,2.]))
    shape=BRepAlgoAPI_Common(rotor,keep).Shape()
    if not BRepCheck_Analyzer(shape).IsValid():
        raise ValueError("Invalid rotor extrusion blank")
    output.parent.mkdir(parents=True,exist_ok=True)
    write_step(output,[shape])
    (output.with_suffix(".json")).write_text(json.dumps(dict(blank_plane_mm=bottom,
        extension_depth_mm=depth,source_volume_mm3=metrics(rotor)[0],blank_volume_mm3=metrics(shape)[0]),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--depth",type=float,default=.025)
    a=p.parse_args()
    blank(a.source,a.output,a.depth)
