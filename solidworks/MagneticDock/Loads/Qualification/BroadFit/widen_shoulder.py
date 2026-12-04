"""Extend only the three outer hook bearing lands, retaining their rounded free edge."""
import argparse
import json
from pathlib import Path

from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform
from OCP.gp import gp_GTrsf,gp_Mat,gp_XYZ
from root_transition import BRepAlgoAPI_Common,h


def widen(src,target,delta):
    original=h.read_servo(src)[0]
    scale=1+delta/5.829
    transform=gp_GTrsf(gp_Mat(scale,0.,0.,0.,scale,0.,0.,0.,1.),gp_XYZ())
    larger=BRepBuilderAPI_GTransform(original,transform,True).Shape()
    outer=h.ring(5.73,6.05,53.248,53.590)
    added=BRepAlgoAPI_Common(larger,outer)
    if not added.IsDone():raise ValueError("Failed to isolate the outer lands")
    result=h.combine(original,added.Shape())
    it=h.TopExp_Explorer(result,h.TopAbs_SOLID)
    if not it.More():raise ValueError("Empty hook")
    body=it.Current();it.Next()
    gain=h.metrics(body)[0]-h.metrics(original)[0]
    if it.More() or gain<=0 or not h.BRepCheck_Analyzer(body).IsValid():
        raise ValueError("Invalid widened hook")
    h.write_step(target,[body])
    return gain


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--radial-extension",type=float,required=True)
    args=p.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    cfg=json.loads((args.source/"model.json").read_bytes())
    cfg["added_outer_shoulder_mm3"]={key:widen(args.source/(key+".step"),args.output/(key+".step"),args.radial_extension)
                                     for key in ("nominal","limit")}
    cfg["rotor"]=(args.output/"limit.step").resolve().relative_to(Path(__file__).resolve().parents[2]).as_posix()
    cfg["outer_shoulder_extension_mm"]=args.radial_extension
    (args.output/"model.json").write_text(json.dumps(cfg,indent=2))
