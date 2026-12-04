"""Machine a low radial stiffening rib on top of each hook, leaving its bearing face intact."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from root_transition import h, Geom_BezierCurve, TColgp_Array1OfPnt
from rim_fusion import one_solid


def build(source, target, roof, outer, finish=True, plateau=5.56):
    hook = h.read_servo(source)[0]
    base = roof-.120
    top = roof+.012
    if not 5.40 < plateau < outer:
        raise ValueError("Rib must taper after the plateau")
    radii = (5.23, 5.40, plateau, outer)
    blank = hook
    for site in h.PINS:
        loft = h.BRepOffsetAPI_ThruSections(True,False,1.e-7)
        loft.SetMaxDegree(3)
        for angle in np.linspace(-12.,12.,25):
            sweep=math.radians(site+angle)
            def point(r,z):
                return h.gp_Pnt(r*math.cos(sweep),r*math.sin(sweep),z)
            t=np.clip((12-abs(angle))/3.,0,1)
            height=base+(top-base)*t*t*(3-2*t)
            levels=(base,height,height,base)
            wire=h.BRepBuilderAPI_MakeWire()
            for a,b,z0,z1 in zip(radii,radii[1:],levels,levels[1:]):
                poles=TColgp_Array1OfPnt(1,4)
                for k,(r,z) in enumerate(((a,z0),((2*a+b)/3,z0),((a+2*b)/3,z1),(b,z1)),1):
                    poles.SetValue(k,point(r,z))
                wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
            corners=[point(outer,base),point(outer,base-.010),point(radii[0],base-.010),point(radii[0],base)]
            for a,b in zip(corners,corners[1:]):
                wire.Add(h.BRepBuilderAPI_MakeEdge(a,b).Edge())
            loft.AddWire(wire.Wire())
        loft.Build()
        if not loft.IsDone():
            raise ValueError("The upper reinforcement loft failed")
        blank=one_solid(h.combine(blank,loft.Shape()))
    trim_z=roof if finish else roof+.010
    part=one_solid(h.combine(blank,h.disk(7.,trim_z,roof+.20),cut=True))
    volume=h.metrics(part)[0]-h.metrics(hook)[0]
    if not 0 < volume < 1.:
        raise ValueError("Unexpected increase in hook volume")
    h.write_step(target,[part])
    return dict(rib_volume_mm3=volume,roof_z_mm=roof,radial_limits_mm=radii,half_width_deg=12.,
                angular_blend_start_deg=9.,stock_above_finished_roof_mm=trim_z-roof,
                source_sha256=hashlib.sha256(source.read_bytes()).hexdigest())


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--outer",type=float,default=5.635)
    parser.add_argument("--plateau",type=float,default=5.56)
    parser.add_argument("--source-dir",type=Path,help="Original rotor blanks before any upper reinforcement")
    args=parser.parse_args()
    cfg=json.loads(args.model.read_bytes())
    loads=Path(__file__).resolve().parents[2]
    parent=args.source_dir or (loads/cfg["rotor"]).parent
    args.output.mkdir(parents=True,exist_ok=True)
    edits={}
    for name,roof in (("nominal",53.678),("limit",53.672),("rib_stock",53.678)):
        source=parent/("nominal.step" if name=="rib_stock" else name+".step")
        edits[name]=build(source,args.output/(name+".step"),roof,args.outer,name!="rib_stock",args.plateau)
    cfg["rotor"]=(args.output/"limit.step").resolve().relative_to(loads).as_posix()
    cfg["upper_hook_rib"]=edits
    (args.output/"model.json").write_text(json.dumps(cfg,indent=2))
