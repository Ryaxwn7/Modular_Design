"""Machine a shallow arcuate pocket in each rotor wing above the thin receiver shelf."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from rim_fusion import one_solid
from root_transition import h


def cutter():
    # At 26 degrees of rotor rotation the pocket lies above the thin shelf
    # at the entry end. Most of the outward wall-backed thrust arc is retained.
    radius,width=5.865,.12
    top=52.135;bottom=top-.030
    start,end=map(math.radians,(-15.,-4.90))
    def p(angle,r,tangent=0.):
        c,s=math.cos(angle),math.sin(angle)
        return h.gp_Pnt(r*c-tangent*s,r*s+tangent*c,bottom)
    wire=h.BRepBuilderAPI_MakeWire()
    for pts in ((p(start,radius+width),p((start+end)/2,radius+width),p(end,radius+width)),
                (p(end,radius+width),p(end,radius,width),p(end,radius-width)),
                (p(end,radius-width),p((start+end)/2,radius-width),p(start,radius-width)),
                (p(start,radius-width),p(start,radius,-width),p(start,radius+width))):
        wire.Add(h.BRepBuilderAPI_MakeEdge(h.GC_MakeArcOfCircle(*pts).Value()).Edge())
    face=h.BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    return h.BRepPrimAPI_MakePrism(face,h.gp_Vec(0.,0.,.075)).Shape()


def volume(shape):
    prop=GProp_GProps()
    if BRepGProp.VolumeProperties_s(shape,prop,1e-8)>1e-7:
        raise ValueError("Rotor volume integration did not converge")
    return prop.Mass()


def build(source,output):
    loads=Path(__file__).resolve().parents[2]
    cfg=json.loads((source/"model.json").read_bytes())
    src=(loads/cfg["rotor"]).parent
    tool=cutter();records={}
    output.mkdir(exist_ok=True,parents=True)
    # The previously qualified, healed limit body is the physical stock for
    # this machining operation. Use the same finished file in both FE paths.
    for name in ("nominal","mesh_limit","loaded_cam_rib_blank"):
        inp=src/(name+".step");part=h.read_servo(inp)[0];v=volume(part)
        for site in h.PINS:
            part=one_solid(h.combine(part,h.placed(tool,h.rz(site),np.zeros(3)),cut=True))
        removed=v-volume(part)
        if not .003<removed<.060:
            raise ValueError(f"Unexpected wing pocket stock removal: {removed} mm3")
        dest=output/(name+".step");h.write_step(dest,[part])
        records[name]=dict(source_sha256=hashlib.sha256(inp.read_bytes()).hexdigest(),removed_mm3=removed,
                           finished_sha256=hashlib.sha256(dest.read_bytes()).hexdigest())
    cfg["rotor"]=(output/"mesh_limit.step").resolve().relative_to(loads).as_posix()
    cfg["wing_thrust_pocket"]=dict(radius_mm=5.865,tool_diameter_mm=.240,tool_path_deg=[-15.,-4.90],
            thrust_datum_mm=52.135,depth_mm=.030,parts=records)
    (output/"model.json").write_text(json.dumps(cfg,indent=2))


def reuse(source,pocket,output):
    loads=Path(__file__).resolve().parents[2]
    cfg=json.loads((source/"model.json").read_bytes()); machined=json.loads((pocket/"model.json").read_bytes())
    original=(loads/cfg["rotor"]).parent
    changed=(loads/machined["rotor"]).parent
    for name,record in machined["wing_thrust_pocket"]["parts"].items():
        for folder,key in ((original,"source_sha256"),(changed,"finished_sha256")):
            if hashlib.sha256((folder/(name+".step")).read_bytes()).hexdigest()!=record[key]:
                raise ValueError(f"Different {key} rotor geometry for {name}")
    cfg.update(rotor=machined["rotor"],wing_thrust_pocket=machined["wing_thrust_pocket"],
        combination_sources={p.name:hashlib.sha256((p/"model.json").read_bytes()).hexdigest() for p in (source,pocket)})
    data=json.dumps(cfg,indent=2);output.mkdir(exist_ok=True,parents=True);dest=output/"model.json"
    if dest.exists() and json.loads(dest.read_bytes())!=cfg:
        raise ValueError("Use a new revision for changed geometry")
    dest.write_text(data)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--reuse-pocket",type=Path,help="Use an existing checked rotor on its original stock geometry")
    args=p.parse_args()
    if args.reuse_pocket:reuse(args.source,args.reuse_pocket,args.output)
    else:build(args.source,args.output)
