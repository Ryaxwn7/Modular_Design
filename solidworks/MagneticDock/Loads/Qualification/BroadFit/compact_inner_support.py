"""Make a short revolved carrier buttress between the inner hook and thrust ring."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from inner_load_land import add_sites,hook_profile
from rim_fusion import one_solid
from root_transition import h,Geom_BezierCurve,TColgp_Array1OfPnt


def support():
    def point(r,z):
        return h.gp_Pnt(r,0,z)
    profile=[(4.028,52.114),(4.355,52.254),(4.435,52.402),(4.492,52.402),(4.60,52.114)]
    wire=h.BRepBuilderAPI_MakeWire()
    for (r,z),(s,w) in zip(profile,profile[1:]):
        controls=TColgp_Array1OfPnt(1,4)
        for i,(rr,zz) in enumerate(((r,z),((2*r+s)/3,z),((r+2*s)/3,w),(s,w)),1):
            controls.SetValue(i,point(rr,zz))
        wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(controls)).Edge())
    bottom=[profile[-1],(4.60,52.047),(4.028,52.047),profile[0]]
    for a,b in zip(bottom,bottom[1:]):
        wire.Add(h.BRepBuilderAPI_MakeEdge(point(*a),point(*b)).Edge())
    end=31.7
    section=h.BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    pad=h.BRepPrimAPI_MakeRevol(section,h.gp_Ax1(point(0,0),h.gp_Dir(0,0,1)),math.radians(end)).Shape()
    for sign,angle in ((1.,0.),(-1.,end)):
        def station(t,z):
            return h.gp_Pnt(0.,sign*t,z)
        wire=h.BRepBuilderAPI_MakeWire()
        poles=TColgp_Array1OfPnt(1,4)
        for i,(t,z) in enumerate(((0.,52.109),(.075,52.109),(.155,52.412),(.230,52.412)),1):
            poles.SetValue(i,station(t,z))
        wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
        chain=[(.230,52.412),(.230,52.6),(-.020,52.6),(-.020,52.109),(0.,52.109)]
        for a,b in zip(chain,chain[1:]):
            wire.Add(h.BRepBuilderAPI_MakeEdge(station(*a),station(*b)).Edge())
        cutter=h.BRepPrimAPI_MakePrism(h.BRepBuilderAPI_MakeFace(wire.Wire()).Face(),h.gp_Vec(7,0,0)).Shape()
        pad=one_solid(h.combine(pad,h.placed(cutter,h.rz(angle),np.zeros(3)),cut=True))
    return h.placed(pad,h.rz(-14.6),np.zeros(3))


def build(base,receiver,output):
    loads=Path(__file__).resolve().parents[2]
    cfg=json.loads(receiver.read_bytes())
    output.mkdir(parents=True,exist_ok=True)
    pad=support()
    records={}
    for name in ("nominal","limit","rib_stock"):
        source=base/(("mesh_limit" if name=="limit" else name)+".step")
        target=output/(name+".step")
        rec=add_sites(source,target,hook_profile(name=="limit",True),-11.2,11.2)
        part=h.read_servo(target)[0];before=h.metrics(part)[0]
        for angle in h.PINS:
            part=one_solid(h.combine(part,h.placed(pad,h.rz(angle),np.zeros(3))))
        rec["carrier_buttress_mm3"]=h.metrics(part)[0]-before
        if not 0<rec["carrier_buttress_mm3"]<2:
            raise ValueError("Unexpected carrier reinforcement")
        h.write_step(target,[part]);records[name]=rec
    cfg["rotor"]=(output/"limit.step").resolve().relative_to(loads).as_posix()
    cfg["inner_bearing"].update(reinforced=True,carrier_arc_deg=[-14.6,17.1],
                                carrier_end_runout_mm=.230,rotor_revision=records,
                                receiver_model_sha256=hashlib.sha256(receiver.read_bytes()).hexdigest())
    (output/"model.json").write_text(json.dumps(cfg,indent=2))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ("base","receiver","output"):
        parser.add_argument(key,type=Path)
    a=parser.parse_args()
    build(a.base,a.receiver,a.output)
