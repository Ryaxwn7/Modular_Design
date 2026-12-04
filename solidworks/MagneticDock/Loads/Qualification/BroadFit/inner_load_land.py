"""Add an opposed inner bearing shoulder to the 26-degree outer-hook cartridge."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from rim_fusion import one_solid
from root_transition import h,Geom_BezierCurve,TColgp_Array1OfPnt


def revolved(profile, start, end):
    wire=h.BRepBuilderAPI_MakeWire()
    def pt(p):
        return h.gp_Pnt(p[0],0,p[1])
    previous=profile[0]
    for segment in profile[1:]+[profile[0]]:
        if len(segment)==4:
            target=segment[2:]
            arc=h.GC_MakeArcOfCircle(pt(previous),pt(segment[:2]),pt(target)).Value()
            wire.Add(h.BRepBuilderAPI_MakeEdge(arc).Edge())
        else:
            target=segment
            wire.Add(h.BRepBuilderAPI_MakeEdge(pt(previous),pt(target)).Edge())
        previous=target
    face=h.BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    feature=h.BRepPrimAPI_MakeRevol(face,h.gp_Ax1(pt((0,0)),h.gp_Dir(0,0,1)),
                                    math.radians(end-start)).Shape()
    return h.placed(feature,h.rz(start),np.zeros(3))


def add_sites(source, target, profile, start, end):
    part=h.read_servo(source)[0]
    before=h.metrics(part)[0]
    feature=revolved(profile,start,end)
    for angle in h.PINS:
        part=one_solid(h.combine(part,h.placed(feature,h.rz(angle),np.zeros(3))))
    gain=h.metrics(part)[0]-before
    if not 0 < gain < 2.5:
        raise ValueError(f"Unexpected added bearing volume {gain}")
    h.write_step(target,[part])
    return dict(added_mm3=gain,source_sha256=hashlib.sha256(source.read_bytes()).hexdigest())


def hook_profile(limit,reinforced,extension=0.):
    tip=(4.200 if limit else 4.195)-extension
    stem=4.430 if limit else 4.425
    floor=53.2965
    nose=.030
    root=.078 if reinforced else .065
    c=math.sqrt(.5)
    roof=53.609 if reinforced else 53.513
    return [(tip,floor+nose),(tip+nose*(1-c),floor+nose*(1-c),tip+nose,floor),
            (stem-root,floor),(stem-root+root*c,floor-root+root*c,stem,floor-root),
            (stem+.030,floor-root),(stem+.030,roof),(tip+.018,roof),
            (tip,roof-.018)]


def buttress(target):
    part=h.read_servo(target)[0]
    before=h.metrics(part)[0]
    loft=h.BRepOffsetAPI_ThruSections(True,False,1.e-7)
    loft.SetMaxDegree(3)
    for deg in np.linspace(-18.,18.,37):
        a=math.radians(deg)
        f=np.clip((18.-abs(deg))/5.5,0,1)
        taper=f*f*(3-2*f)
        def point(r,z):
            return h.gp_Pnt(r*math.cos(a),r*math.sin(a),z)
        profile=[(4.025,52.108),(4.355,52.258),(4.435,52.414),(4.49,52.414),(4.60,52.108)]
        profile=[(r,52.108+(z-52.108)*taper) for r,z in profile]
        wire=h.BRepBuilderAPI_MakeWire()
        for (r,z),(s,w) in zip(profile,profile[1:]):
            poles=TColgp_Array1OfPnt(1,4)
            for j,(rr,zz) in enumerate(((r,z),((2*r+s)/3,z),((r+2*s)/3,w),(s,w)),1):
                poles.SetValue(j,point(rr,zz))
            wire.Add(h.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles)).Edge())
        chain=[profile[-1],(4.60,52.095),(4.025,52.095),profile[0]]
        for p,q in zip(chain,chain[1:]):
            wire.Add(h.BRepBuilderAPI_MakeEdge(point(*p),point(*q)).Edge())
        loft.AddWire(wire.Wire())
    loft.Build()
    if not loft.IsDone():
        raise ValueError("Could not loft the inner shank support")
    for angle in h.PINS:
        part=one_solid(h.combine(part,h.placed(loft.Shape(),h.rz(angle),np.zeros(3))))
    gain=h.metrics(part)[0]-before
    if not 0<gain<2.:
        raise ValueError("Unexpected inner shank support volume")
    h.write_step(target,[part])
    return gain


def cut_hub_track(target,floor,extension=0.):
    cap=h.read_servo(target)[0]
    v0=h.metrics(cap)[0]
    # A radiused undercut clears the tip beneath both approach arcs, leaving
    # the full axial thickness at the six guide mouths outside the tool radius.
    profile=[(4.060,52.74),(4.060,53.052),(4.080,53.068),
             (4.095,53.098),(4.105,floor-.020),(4.114,floor-.005),
             (4.124,floor),(4.352,floor),(4.352,52.74)]
    profile=[(r-extension if r<4.352 else r,z) for r,z in profile]
    tool=revolved(profile,-15.7,75.7)
    for angle in h.PINS:
        cap=one_solid(h.combine(cap,h.placed(tool,h.rz(angle),np.zeros(3)),cut=True))
        for entry in (angle,angle+60):
            mouth=h.sector(4.114-extension,4.356,52.74,53.58,entry-15.,entry+15.)
            cap=one_solid(h.combine(cap,mouth,cut=True))
    loss=v0-h.metrics(cap)[0]
    extra_tool_envelope=math.pi*(4.114**2-(4.114-extension)**2)*(53.58-52.74)
    if not 0 < loss < 2.+extra_tool_envelope:
        raise ValueError("Unexpected central hub machining volume")
    h.write_step(target,[cap])
    return loss


def run(parent, output, floor,hub_track,reuse_hook,reinforced,extension=0.):
    loads=Path(__file__).resolve().parents[2]
    cfg=json.loads(parent.read_bytes())
    rotor=(loads/cfg["rotor"]).parent
    cap=loads/cfg["cap"]
    output.mkdir(parents=True,exist_ok=True)
    data={}
    revision=json.loads((reuse_hook/"model.json").read_bytes()) if reuse_hook else None
    if revision and revision["inner_bearing"].get("inward_extension_mm",0.)!=extension:
        raise ValueError("Reused rotor has a different inner bearing span")
    if revision and revision["inner_bearing"].get("reinforced",False)!=reinforced:
        raise ValueError("Reused hook does not have the selected reinforcement")
    for name in ("nominal","limit","rib_stock"):
        if revision:
            data[name]=revision["inner_bearing"]["parts"][name]
            if data[name]["source_sha256"]!=hashlib.sha256((rotor/(name+".step")).read_bytes()).hexdigest():
                raise ValueError("Reused hook has different stock")
        else:
            target=output/(name+".step")
            data[name]=add_sites(rotor/(name+".step"),target,hook_profile(name=="limit",reinforced,extension),-11.2,11.2)
            if reinforced:
                data[name]["buttress_mm3"]=buttress(target)
    # The raised root attaches to the existing hub. The free rim clears the
    # moving shank even when the two axes translate toward one another.
    support_root=4.067 if reinforced else 4.150
    profile=[(support_root,53.047),(4.174,53.047),(4.198,53.056),(4.213,53.083),
             (4.226, floor-.014),(4.235,floor-.004),(4.249,floor),
             (4.332,floor),(4.341,floor+.010),(4.341,53.530),
             (4.331,53.540),(support_root,53.540)]
    for source,target in ((cap,output/"receiver_plate.step"),
                          (cap.parent/"Blank/receiver_plate.step",output/"Blank/receiver_plate.step")):
        target.parent.mkdir(exist_ok=True,parents=True)
        data[str(target.relative_to(output))]=add_sites(source,target,profile,16.0,44.0)
        if hub_track:
            data[str(target.relative_to(output))]["hub_track_removed_mm3"]=cut_hub_track(target,floor,extension)
    cfg.update(rotor=((reuse_hook or output)/"limit.step").resolve().relative_to(loads).as_posix(),
               cap=(output/"receiver_plate.step").resolve().relative_to(loads).as_posix(),
               inner_bearing=dict(receiver_floor_mm=floor,hook_floor_mm=53.2965,receiver_edge_mm=4.341,
                                  hook_arc_deg=[-11.2,11.2],receiver_arc_deg=[16.,44.],
                                  machined_hub_track=hub_track,reinforced=reinforced,parts=data))
    if extension:
        cfg["inner_bearing"]["inward_extension_mm"]=extension
    (output/"model.json").write_text(json.dumps(cfg,indent=2))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parent",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--floor",type=float,default=53.154)
    parser.add_argument("--hub-track",action="store_true")
    parser.add_argument("--reuse-hook",type=Path)
    parser.add_argument("--reinforced",action="store_true")
    parser.add_argument("--inward-extension",type=float,default=0.)
    args=parser.parse_args()
    run(args.parent,args.output,args.floor,args.hub_track,args.reuse_hook,args.reinforced,args.inward_extension)
