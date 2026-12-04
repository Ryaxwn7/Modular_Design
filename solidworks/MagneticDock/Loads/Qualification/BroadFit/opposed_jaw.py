"""Add a compression jaw below each tension head and machine its own swept exit slot."""
import argparse
import hashlib
import json
import math
from pathlib import Path

from inner_load_land import add_sites
from rim_fusion import one_solid
from root_transition import h


def channel(source,target,radii,angles):
    part=h.read_servo(source)[0]
    old=h.metrics(part)[0]
    for angle in h.PINS:
        cutter=h.sector(*radii,52.40,53.585,angle+angles[0],angle+angles[1])
        part=one_solid(h.combine(part,cutter,cut=True))
    removed=old-h.metrics(part)[0]
    if not 0<removed<3.4:
        raise ValueError(f"Unexpected compression-jaw channel volume {removed}")
    target.parent.mkdir(parents=True,exist_ok=True)
    h.write_step(target,[part])
    return dict(removed_mm3=removed,source_sha256=hashlib.sha256(source.read_bytes()).hexdigest())


def build(source,output,inner,rise=0.):
    cfg=json.loads((source/"model.json").read_bytes())
    loads=Path(__file__).resolve().parents[2]
    rotor=(loads/cfg["rotor"]).parent
    cap=(loads/cfg["cap"]).parent
    output.mkdir(exist_ok=True,parents=True)
    records={}
    angles=(-12.5,-1.5) if inner else (-11.9,-3.6)
    slot_angles=(-13.65,25.65) if inner else (-13.05,23.55)
    slot_radii=(3.925,4.50) if inner else (5.385,5.965)
    for name in ("nominal","limit","rib_stock"):
        limit=name=="limit"
        top=(52.836 if limit else 52.840)+rise
        tip=5.895 if limit else 5.900
        # Root grows into the shank, while the rounded bearing edge projects
        # under the peer's outer front face only after turning past the mouths.
        profile=[(5.405,52.425),(5.53,52.425),(5.61,52.48),(tip-.028,52.578),
                 (tip,52.603),(tip,top-.022),(tip-.0064,top-.0064,tip-.022,top),
                 (5.465,top),(5.405,top+.028)]
        if inner:
            # Put the toe beside the hub. The outer cam occupies the radial
            # band of the alternative outer jaw while the ejector turns.
            tip=3.995 if limit else 3.990
            profile=[(4.515,52.425),(4.393,52.425),(4.310,52.480),(tip+.028,52.578),
                     (tip,52.603),(tip,top-.022),(tip+.0064,top-.0064,tip+.022,top),
                     (4.470,top),(4.515,top+.028)]
        records[name]=add_sites(rotor/(name+".step"),output/(name+".step"),profile,*angles)
    for name in ("receiver_plate.step","Blank/receiver_plate.step"):
        records[name]=channel(cap/name,output/name,slot_radii,slot_angles)
    cfg["rotor"]=(output/"limit.step").resolve().relative_to(loads).as_posix()
    cfg["cap"]=(output/"receiver_plate.step").resolve().relative_to(loads).as_posix()
    cfg["compression_jaw"]=dict(side="inner" if inner else "outer",angles_deg=angles,nominal_face_z_mm=52.840+rise,
        limit_face_z_mm=52.836+rise,channel_deg=slot_angles,channel_radii_mm=slot_radii,parts=records)
    (output/"model.json").write_text(json.dumps(cfg,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--inner",action="store_true")
    p.add_argument("--rise",type=float,default=0.,help="Raise the moving compression face toward the opposing front face, mm")
    a=p.parse_args()
    build(a.source,a.output,a.inner,a.rise)
