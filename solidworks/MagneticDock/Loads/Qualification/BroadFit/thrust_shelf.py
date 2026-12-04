"""Machine three short-travel thrust shelves above the outer wings of the locked rotor."""
import argparse
import json
import math
from pathlib import Path

from inner_load_land import add_sites
from rim_fusion import one_solid
from root_transition import h


def build(source,output,entry_side):
    loads=Path(__file__).resolve().parents[2]
    cfg=json.loads((source/"model.json").read_bytes())
    cap=loads/cfg["cap"]
    output.mkdir(parents=True,exist_ok=True)
    (output/"Blank").mkdir(exist_ok=True)
    # The support's free edge is outside the central shank track. The broad root
    # joins the stationary outer wall, between the thrust wing and the weld rim.
    profile=[(5.916,52.884),(5.922,52.866,5.941,52.859),(6.024,52.859),
             (6.038,52.857,6.049,52.852),(6.087,52.852),(6.087,53.045),
             (5.952,53.045),(5.928,53.030,5.916,53.006)]
    start,end=12.,40.
    if entry_side:
        # The incoming opposing head ends near 34 degrees; the active wing
        # remains underneath this earlier sector when its rotor reaches 26 degrees.
        start,end=11.5,19.7
        profile=[tuple(v-.093 if i%2==0 and v<6.0 else v for i,v in enumerate(row)) for row in profile]
    records={}
    for name in ("receiver_plate.step","Blank/receiver_plate.step"):
        records[name]=add_sites(cap.parent/name,output/name,profile,start,end)
        if entry_side and name=="receiver_plate.step":
            # The through mouth relief is machined after forming the shelf, in
            # the same operation applied to the stock by the editable SolidWorks cut.
            part=h.read_servo(output/name)[0]
            old=h.metrics(part)[0]
            for angle in h.PINS:
                a=math.radians(angle)+1.24/5.
                cutter=h.disk(.16,52.80,53.10,(5.91*math.cos(a),5.91*math.sin(a)))
                part=one_solid(h.combine(part,cutter,cut=True))
            records[name]["mouth_relief_removed_mm3"]=old-h.metrics(part)[0]
            h.write_step(output/name,[part])
    cfg["cap"]=(output/"receiver_plate.step").resolve().relative_to(loads).as_posix()
    cfg["outer_wing_thrust_shelf"]=dict(bottom_z_mm=52.859,flat_radii_mm=[5.848 if entry_side else 5.941,6.024],
        angles_deg=[start,end],parts=records)
    (output/"model.json").write_text(json.dumps(cfg,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--entry-side",action="store_true")
    args=p.parse_args()
    build(args.source,args.output,args.entry_side)
