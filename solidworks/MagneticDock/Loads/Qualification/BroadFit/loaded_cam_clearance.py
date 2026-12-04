"""Lower the nonbearing outer top of each hook to clear the cam at the loaded hub pose."""
import argparse
import json
from pathlib import Path

from tip_clearance import bounds,finish,read_servo


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--native-blank",action="store_true",help="Leave the final outer annulus and rib for two editable SolidWorks cuts")
    args=p.parse_args()
    cfg=json.loads((args.source/"model.json").read_bytes())
    root=Path(__file__).resolve().parents[2]
    rotor=(root/cfg["rotor"]).parent
    args.output.mkdir(parents=True,exist_ok=True)
    if args.native_blank:
        top=float(bounds(read_servo(rotor/"nominal.step")[0])[1,2])-1e-7
        finish(rotor/"rib_stock.step",args.output/"loaded_cam_rib_blank.step",5.470,5.565,top-53.533,
               keep_outer_stock=True,top_reference=top)
        raise SystemExit(0)
    records={}
    for name,z in (("nominal",53.533),("limit",53.527),("rib_stock",53.533)):
        source=rotor/(name+".step")
        # Finish the blank and finished part with the same tool in absolute
        # coordinates. The blank has an extra 0.010 mm on the central rib.
        datum=rotor/(("nominal" if name=="rib_stock" else name)+".step")
        top=float(bounds(read_servo(datum)[0])[1,2])-1e-7
        records[name]=finish(source,args.output/(name+".step"),5.470,5.565,top-z,top_reference=top)
    cfg["loaded_cam_clearance"]=dict(start_radius_mm=5.470,full_radius_mm=5.565,parts=records)
    cfg["rotor"]=(args.output/"limit.step").resolve().relative_to(root).as_posix()
    (args.output/"model.json").write_text(json.dumps(cfg,indent=2))
