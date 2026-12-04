"""Build a matched stowed hook and receiver while keeping the original locking travel."""
import argparse
import json
from pathlib import Path

import blend_hook
import entry_radius
import extend_heads
import receiver_fillet
import sculpt_receiver


def build(root,output,hook_radius,crown,end_relief=None,retain_hook=False,lip_radius=None,preform=None,advance_hook=0.):
    base=sculpt_receiver.HERE
    loads=base.parents[1]
    cfg=json.loads((root/"model.json").read_bytes())
    if advance_hook:
        if not retain_hook or advance_hook<=0:
            raise ValueError("Extra insertion reach requires an existing finished hook")
        old_limit=loads/cfg["rotor"]
        for label,source in (("nominal",old_limit.with_name("nominal.step")),("limit",old_limit)):
            extend_heads.extend(source,output/(label+".step"),advance_hook)
        cfg["hook_advance_mm"]+=advance_hook
        cfg["rotor"]=(output/"limit.step").resolve().relative_to(loads).as_posix()
    if not retain_hook:
        for label,neck in (("nominal",5.505),("limit",5.500)):
            blend_hook.build(root/(label+".step"),output/(label+".step"),neck,hook_radius,cfg["hook_advance_mm"])
        cfg.update(rotor=(output/"limit.step").resolve().relative_to(loads).as_posix(),under_head_radius_mm=hook_radius)
    preform=preform or base/"Mouth_R160_T050_Carrier_Clear_Slot/model.json"
    profile=base/"Mouth_R160_T160/Designed/face_profile.json"
    shaped=output/"BearingLand"
    sculpt_receiver.build(preform,profile,crown,shaped,5.84,5.88,33.,end_relief)
    underside=output/"Fillet" if "entry_radius_mm" in cfg else output
    receiver_fillet.build(shaped/"model.json",underside,lip_radius if lip_radius is not None else cfg.get("receiver_underside_fillet_mm",.090))
    if "entry_radius_mm" in cfg:
        entry_radius.build(underside/"model.json",output,cfg["entry_radius_mm"])
    target=output/"model.json"
    geometry=json.loads(target.read_bytes())
    cfg.update({key:geometry[key] for key in ("cap","lip_thickness_mm","face_dimensions","receiver_underside_fillet_mm",
               "receiver_fillet_wall_radius_mm","added_receiver_volume_mm3")})
    if "entry_removed_mm3" in geometry:
        cfg["entry_removed_mm3"]=geometry["entry_removed_mm3"]
    target.write_text(json.dumps(cfg,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--hook-radius",type=float,default=.075)
    p.add_argument("--crown",type=float,default=.005)
    p.add_argument("--end-relief",type=float,nargs=3,metavar=("START_DEG","FULL_DEG","DEPTH_MM"))
    p.add_argument("--retain-hook",action="store_true",help="Reuse the source design's formed hook without cutting it again")
    p.add_argument("--lip-radius",type=float,help="Underside receiver support radius in mm")
    p.add_argument("--preform",type=Path,help="Machined receiver stock before shaping the bearing land")
    p.add_argument("--advance-hook",type=float,default=0.,help="Extend the straight shanks of the retained hook in mm")
    a=p.parse_args()
    build(a.root,a.output,a.hook_radius,a.crown,a.end_relief,a.retain_hook,a.lip_radius,a.preform,a.advance_hook)
