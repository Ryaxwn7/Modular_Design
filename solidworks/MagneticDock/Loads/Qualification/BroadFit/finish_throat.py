"""Finish the receiver's stepped inner lip wall between its paired entry mouths."""
import argparse
import hashlib
import json
from pathlib import Path

from root_transition import h


def build(model,output,radius,source=None,rotor_model=None):
    loads=Path(__file__).resolve().parents[2]
    cfg=json.loads(model.read_bytes())
    source=source or loads/cfg["cap"]
    cap=h.read_servo(source)[0]
    before=h.metrics(cap)[0]
    losses=[]
    for angle in (0.,120.,240.):
        # Each tool ends in the middle of a pre-existing wide entry window.
        # The bridges between neighbouring pairs of windows remain attached.
        tool=h.sector(5.55,radius,53.105,53.58,angle,angle+60.)
        old=h.metrics(cap)[0]
        cap=h.combine(cap,tool,cut=True)
        losses.append(old-h.metrics(cap)[0])
    ex=h.TopExp_Explorer(cap,h.TopAbs_SOLID)
    if not ex.More():
        raise ValueError("No finished receiver")
    body=ex.Current();ex.Next()
    if ex.More() or min(losses)<=0 or not h.BRepCheck_Analyzer(body).IsValid():
        raise ValueError("Receiver must retain three cut lands and one connected body")
    output.mkdir(parents=True,exist_ok=True)
    finished=output/"receiver_plate.step"
    h.write_step(finished,[body])
    cfg.update(cap=finished.resolve().relative_to(loads).as_posix(),
               receiver_edge_max_mm=radius,
               finished_throat=dict(radius_mm=radius,zmin_mm=53.105,zmax_mm=53.58,
                                    angular_intervals_deg=[[0,60],[120,180],[240,300]],
                                    volume_removed_mm3=before-h.metrics(body)[0],
                                    loss_per_mouth_pair_mm3=losses,
                                    source_sha256=hashlib.sha256(source.read_bytes()).hexdigest()))
    if rotor_model:
        # The machining stock can predate subsequent changes to the mating hook.
        pair=json.loads(rotor_model.read_bytes())
        for field in ("cap","lip_thickness_mm","face_dimensions","machined_release_clearance",
                      "release_cutter_exit","finished_throat","receiver_edge_max_mm"):
            pair.pop(field,None)
            if field in cfg:
                pair[field]=cfg[field]
        pair["rotor_model_sha256"]=hashlib.sha256(rotor_model.read_bytes()).hexdigest()
        cfg=pair
    (output/"model.json").write_text(json.dumps(cfg,indent=2))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--radius",type=float,default=5.640)
    parser.add_argument("--source",type=Path,help="Apply the same cut to receiver stock for editable mouth features")
    parser.add_argument("--rotor-model",type=Path,help="Use this candidate's mating rotor and common backing")
    args=parser.parse_args()
    build(args.model,args.output,args.radius,args.source,args.rotor_model)
