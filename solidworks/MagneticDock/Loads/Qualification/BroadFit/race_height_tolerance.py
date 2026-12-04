"""Resolve the actual hard stop, key depth and release at both race-height stack extremes."""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from inner_thrust_race import digest, finish, h

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "Geometry"))
from short_thrust_travel import run as measure_stop
from key_engagement_at_stop import run as measure_key
from check_stroke import EPS, FLIP, interference, stroke_states


def release(rotor_path, cap_path, stop, offset_sign):
    center=np.array([0.,0.,-h.FACE])
    rotor, cap=(h.placed(h.read_servo(file)[0],np.eye(3),center) for file in (rotor_path,cap_path))
    lift=min(.83,stop["lift_mm"][0]-.00005)
    # Both studies use a fixed 26-degree seated angle. When the tray reaches
    # the own stop early, the opposing bearing face shifts by the same amount.
    free_lift=stop["lift_mm"][0]-.00005
    face_gap=stop["measured_face_separation_mm"]+lift-free_lift
    virtual_gap=face_gap+.83-lift
    orientation=h.rz(60+.16*offset_sign)@FLIP
    rows=[]
    for drive,z,turn,gap in stroke_states([],loaded=True,seated_gap=virtual_gap):
        seated_z=min(z,lift)
        gap=max(0.,gap-(z-seated_z))
        mov=h.placed(rotor,h.rz(turn),np.array([.025*offset_sign,.014*offset_sign,seated_z]))
        shift=np.array([-.032*offset_sign,-.015*offset_sign,gap])
        collisions=[interference(mov,target) for target in
                    (cap,h.placed(cap,orientation,shift),h.placed(rotor,orientation,shift))]
        rows.append(dict(drive_deg=drive,lift_mm=seated_z,turn_deg=turn,gap_mm=gap,
                         own_cap_mm3=collisions[0],peer_cap_mm3=collisions[1],peer_rotor_mm3=collisions[2]))
    return rows


def run(candidate,parent,output,allowance):
    parent_cfg=json.loads((parent/"model.json").read_bytes())
    cfg=json.loads((candidate/"model.json").read_bytes())["inner_thrust_race"]
    if cfg["parent_sha256"]!=digest(parent/"model.json"):
        raise ValueError("Race tolerance stock does not match the design parent")
    loads=Path(__file__).resolve().parents[2]
    rotor=(loads/parent_cfg["rotor"]).with_name("nominal.step")
    cap=loads/parent_cfg["cap"]
    for label,sgn in (("early",1),("late",-1)):
        dest=output/label
        tool_top=cfg["rotor_top_mm"]+sgn*allowance
        ceiling=cfg["receiver_ceiling_mm"]-sgn*allowance
        r=dest/"rotor.step"; c=dest/"cap.step"
        altered={}
        altered["rotor"]=finish(rotor,r,h.ring(*cfg["rotor_radii_mm"],52.020,tool_top),False)
        altered["receiver"]=finish(cap,c,h.ring(*cfg["receiver_radii_mm"],52.700,ceiling),True)
        summary=[]
        for journal in (0,-1,1):
            measurement=dest/f"stop_{journal}.csv"
            measure_stop(r,c,measurement,journal,follow_takeup=True)
            data=json.loads(measurement.with_suffix(".json").read_bytes())
            result=dict(journal_sign=journal,turn_clear=data["turn_clear"])
            if data["turn_clear"]:
                if journal==0:
                    measure_key(r,c,measurement.with_suffix(".json"),dest/"key_depth.csv")
                rows=release(r,c,data,journal)
                with (dest/f"release_{journal}.csv").open("w",newline="") as stream:
                    writer=csv.DictWriter(stream,fieldnames=rows[0])
                    writer.writeheader(); writer.writerows(rows)
                maximum=max(v for row in rows for k,v in row.items() if k.endswith("_mm3"))
                result.update(first_stop_mm=data["lift_mm"],release_positions=len(rows),
                              max_intersection_mm3=maximum,release_clear=maximum<=EPS)
            summary.append(result)
            (dest/"sensitivity.json").write_text(json.dumps(dict(
                per_feature_axial_allowance_mm=allowance, rotor_top_mm=tool_top, receiver_ceiling_mm=ceiling,
                cases=summary, geometry=altered, candidate_sha256=digest(candidate/"model.json"),
                scope="Opposed height changes of two machined features on identical feet. The allowance is a design sensitivity; manufacturing capability requires measurement."),
                indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("candidate","parent","output"): p.add_argument(key,type=Path)
    p.add_argument("--allowance",type=float,required=True)
    a=p.parse_args()
    if not 0<a.allowance<=.015: raise ValueError("Specify a positive individual feature allowance up to 0.015 mm")
    run(a.candidate,a.parent,a.output,a.allowance)
