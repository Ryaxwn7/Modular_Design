"""Enclose every bit of the stowed rotor above the mating plane in its three actual hook sectors."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from build_heads import FACE, HERE, TopExp_Explorer, TopAbs_SOLID, BRepAlgoAPI_Common, block, metrics, placed, read_servo, rz
from check_stroke import bounds


def build(study):
    manifest=study/"Loads/cad_inputs.json"
    inventory=json.loads(manifest.read_bytes())
    record=inventory["lift_rotor"]
    path=HERE.parent/record["path"]
    if hashlib.sha256(path.read_bytes()).hexdigest()!=record["sha256"]:
        raise ValueError("Rotor is different from the candidate mass model")
    rotor=read_servo(path)[0]
    cutter=block(np.array([0.,0.,FACE+1]),np.array([8.,8.,1.]))
    cut=BRepAlgoAPI_Common(rotor,cutter)
    if not cut.IsDone():
        raise ValueError("Cannot isolate material above the face")
    it=TopExp_Explorer(cut.Shape(),TopAbs_SOLID)
    aligned={}
    while it.More():
        body=it.Current()
        volume,center=metrics(body)
        if volume<=0:
            raise ValueError("Degenerate projecting hook")
        site=(120*round(math.degrees(math.atan2(center[1],center[0]))/120))%360
        if site in aligned:
            raise ValueError("Unexpected additional projecting piece")
        aligned[site]=bounds(placed(body,rz(-site),np.zeros(3)))
        it.Next()
    if set(aligned)!={0,120,240}:
        raise ValueError("Expected one projecting solid above each hook")
    boxes=np.array(list(aligned.values()))
    center_r=(boxes[:,0,0].min()+boxes[:,1,0].max())/2
    circle_r=max(math.hypot(x-center_r,y) for box in boxes for x in box[:,0] for y in box[:,1])+.001
    packing=study/"package_occupancy.csv"
    with packing.open() as f:
        parts=[r for r in csv.DictReader(f) if r["group"]!="datum"]
    # The radial and axial bounds are taken separately, conservatively.
    components=[]
    hashes={}
    for p in parts:
        name=p["part"]
        if name=="lift_rotor":
            continue
        src=(HERE.parent/inventory[name]["path"] if name in inventory else
             HERE.parent/"Electronics/BusParts"/(name+".step") if p["group"]=="PitchBus" else
             HERE.parent/p["group"]/"Parts"/(name+".step"))
        bbox=bounds(read_servo(src)[0])
        radius=float(np.linalg.norm(np.max(np.abs(bbox[:,:2]),axis=0)))
        components.append((radius+.001,float(bbox[1,2])-FACE+.001))
        hashes[str(src.resolve().relative_to(HERE.parent))]=hashlib.sha256(src.read_bytes()).hexdigest()
    rotor_row=next(p for p in parts if p["part"]=="lift_rotor")
    components.append((float(np.linalg.norm(np.max(np.abs(bounds(rotor)[:,:2]),axis=0)))+.001,.001))
    # A component dominated in both radius and projection cannot set the maximum height.
    bulk=[(r,z) for r,z in set(components) if not any(R>=r and Z>=z and (R,Z)!=(r,z) for R,Z in components)]
    tip=float(boxes[:,1,2].max())-FACE+.001
    if abs(tip-float(rotor_row["zmax_pitch_mm"])+FACE)>.002:
        raise ValueError("Clipped and complete rotor tops disagree")
    data=dict(center_radius_mm=center_r,tip_circle_radius_mm=circle_r,tip_height_mm=tip,
              bulk_radius_height_mm=sorted(bulk),radial_mount_allowance_each_mm=.02875,
              axial_mount_allowance_each_mm=.008,site_angles_deg=sorted(aligned),
              local_boxes_mm={k:v.tolist() for k,v in aligned.items()},
              stowed_bulk_sources=hashes,inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (manifest,path,packing,Path(__file__))})
    (study/"stowed_hook_enclosure.json").write_text(json.dumps(data,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("study",type=Path)
    build(p.parse_args().study)
