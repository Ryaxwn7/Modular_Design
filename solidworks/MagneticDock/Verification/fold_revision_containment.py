"""Transfer a verified fold path when all new material fits previously swept bodies."""
import argparse
import hashlib
import json
import sys
from itertools import product
from pathlib import Path

from fold_tolerances import inventory, RUN, HERE
from fold_enclosures import stowed_cover
from check_stroke import drive_manifest
from build_heads import read_servo
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer


def difference(a,b):
    op=BRepAlgoAPI_Cut(a,b)
    if not op.IsDone(): raise ValueError("Exact fold enclosure subtraction failed")
    return op.Shape()


def empty_solid(shape):
    return not TopExp_Explorer(shape,TopAbs_SOLID).More()


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def certify(native,previous,manifest,output):
    prior=json.loads(previous.read_bytes())
    if (not prior["verified"] or len(prior["cross_leg_chassis_stages"])!=17
            or not all(row["verified"] for row in prior["cross_leg_chassis_stages"])
            or not prior["same_leg_head"]["verified"]):
        raise ValueError("Reference does not certify all seventeen stages and same-leg motion")
    old=prior["candidate_parts"]
    current=json.loads(manifest.read_bytes())
    if set(old)!=set(current) or drive_manifest(current)!=drive_manifest(old):
        raise ValueError("The physical inventory or motion groups have changed")
    changed={n for n in old if current[n]["sha256"]!=old[n]["sha256"]}
    if not changed or not changed.issubset({"lift_rotor","receiver_plate"}):
        raise ValueError("Only fixed-in-stow rotor and receiver revisions can use this test")
    for data in current.values():
        if digest(HERE.parent/data["path"])!=data["sha256"]: raise ValueError("Changed candidate geometry")
    raw,_,pairs,stages,inputs,validate=inventory(native,old)
    top=prior["foot_cover"]["cover_top_pitch_mm"]
    sweep,pairs,info=stowed_cover(raw,pairs,old,top)
    # Reproduce the exact parent signature published by fold_tolerances.py,
    # including motion software, allowances and the original chassis inventory.
    profile=json.loads((RUN/"r20_fold_tolerance/r20_half_degree_verified.json").read_bytes())
    signature=hashlib.sha256(sweep.model.source)
    signature.update(json.dumps([profile["allowance"],profile["margin_mm"],stages,inputs["native_source"],
        inputs["bus_parts_sha256"],info["pair_scope_sha256"]],sort_keys=True).encode())
    sources=[HERE/"fold_tolerances.py",HERE/"fold_enclosures.py",Path(sys.modules["check_continuous"].__file__),
             *(Path(sys.modules["examples."+k].__file__) for k in ("mechanical_assembly_motion","mechanical_cad_screen",
                  "mechanical_integration","mechanical_harness_clearance")),HERE.parent/"Geometry/ModifiedTube/lower_tube.step"]
    for path in sources: signature.update(bytes.fromhex(digest(path)))
    if (signature.hexdigest()!=prior["foot_cover"]["motion_sha256"] or inputs["head_sha256"]!=prior["head_sha256"]
            or prior["allowance"]!=profile["allowance"] or prior["required_remaining_gap_mm"]!=profile["margin_mm"]):
        raise ValueError("Parent fold geometry, motion or tolerance inputs have changed")
    covers={p.leg:i for i,p in enumerate(sweep.parts) if p.name=="stowed_head_cover"}
    if len(covers)!=4: raise ValueError("Missing certified covers on four legs")
    cover=sweep.parts[covers[1]].shape
    options={}
    checks={}
    for name in sorted(changed):
        trial=read_servo(HERE.parent/current[name]["path"])[0]
        if name in info["covered_parts"]:
            if not empty_solid(difference(trial,cover)): raise ValueError(name+" has left its certified cover")
            checks[name]="inside the certified stowed cover"
            continue
        parent=read_servo(HERE.parent/old[name]["path"])[0]
        outside=difference(trial,parent)
        extends=not empty_solid(outside)
        if extends and not empty_solid(difference(outside,cover)):
            raise ValueError(name+" has added material outside the certified swept bodies")
        checks[name]="subset of the original body" if not extends else "added material entirely inside the certified stowed cover"
        found=0
        for i,p in enumerate(sweep.parts):
            if p.name==name:
                found+=1
                cap=covers[p.leg]
                if p.frame!=sweep.parts[cap].frame: raise ValueError("Cover moves in a different frame")
                options[i]=(i,cap) if extends else (i,)
        if found!=4: raise ValueError("Changed component missing from a leg")
    graph=set(pairs)
    tested=set()
    for i,j in pairs:
        if i in options or j in options:
            for pair in product(options.get(i,(i,)),options.get(j,(j,))):
                edge=tuple(sorted(pair))
                if edge not in graph: raise ValueError("Missing swept pair for new material: "+str(edge))
                tested.add(edge)
    validate()
    for data in current.values():
        if digest(HERE.parent/data["path"])!=data["sha256"]: raise ValueError("Candidate changed during verification")
    output.write_text(json.dumps(dict(verified=True,reference=str(previous),reference_sha256=digest(previous),
        parent_motion_sha256=signature.hexdigest(),candidate_manifest_sha256=digest(manifest),
        candidate_parts=current,containment=checks,checked_replacement_pairs=len(tested),
        solver_sha256=digest(Path(__file__)),allowance=prior["allowance"],
        required_remaining_gap_mm=prior["required_remaining_gap_mm"],same_leg_head=prior["same_leg_head"],
        cross_leg_chassis_stages=prior["cross_leg_chassis_stages"],
        scope="Per-stage clearance lower bounds inherited by exact body containment and a checked superset of moving pairs."),
        indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("native","previous","manifest","output"): p.add_argument(key,type=Path)
    a=p.parse_args()
    certify(a.native,a.previous,a.manifest,a.output)
