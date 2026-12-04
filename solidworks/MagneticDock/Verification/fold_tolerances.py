"""Recheck the replacement head and loom with the R20 assembly/axis allowances."""

import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Geometry"))
from check_continuous import HeadSweep, RUN, RobotModel, inventory
from examples.mechanical_assembly_motion import PoseAllowance
from OCP.BOPAlgo import BOPAlgo_Splitter
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.gp import gp_Dir, gp_Pln, gp_Pnt
from check_stroke import bounds


def partition_chassis(sweep):
    # Real-volume boxes enclose the struts and pads more closely than one box
    # over the entire hollow chassis. Exact part distances remain the fallback.
    solid=sweep.parts[sweep.chassis_id].shape
    bbox=bounds(solid)
    splitter=BOPAlgo_Splitter()
    splitter.AddArgument(solid)
    for axis in range(3):
        direction=np.eye(3)[axis]
        for value in np.arange(-70.417,75.,10.):
            if bbox[0,axis]<value<bbox[1,axis]:
                plane=gp_Pln(gp_Pnt(*(direction*value)),gp_Dir(*direction))
                splitter.AddTool(BRepBuilderAPI_MakeFace(plane,-120.,120.,-120.,120.).Face())
    splitter.Perform()
    if splitter.HasErrors():
        raise ValueError("Chassis partition did not finish")
    def volume(shape):
        data=GProp_GProps()
        BRepGProp.VolumeProperties_s(shape,data,1e-9,True,False)
        return data.Mass()
    extents=[]
    fragments=TopExp_Explorer(splitter.Shape(),TopAbs_SOLID)
    total=0.
    while fragments.More():
        piece=fragments.Current()
        if not BRepCheck_Analyzer(piece).IsValid():
            raise ValueError("Invalid chassis partition")
        total+=volume(piece)
        extents.append(bounds(piece))
        fragments.Next()
    change=abs(total-volume(solid))
    if not extents or change>0.001:
        return {"cells":0,"volume_difference_mm3":change,"enclosure":"original chassis solid"}
    limits=np.array(extents)
    sweep.chassis_boxes=extents
    sweep.chassis_centers=limits.mean(axis=1)
    sweep.chassis_axes=np.repeat(np.eye(3)[None],len(extents),axis=0)
    sweep.chassis_half=(limits[:,1]-limits[:,0])/2+1e-5
    return {"cells":len(extents),"volume_difference_mm3":change}


def run(native, enclosures=False, candidate_path=None, output=None, cover_top=53.565):
    source = RUN / "r20_fold_tolerance/r20_half_degree_verified.json"
    profile = json.loads(source.read_bytes())
    allowance = PoseAllowance(**profile["allowance"])
    margin = profile["margin_mm"]
    if candidate_path and output is None:
        raise ValueError("Select a separate result file for this candidate")
    candidate=json.loads(candidate_path.read_bytes()) if candidate_path else None
    sweep, _, all_pairs, stages, inputs, verify_inputs = inventory(native,candidate)
    sweep.margin = margin
    sweep.allowance = allowance
    if output is None:
        output = HERE / ("fold_enclosure_result.json" if enclosures else "fold_tolerances.json")
    cover_info = {}
    if enclosures:
        from fold_enclosures import chassis_cells, stowed_cover
        sweep, all_pairs, cover_info = stowed_cover(sweep, all_pairs,candidate,cover_top)
        verify_inputs()
        sweep.allowance = allowance
        sources = [Path(__file__), HERE / "fold_enclosures.py", Path(sys.modules["check_continuous"].__file__),
                   *(Path(sys.modules["examples."+name].__file__) for name in (
                       "mechanical_assembly_motion","mechanical_cad_screen","mechanical_integration","mechanical_harness_clearance"))]
        digest = hashlib.sha256()
        digest.update(sweep.model.source)
        digest.update(json.dumps([profile["allowance"],margin,stages,inputs["native_source"],inputs["bus_parts_sha256"],
                                   cover_info["pair_scope_sha256"]],sort_keys=True).encode())
        for path in sources+[HERE.parent/"Geometry/ModifiedTube/lower_tube.step"]:
            digest.update(hashlib.sha256(path.read_bytes()).digest())
        cover_info["motion_sha256"] = digest.hexdigest()
        if output.exists():
            prior = json.loads(output.read_bytes())
            if prior["verified"] and prior.get("foot_cover",{}).get("motion_sha256")==digest.hexdigest():
                verify_inputs()
                prior.update(inputs, foot_cover=cover_info)
                output.write_text(json.dumps(prior, indent=2), encoding="utf8")
                print("Verified current parts against unchanged certified motion enclosures", flush=True)
                return
        print("rigid cover", len(cover_info["covered_parts"]), "parts/leg;", len(all_pairs), "part pairs", flush=True)
        enclosure = chassis_cells(sweep)
    else:
        enclosure=partition_chassis(sweep)
    print("chassis partition",enclosure,flush=True)
    cross, shared = [], []
    for i, j in all_pairs:
        a, b = sweep.parts[i], sweep.parts[j]
        if a.leg == b.leg and sweep.dependencies[i] and sweep.dependencies[j]:
            shared.append((i, j))
        else:
            cross.append((i, j))
    # For shared Yaw, both bodies get the exact same rigid rotation. Check all
    # relative Pitch angles, including overshoot and independent body offsets.
    limit = max(abs(v) for stage in stages for v in stage["to_deg"][1::2])
    angle = limit + allowance.pitch_error_deg
    # Allow overtravel only in this independent geometry witness. The nominal
    # command and the production URDF retain their original joint limits.
    xml = ET.fromstring(sweep.model.source)
    for node in xml.findall("joint[@type='revolute']/limit"):
        node.set("lower", str(-np.deg2rad(angle) - 1e-9))
        node.set("upper", str(np.deg2rad(angle) + 1e-9))
    relative = HeadSweep(RobotModel(ET.tostring(xml)), sweep.parts, margin + 2 * allowance.part_error_mm)
    relative.pairs = np.asarray(shared)
    path = np.zeros((2, 8))
    path[:, 1::2] = np.deg2rad([[-angle], [angle]])
    local = relative.check(path, False)
    if local["verified"]:
        local["clearance_after_part_offsets_mm"] = local["clearance_lower_bound_mm"] - 2 * allowance.part_error_mm
    print("shared-axis full sweep", local, flush=True)
    sweep.pairs = np.asarray(cross)
    reports = []
    for stage in stages:
        index = stage["stage"]
        path = np.deg2rad([stage["from_deg"], stage["to_deg"]])
        report = sweep.check(path, index == 0)
        reports.append(dict(stage=index, **report))
        print(index, report["verified"], report.get("clearance_lower_bound_mm"), report["witnesses"], flush=True)
    # The resolved B-reps were authenticated immediately after inventory and
    # already reside in memory. A later design revision can be re-subtracted
    # against this certificate without substituting its inputs into this run.
    if not enclosures:
        verify_inputs()
    result = {
        **inputs,
        "solver_sha256":hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "foot_cover":cover_info,
        "chassis_volume_partition":enclosure,
        "allowance": profile["allowance"],
        "required_remaining_gap_mm": margin,
        "cross_leg_chassis_scope": "all new stowed solids, fixed wiring and moving flex annulus against other legs and chassis; includes same-leg head against unshared stationary parts",
        "cross_leg_chassis_stages": reports,
        "same_leg_head_relative_pitch_deg": [-angle, angle],
        "same_leg_head_scope": "stowed head against original same-leg bodies with a different moving frame and a shared Yaw",
        "same_leg_head": local,
        "verified": local["verified"] and all(r["verified"] for r in reports),
    }
    output.write_text(json.dumps(result, indent=2), encoding="utf8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", required=True, type=Path)
    parser.add_argument("--enclosures", action="store_true", help="reuse a certified whole-foot enclosure after internal revisions")
    parser.add_argument("--candidate",type=Path,help="Candidate CAD inventory with part hashes")
    parser.add_argument("--output",type=Path)
    parser.add_argument("--cover-top",type=float,default=53.565)
    args = parser.parse_args()
    run(args.native,args.enclosures,args.candidate,args.output,args.cover_top)
