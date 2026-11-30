"""Dense solid interference checks for the rotor and continuous sweeps for its drive rivets."""
import argparse
import concurrent.futures
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from build_heads import FACE, HERE, LIFT, TURN, combine, disk, lane, metrics, placed, read_servo, ring, rz, sector
from check_stroke import bounds, interference, transform

ROOT = HERE.parent
INPUTS = (
    "Geometry/Parts/lift_rotor.step", "Drive/Parts/follower_cam_ring.step",
    "Drive/Parts/cam_rivet_1.step", "Drive/Parts/cam_rivet_2.step",
    "Geometry/Parts/back_body.step", "Geometry/poses.json",
)
EPS = 1e-7  # mm3; raw values are retained even below this threshold.


def hashes():
    return {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in INPUTS}


def single(path):
    solids = TopExp_Explorer(read_servo(ROOT / path)[0], TopAbs_SOLID)
    if not solids.More():
        raise ValueError(f"Expected one solid in {path}")
    solid = solids.Current()
    solids.Next()
    if solids.More():
        raise ValueError(f"More than one solid in {path}")
    return solid


def initialize():
    global rotor, cam
    rotor, cam = (single(name) for name in INPUTS[:2])


def transformed(pose):
    turn, lift = pose
    return placed(rotor, rz(turn), np.array([0, 0, lift]))


def rotor_common(pose):
    return pose, interference(transformed(pose), cam)


def distance(a, b):
    op = BRepExtrema_DistShapeShape(a, b)
    if not op.IsDone():
        raise RuntimeError("OCCT distance calculation failed")
    return op.Value()


def clearance_at(pose):
    return pose, distance(transformed(pose), cam)


def state_branches():
    # The cam is held fixed in the calculation. Common rigid rotation cancels out.
    branches = {"negative": [], "positive": [], "axial_float": [], "return_flank": [], "return_rotation": []}
    for tag, angles in (
        ("negative", np.arange(-45, .01, .125)),
        ("positive", np.arange(0, 30+TURN+.01, .25)),
    ):
        for angle in angles:
            tray_rotation, translation = transform("tray", angle)
            turn = math.degrees(math.atan2(tray_rotation[1,0], tray_rotation[0,0]))
            branches[tag].append((angle, turn-angle, translation[2]))
    lock = 30 + TURN
    for extra in np.linspace(0, .130, 14):
        branches["axial_float"].append((lock, -30, LIFT+extra))
    # Match the measured return-flank path specified in check_stroke.run(loaded=True).
    release = np.array([(0,.130), (1,.130), (2,.130), (2.25,.105), (2.5,.075),
                        (2.75,.058), (3,.040), (3.25,.022), (3.5,.004), (3.65,-.006), (3.72,-.010)])
    offsets = np.unique(np.r_[np.arange(0, 3.72, .125), release[:,0], 3.72])
    for offset in offsets:
        extra = np.interp(offset, release[:,0], release[:,1])
        branches["return_flank"].append((lock-offset, -30+offset, LIFT+extra))
    for turn in np.linspace(TURN, 0, 105):
        drive = 30 + turn - 3.72
        branches["return_rotation"].append((drive, turn-drive, LIFT-.010))
    return branches


def key(state):
    return tuple(round(float(value), 9) for value in state[1:])


def continuous_rivet(path, housing):
    rivet = single(path)
    faces = TopExp_Explorer(rivet, TopAbs_FACE)
    cylinders, planes = [], 0
    while faces.More():
        surf = BRepAdaptor_Surface(TopoDS.Face_s(faces.Current()))
        if surf.GetType() == GeomAbs_Cylinder:
            cylinders.append(surf.Cylinder())
        elif surf.GetType() == GeomAbs_Plane:
            planes += 1
        else:
            raise ValueError("Rivet contains an unsupported surface")
        faces.Next()
    if len(cylinders) != 1 or planes != 2:
        raise ValueError("Rivet is not a simple axial cylinder")
    cylinder = cylinders[0]
    if abs(cylinder.Axis().Direction().Z()) < .999999999:
        raise ValueError("Rivet is not parallel to the local drive axis")
    v, center = metrics(rivet)
    rr, height = cylinder.Radius(), v / (math.pi*cylinder.Radius()**2)
    if abs(bounds(rivet)[1,2] - bounds(rivet)[0,2] - height) > 1e-5:
        raise ValueError("Cylinder bounds and volume disagree")
    radial = math.hypot(*center[:2])
    clock = math.degrees(math.atan2(center[1], center[0]))
    # Continuous union of the circular sections: annular sector and both round end caps.
    sweep = lane(radial, rr, center[2]-height/2, center[2]+height/2, clock-45, clock+30+TURN)
    return {"clock_deg": round(clock % 360, 9), "swept_degrees": [-45, 30+TURN],
            "cylinder_radius_mm": rr, "axis_radius_mm": radial,
            "swept_common_mm3": interference(sweep, housing),
            "continuous_min_distance_mm": distance(sweep, housing)}


def continuous_eject():
    # With the tray retracted, the relative motion is pure rotation in [0,+45].
    # Bound the actual STEP in radial bands. Rotating each cap by any angle in
    # this range stays inside the same cap extended circumferentially by 45 deg.
    mobile, fixed = (single(name) for name in INPUTS[:2])
    radii = [5.61,5.614,5.618,5.622,5.626,5.63,5.634,5.64,5.65,5.68,5.715,5.74,6.011,6.35]
    z0, z1 = FACE-1.79, FACE-.70
    domain = ring(radii[0], radii[-1], z0, z1)
    cropped = BRepAlgoAPI_Common(mobile, domain).Shape()
    remainder = cropped
    fixed_box = bounds(fixed)
    far_radius = np.linalg.norm(np.max(abs(fixed_box[:,:2]), axis=0)) + 1
    outside = min(fixed_box[0,2]-z0, z1-fixed_box[1,2],
                  distance(fixed, disk(radii[0], z0-1, z1+1)),
                  distance(fixed, ring(radii[-1], far_radius, z0-1, z1+1)))
    if outside <= 0:
        raise ValueError("Selected computation domain does not enclose the cam")
    minimum, maximum_common, count = math.inf, 0., 0
    for index in range(3):
        left, right = 120*index-14.15, 120*index+16.15
        for lo, hi in zip(radii, radii[1:]):
            cap = sector(lo,hi,z0,z1,left,right)
            fragment = BRepAlgoAPI_Common(cropped, cap).Shape()
            if metrics(fragment)[0] <= 1e-10:
                continue
            box = bounds(fragment)
            # STEP and bounding-box tolerances are far smaller than the margin
            # reported below. Expand the axial cap bounds slightly outward.
            swept = sector(lo,hi,box[0,2]-1e-6,box[1,2]+1e-6,left,right+45)
            minimum = min(minimum, distance(swept,fixed))
            maximum_common = max(maximum_common, interference(swept,fixed))
            remainder = combine(remainder,cap,cut=True)
            count += 1
    uncontained = abs(metrics(remainder)[0])
    if uncontained > 1e-9 or maximum_common > EPS or minimum <= 1e-5:
        raise ValueError(f"Could not certify swept clearance: {uncontained}, {maximum_common}, {minimum}")
    return {"drive_range_deg": [-45,0], "radial_boundaries_mm": radii, "swept_enclosures": count,
            "cropped_rotor_volume_mm3": metrics(cropped)[0], "uncontained_volume_mm3": uncontained,
            "max_enclosure_common_mm3": maximum_common, "min_enclosure_distance_mm": minimum,
            "min_outside_domain_distance_mm": outside,
            "continuous_clearance_lower_bound_mm": math.floor((min(minimum,outside)-.00001)*1000)/1000}


def main(workers):
    fingerprint = hashes()
    branches = state_branches()
    unique = sorted({key(s) for branch in branches.values() for s in branch})
    selected = [("negative", x) for x in (-45., -34., -18., -12., 0.)]
    selected += [("positive", x) for x in (15., 30., 56.)]
    selected += [("axial_float", 56.)]
    points = [(tag, drive, key(next(s for s in reversed(branches[tag]) if abs(s[0]-drive)<1e-7))) for tag,drive in selected]
    with concurrent.futures.ProcessPoolExecutor(workers, initializer=initialize) as pool:
        common = dict(pool.map(rotor_common, unique, chunksize=3))
        distances = dict(pool.map(clearance_at, sorted({p[2] for p in points})))
    if hashes() != fingerprint:
        raise RuntimeError("Input geometry changed during inspection")
    summary = {}
    for tag, branch in branches.items():
        hits = [(float(s[0]), common[key(s)]) for s in branch if common[key(s)] > EPS]
        summary[tag] = {"states": len(branch), "independent_relative_poses": len({key(s) for s in branch}),
                        "max_driven_angle_step_deg": float(max(np.abs(np.diff([s[0] for s in branch])))),
                        "maximum_common_mm3": max(common[key(s)] for s in branch), "positive_intersections": hits}
    housing = single(INPUTS[4])
    rivets = {Path(p).stem: continuous_rivet(p,housing) for p in INPUTS[2:4]}
    result = {"input_sha256": fingerprint, "volume_threshold_mm3": EPS, "rotor_cam": summary,
              "unique_rotor_cam_boolean_operations": len(common),
              "selected_rotor_cam_distances": [{"branch": tag, "drive_deg": d, "distance_mm": distances[p]} for tag,d,p in points],
              "rivets_against_back_body": rivets, "rotor_cam_continuous_eject": continuous_eject()}
    if hashes() != fingerprint:
        raise RuntimeError("Input geometry changed during inspection")
    (HERE/"internal_stroke.json").write_text(json.dumps(result, indent=2)+"\n", encoding="utf-8")
    if any(row["positive_intersections"] for row in summary.values()) or any(r["swept_common_mm3"] > EPS for r in rivets.values()):
        raise SystemExit("Positive solid intersections found; see internal_stroke.json")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--workers", type=int, default=3)
    main(parser.parse_args().workers)
