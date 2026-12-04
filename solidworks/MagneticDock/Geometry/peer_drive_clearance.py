"""Bound axial clearance to the stowed peer drive at all guided clock positions."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import numpy as np

from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.TopAbs import TopAbs_VERTEX

from build_heads import BRepBuilderAPI_MakeEdge, FACE, HERE, TopExp_Explorer, disk, gp_Pnt, placed, read_servo, rz
from check_stroke import FLIP, bounds, drive_manifest, interference


def part_of(shape, tool, operation):
    cut = operation(shape, tool)
    if not cut.IsDone():
        raise RuntimeError("Could not bound solid section")
    result = cut.Shape()
    return result if TopExp_Explorer(result, TopAbs_VERTEX).More() else None


def cam_witnesses(study, rotor, cam, eccentricity, axial_stack):
    # A negative annular bound may combine azimuths which never meet. Intersect
    # actual tip and cam at full insertion, before releasing or loading the faces.
    peer_top = bounds(cam)[1, 2]
    rotor_top = bounds(rotor)[1, 2]
    reach = .70 + axial_stack
    active = part_of(rotor, disk(10., 2*FACE-peer_top-reach-.0001, 55.), BRepAlgoAPI_Common)
    peer = part_of(cam, disk(10., 2*FACE-rotor_top-reach-.0001, 55.), BRepAlgoAPI_Common)
    if active is None or peer is None:
        raise ValueError("The axial slabs are already separated")
    with (study / "peer_cam_witnesses.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow("clock_deg roll_deg turn_deg dx_mm dy_mm axial_stack_mm volume_mm3".split())
        for clock in (60., 180., 300.):
            for roll in (0., -.16, .16):
                fixed = placed(peer, rz(clock+roll) @ FLIP, np.array([0.,0.,2*FACE]))
                for turn in (0., 6., 12., 18., 24., 26.):
                    directions = [(0.,0.), (.057,.029), (-.057,-.029)]
                    for hook in (0.,120.,240.):
                        angle = math.radians(hook + turn)
                        directions.append((eccentricity*math.cos(angle), eccentricity*math.sin(angle)))
                    for x,y in directions:
                        moving = placed(active, rz(turn), np.array([x,y,reach]))
                        volume = interference(moving, fixed)
                        writer.writerow([clock,roll,turn,x,y,axial_stack,volume])
                    f.flush()


def evaluate(study, eccentricity, axial_stack, witnesses=False):
    inventory = json.loads((study / "Loads/cad_inputs.json").read_bytes())
    def solid(name):
        entry = inventory[name]
        path = HERE.parent / entry["path"]
        if hashlib.sha256(path.read_bytes()).hexdigest() != entry["sha256"]:
            raise ValueError("Geometry changed: " + name)
        return read_servo(path)[0]

    rotor = solid("lift_rotor")
    rotor_top = bounds(rotor)[1, 2]
    # The motion law keeps lift minus face gap <= 0.70 through insertion,
    # loaded take-up and reverse release. Check the actual seat for this pair.
    seating = json.loads((study / "SeatedPair/full_head_check.json").read_bytes())
    if seating["loaded_seating"]["face_gap_mm"] < .130:
        raise ValueError("Measured loaded seat violates the stroke envelope")
    max_reach = .70
    clip_floor = 2*FACE - rotor_top - max_reach - axial_stack
    axis = BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 40), gp_Pnt(0, 0, 60)).Edge()
    rows = []
    with drive_manifest(inventory).open(encoding="utf-8-sig") as f:
        names = [r["part"] for r in csv.DictReader(f) if r["group"] == "drive"]
    for name in names:
        peer = solid(name)
        peer_top = bounds(peer)[1, 2]
        def record(lower, upper, min_radius, top):
            gap = 2*FACE - top - max_reach - upper - axial_stack
            rows.append([name, lower, upper, min_radius, top, eccentricity, axial_stack, gap])

        if peer_top < clip_floor:
            record(None, peer_top, None, rotor_top)
            continue
        # Clip the axial range into overlapping slabs.  For each slab all peer
        # material lies outside min_radius, independent of clock or rotation.
        # A translated rotor point reaching it must lie outside min_radius-e.
        lower = clip_floor - .001
        while lower <= peer_top:
            upper = min(lower + .0101, peer_top + .0001)
            section = part_of(peer, disk(10., lower, upper), BRepAlgoAPI_Common)
            if section is not None:
                distance = BRepExtrema_DistShapeShape(axis, section)
                distance.Perform()
                if not distance.IsDone():
                    raise ValueError("Could not locate inner radius of " + name)
                radius = distance.Value() - .0001
                if radius > eccentricity:
                    outside = part_of(rotor, disk(radius-eccentricity,40.,60.), BRepAlgoAPI_Cut)
                else:
                    outside = rotor
                if outside is not None:
                    record(lower, upper, radius, bounds(outside)[1, 2] + .0001)
            lower += .010
        # The remainder lies at or below the start of the first slab.
        record(None, clip_floor-.001, None, rotor_top)
    with (study / "peer_drive_clearance.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow("peer_part slab_min_z_mm slab_max_z_mm inner_radius_bound_mm rotor_top_bound_mm eccentricity_mm axial_stack_mm axial_clearance_bound_mm".split())
        writer.writerows(rows)
    print("Minimum clearance bound (mm):", min(r[-1] for r in rows), flush=True)
    if witnesses:
        cam_witnesses(study, rotor, solid("follower_cam_ring"), eccentricity, axial_stack)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("--eccentricity", type=float, default=.065)
    parser.add_argument("--axial-stack", type=float, default=.016)
    parser.add_argument("--witnesses", action="store_true")
    args=parser.parse_args()
    evaluate(args.study, args.eccentricity, args.axial_stack, args.witnesses)
