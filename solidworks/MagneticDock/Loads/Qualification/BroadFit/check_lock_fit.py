"""Intersect the candidate rotor with both identical receivers and the opposing rotor."""
import argparse
import csv
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "Geometry"))
from build_heads import FACE, placed, read_servo, rz
from check_stroke import EPS, FLIP, interference, stroke_states
from check_candidate_head import first_contact


def check(rotor_file, cap_file, output, lifts, roll, offset, journal, loaded_gap,measure_seat=False,release=False):
    rotor = read_servo(rotor_file)[0]
    cap = read_servo(cap_file)[0]
    seating=None
    if measure_seat:
        to_face=np.array([0.,0.,-FACE])
        seating=first_contact(placed(rotor,np.eye(3),to_face),placed(cap,np.eye(3),to_face),
                              roll,offset,journal)
        # This routine starts at .70 mm lift and follows the remaining .13 mm.
        loaded_gap=seating["face_gap_mm"]-.13
        if loaded_gap<0:
            raise ValueError("No available initial face clearance for the measured take-up")
    output.parent.mkdir(parents=True, exist_ok=True)
    columns = ["state", "lift_mm", "turn_deg", "face_gap_mm", "roll_error_deg",
               "offset_x_mm", "offset_y_mm", "journal_x_mm", "journal_y_mm",
               "self_cap_mm3", "peer_cap_mm3", "peer_rotor_mm3"]
    with output.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        states = [("stowed", 0., 0., 0.), ("guide", .50, 0., .15)]
        for lift in lifts:
            states.extend(("rotate", lift, turn, 0.) for turn in (0., 6., 12., 18., 24., 26.))
        if loaded_gap is not None:
            states.extend(("take_up",.70+dz,26.,loaded_gap+dz) for dz in (0.,.06,.13))
        if release:
            if seating is None:
                raise ValueError("Release verification requires a measured seating gap")
            states.extend((f"release_{i}",lift,turn,gap) for i,(_,lift,turn,gap) in
                          enumerate(stroke_states([],loaded=True,seated_gap=seating["face_gap_mm"])) if i>=6)
        for label, lift, turn, gap in states:
            pose = rz(60. + roll) @ FLIP
            shift = [*offset, 2*FACE + gap]
            active = placed(rotor, rz(turn), np.array([*journal, lift]))
            contacts = [interference(active, target) for target in
                        (cap, placed(cap, pose, shift), placed(rotor, pose, shift))]
            writer.writerow(dict(zip(columns, [label, lift, turn, gap, roll, *offset, *journal, *contacts])))
            stream.flush()
            print(f"{label} {lift:.3f} mm {turn:.0f} deg  " +
                  "  ".join(f"{v:.6f}" if v > EPS else "clear" for v in contacts), flush=True)
    metadata={
        path.name:hashlib.sha256(path.read_bytes()).hexdigest() for path in (rotor_file,cap_file,Path(__file__))
    }
    if seating:
        metadata.update(seating_at_0p83_mm_lift=seating,face_gap_at_0p70_mm_lift=loaded_gap)
    output.with_suffix(".json").write_text(json.dumps(metadata,indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rotor", type=Path, required=True)
    parser.add_argument("--cap", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--lifts", type=float, nargs="+", default=[.70])
    parser.add_argument("--roll", type=float, default=0.)
    parser.add_argument("--offset", type=float, nargs=2, default=[0., 0.])
    parser.add_argument("--journal", type=float, nargs=2, default=[0., 0.])
    parser.add_argument("--release",action="store_true",help="Include the reverse cam flank and angular backlash after unloading")
    choice=parser.add_mutually_exclusive_group()
    choice.add_argument("--loaded-gap",type=float,help="Initial face separation at 0.70 mm lift")
    choice.add_argument("--measure-loaded-seat",action="store_true",help="Measure first contact at the specified eccentricity and roll")
    args = parser.parse_args()
    check(args.rotor, args.cap, args.output, args.lifts, args.roll, args.offset,args.journal,args.loaded_gap,args.measure_loaded_seat,args.release)
