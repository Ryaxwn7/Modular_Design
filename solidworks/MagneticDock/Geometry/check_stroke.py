"""Screen exact solid intersections in a single head and between the two identical heads."""

import argparse
import csv
import hashlib
import json
from itertools import combinations, product

import numpy as np
from build_heads import FACE, HERE, LIFT, TURN, eject_lift, placed, read_servo, rz, xy
from OCP.Bnd import Bnd_Box
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

C = np.array([*xy(4.5, 12), 0])
M = C + np.array([*xy(2.88, 45), 0])
FLIP = np.diag([1.0, -1.0, -1.0])
EPS = 1e-6


def bounds(shape):
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, b, False, False)
    return np.array(b.Get()).reshape(2, 3)


def input_fingerprint():
    """Identify the resolved geometry of every part; reject changes during the run."""
    records = {}
    for manifest in (
        HERE / "geometry.csv",
        HERE.parent / "Drive/drive.csv",
        HERE.parent / "Electronics/electronics.csv",
    ):
        if manifest.exists():
            for row in csv.DictReader(manifest.open(encoding="utf-8-sig")):
                path = manifest.parent / "Parts" / (row["part"] + ".step")
                records[str(path.relative_to(HERE.parent))] = hashlib.sha256(
                    path.read_bytes()
                ).hexdigest()
    tube = HERE / "ModifiedTube/lower_tube.step"
    records[str(tube.relative_to(HERE.parent))] = hashlib.sha256(
        tube.read_bytes()
    ).hexdigest()
    return hashlib.sha256(json.dumps(records, sort_keys=True).encode()).hexdigest()


def drive_manifest(candidate=None):
    if candidate:
        anchor=HERE.parent/candidate["motor_carrier"]["path"]
        return anchor.parent.parent/"drive.csv"
    return HERE.parent/"Drive/drive.csv"


def load(candidate=None):
    parts = {}
    for path in [
        HERE / "geometry.csv",
        drive_manifest(candidate),
        HERE.parent / "Electronics/electronics.csv",
    ]:
        if not path.is_file():
            continue
        for row in csv.DictReader(path.open(encoding="utf-8-sig")):
            name = row["part"]
            s = placed(
                read_servo(path.parent / "Parts" / (name + ".step"))[0],
                np.eye(3),
                np.array([0.0, 0.0, -FACE]),
            )
            b = bounds(s)
            parts[name] = (s, row["group"], np.array(list(product(*b.T))))
    return parts


def active(group, angle):
    if group == "spring_rest":
        return angle >= 0
    if group == "spring_out":
        return angle == -45
    if group == "detent_rest":
        return angle in (0, 30 + TURN)
    if group == "detent_flex":
        return angle not in (0, 30 + TURN)
    return True


def transform(group, angle,gear_ratios=(6.,-18.)):
    drive = angle
    slide = max(0.0, min(1.0, drive / 30)) * LIFT
    rot = max(0.0, drive - 30)
    ejected = eject_lift(drive)
    if group == "tray":
        return rz(rot), np.array([0.0, 0.0, slide])
    if group == "plunger":
        return np.eye(3), np.array([0.0, 0.0, slide])
    if group == "pusher":
        return np.eye(3), np.array([0.0, 0.0, ejected])
    if group == "drive":
        return rz(drive), np.zeros(3)
    if group in ("compound", "pinion"):
        r = rz(drive * gear_ratios[0 if group=="compound" else 1])
        o = C if group == "compound" else M
        return r, o - r @ o
    return np.eye(3), np.zeros(3)


def transform_state(group, drive, lift, turn,gear_ratios=(6.,-18.)):
    if group == "tray":
        return rz(turn), np.array([0.0, 0.0, lift])
    if group == "plunger":
        return np.eye(3), np.array([0.0, 0.0, lift])
    return transform(group, drive,gear_ratios)


def interference(a, b):
    op = BRepAlgoAPI_Common(a, b)
    if not op.IsDone():
        raise RuntimeError("Solid intersection failed")
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(op.Shape(), p, True)
    return p.Mass()


def stroke_states(angles, loaded=False, guided=False, seated_gap=None):
    states = [
        (
            angle,
            max(0.0, min(1.0, angle / 30)) * LIFT,
            max(0.0, angle - 30),
            max(0.0, eject_lift(angle) - 0.04),
        )
        for angle in angles
    ]
    if guided:
        states = [
            (30.0 * dz / LIFT, dz, 0.0, gap)
            for dz, gap in (
                (0.0, 3.0),
                (0.0, 0.15),
                (0.10, 0.15),
                (0.25, 0.15),
                (0.375, 0.15),
                (0.50, 0.15),
                (0.50, 0.075),
                (0.50, 0.0),
                (0.60, 0.0),
                (0.70, 0.0),
            )
        ]
    if loaded:
        # Quasistatic separation first closes the gap at the receiver lip.
        # During unloading the compliant links move the two faces back together.
        if seated_gap is None:
            seated_gap=next(
                s["face_gap_mm"]
                for s in json.loads((HERE / "poses.json").read_bytes())
                if s["name"] == "LoadedLocked"
            )
        shoulder_gap = seated_gap - 0.130
        lock_angle = 30.0 + TURN
        states = [(lock_angle, LIFT, TURN, 0.0)] + [
            (lock_angle, LIFT + dz, TURN, shoulder_gap + dz)
            for dz in (0.0, 0.015, 0.04, 0.08, 0.13)
        ]
        # The return flank forces the tray down after unloading. The fixture closes
        # the faces as the unlocked gap disappears. The rotor remains in its key
        # angle until its pocket is axially clear; subsequent motion takes up backlash.
        for d, float_down in (
            (1.0, 0.130),
            (2.0, 0.130),
            (2.25, 0.105),
            (2.5, 0.075),
            (2.75, 0.058),
            (3.0, 0.040),
            (3.25, 0.022),
            (3.5, 0.004),
            (3.65, -0.006),
            (3.72, -0.010),
        ):
            states.append(
                (lock_angle - d, LIFT + float_down, TURN, max(0.0, float_down))
            )
        for rot in (TURN - 0.35, TURN - 0.7, TURN - 1.5, 18.0, 12.0, 6.0, 2.0, 0.0):
            states.append((30 + rot - 3.72, LIFT - 0.010, rot, 0.0))
    return states


def run(angles, suffix, loaded=False, guided=False):
    fingerprint = input_fingerprint()
    model = load()
    history = {}
    records = []
    states = stroke_states(angles,loaded,guided)
    for angle, lift, turn, gap in states:
        # At negative angles the plunger takes up its 0.04 mm recess before pushing.
        active_names = [n for n, (_, g, _) in model.items() if active(g, angle)]
        passive_names = [n for n, (_, g, _) in model.items() if active(g, 0)]
        boxes = {}
        bodies = {}
        poses = {}
        for side, clock, names in [(0, 0, active_names)] + [
            (1, i, passive_names) for i in (60, 180, 300)
        ]:
            for name in names:
                _sh, g, vertices = model[name]
                r, t = (
                    transform_state(g, angle, lift, turn)
                    if side == 0
                    else transform(g, 0)
                )
                if side:
                    r = rz(clock) @ FLIP @ r
                    t = rz(clock) @ FLIP @ t + np.array([0.0, 0.0, gap])
                key = (side, clock, name)
                pts = vertices @ r.T + t
                boxes[key] = np.array([pts.min(axis=0), pts.max(axis=0)])
                poses[key] = (r, t)
        pairs = [((0, 0, a), (0, 0, b)) for a, b in combinations(active_names, 2)]
        for clock in (60, 180, 300):
            pairs.extend(
                ((0, 0, a), (1, clock, b))
                for a, b in product(active_names, passive_names)
            )
        checked = 0
        hits = []
        for a, b in pairs:
            ba, bb = boxes[a], boxes[b]
            if np.min(np.minimum(ba[1], bb[1]) - np.maximum(ba[0], bb[0])) <= 1e-6:
                continue
            ra, ta = poses[a]
            rb, tb = poses[b]
            # Common rigid motion leaves interference volume unchanged.
            rel = tuple(np.round(np.r_[(ra.T @ rb).ravel(), ra.T @ (tb - ta)], 9))
            key = (a[2], b[2], rel)
            if key not in history:
                for k in (a, b):
                    if k not in bodies:
                        bodies[k] = placed(model[k[2]][0], *poses[k])
                history[key] = interference(bodies[a], bodies[b])
                checked += 1
            if history[key] > 1.0e-5:
                hits.append((b[1], a[2], b[2], history[key]))
        records.append((angle, lift, turn, gap, len(pairs), checked, len(hits)))
        print(f"{angle} deg, lift {lift}: candidates {checked} hits {hits}", flush=True)
        with (HERE / f"stroke_contacts{suffix}.csv").open("a", newline="") as f:
            w = csv.writer(f)
            for clock, a, b, volume in hits:
                w.writerow([angle, lift, clock, a, b, volume])
    if input_fingerprint() != fingerprint:
        raise RuntimeError("Head or drive parts changed during the check")
    (HERE / f"stroke_inputs{suffix}.json").write_text(
        json.dumps(
            {
                "geometry_sha256": fingerprint,
                "states": [
                    {"drive_deg": d, "lift_mm": l, "turn_deg": t, "gap_mm": g}
                    for d, l, t, g in states
                ],
            },
            indent=2,
        )
        + "\n"
    )
    with (HERE / f"stroke_samples{suffix}.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "drive_deg",
                "tray_lift_mm",
                "tray_turn_deg",
                "pair_face_gap_mm",
                "pair_count",
                "new_exact_intersections",
                "positive_intersections",
            ]
        )
        w.writerows(records)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument(
        "--angles",
        nargs="+",
        type=float,
        default=[
            0,
            5,
            10,
            15,
            20,
            25,
            30,
            35,
            40,
            45,
            30 + TURN * 0.83,
            30 + TURN,
            -3,
            -12,
            -18,
            -26,
            -34,
            -40,
            -45,
        ],
    )
    p.add_argument("--suffix", default="")
    group = p.add_mutually_exclusive_group()
    group.add_argument("--loaded", action="store_true")
    group.add_argument("--guided", action="store_true")
    args = p.parse_args()
    (HERE / f"stroke_contacts{args.suffix}.csv").write_text(
        "drive_deg,tray_lift_mm,peer_clock_deg,part_a,part_b,intersection_mm3\n"
    )
    run(args.angles, args.suffix, args.loaded, args.guided)
