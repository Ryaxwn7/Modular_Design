"""Place four complete stowed magnetic heads into the verified FourLeg assembly at each fold sample."""

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from build_heads import FACE, HERE, WORK, placed, read_servo
from check_stroke import active, input_fingerprint, interference, load
from OCP.Bnd import Bnd_OBB
from OCP.BRepBndLib import BRepBndLib

sys.path.insert(0, str(WORK / "solidworks/FourLeg/Verification"))
from verify_fold_ports import RUN, RobotModel, forward, frame_at, inspect_sources


def check(native, only, out):
    labels, old, boxes, info = inspect_sources(native)
    fingerprint = input_fingerprint()
    new = load()
    model = RobotModel((RUN / "generate/robot.urdf").read_bytes())
    home = forward(model, np.zeros(8))
    archive = json.loads(
        (RUN / "r19_assembly_motion/r19_half_mm_strokes.json").read_bytes()
    )

    def obb(shape):
        bbox = Bnd_OBB()
        BRepBndLib.AddOBB_s(shape, bbox, False, False, True)
        a = np.array([getattr(bbox, n + "Direction")().Coord() for n in "XYZ"])
        h = np.array([getattr(bbox, n + "HSize")() for n in "XYZ"])
        c = np.array(bbox.Center().Coord())
        return c, a, h

    oldobb = [obb(s) for s in old]
    newobb = {n: obb(s) for n, (s, g, b) in new.items()}
    tube = read_servo(HERE / "ModifiedTube/lower_tube.step")[0]
    for number in range(1, 5):
        i = next(
            i
            for i, r in enumerate(labels)
            if r["leg"] == str(number) and r["part"] == "lower_tube"
        )
        pose = frame_at(home, model.active[2 * number - 1].child)
        old[i] = placed(tube, pose.rotation, pose.position * 1000)
        oldobb[i] = obb(old[i])
    print("loaded verified source and replacement head, tube", flush=True)
    poses = {}
    rows = []
    events = []
    cache = {}
    old_frames = []
    inputs = {
        r["part"]: r["motion_group"]
        for r in csv.DictReader(
            (WORK / "solidworks/R23/Motion/component_frames.csv").open()
        )
        if r["motion_group"].endswith("Input")
    }
    for row in labels:
        old_frames.append(
            (int(row["leg"]), inputs[row["part"]])
            if row["part"] in inputs
            else row["frame"]
        )

    def base_poses(q):
        state = forward(model, np.deg2rad(q))
        ts = {}
        for f in set(old_frames):
            if not isinstance(f, tuple):
                before = frame_at(home, f)
                after = frame_at(state, f)
                r = after.rotation @ before.rotation.T
                ts[f] = (r, 1000 * (after.position - r @ before.position))
                continue
            n, kind = f
            yb, pb = np.deg2rad(q[2 * n - 2 : 2 * n])
            b = frame_at(home, model.active[2 * n - 1].name)
            if kind == "YawInput":
                a = np.deg2rad([0, -60, 60, 60][n - 1])
                xyz = [
                    8.4 * np.cos(a) - 14.549226783579 * np.sin(a),
                    8.4 * np.sin(a) + 14.549226783579 * np.cos(a),
                    0,
                ]
                z, y = -5 * yb, 0
            else:
                xyz = [0, 0, 9]
                z, y = yb, -pb
            c, s, h, v = np.cos(z), np.sin(z), np.cos(y), np.sin(y)
            r = (
                b.rotation
                @ np.array([[c * h, -s, c * v], [s * h, c, s * v], [-v, 0, h]])
                @ b.rotation.T
            )
            o = b.position * 1000 + b.rotation @ xyz
            ts[f] = r, o - r @ o
        return state, ts

    def sample(q):
        k = tuple(q)
        if k in poses:
            return poses[k]
        state, ts = base_poses(q)
        oriented = []
        shapes = []
        corners = []
        transforms = []
        names = []
        for i, (row, s, box) in enumerate(zip(labels, old, boxes)):
            if row["part"] == "datum_foot":
                continue
            names.append((int(row["leg"]), row["part"], False))
            oriented.append(oldobb[i])
            shapes.append(s)
            transforms.append(ts[old_frames[i]])
            corners.append(box)
        old_count = len(names)
        for n in range(1, 5):
            pose = frame_at(state, model.active[2 * n - 1].child)
            r = pose.rotation
            t = pose.position * 1000 + r @ np.array([0, 0, FACE])
            for name, (s, g, box) in new.items():
                if active(g, 0.0):
                    oriented.append(newobb[name])
                    names.append((n, name, True))
                    shapes.append(s)
                    corners.append(box)
                    transforms.append((r, t))
        limits = np.array(
            [
                np.array([(b @ r.T + t).min(0), (b @ r.T + t).max(0)])
                for b, (r, t) in zip(corners, transforms)
            ]
        )
        lo, hi = limits[:, 0], limits[:, 1]
        obbc = np.stack([r @ c + t for (c, a, h), (r, t) in zip(oriented, transforms)])
        obba = np.stack([a @ r.T for (c, a, h), (r, t) in zip(oriented, transforms)])
        obbh = np.stack([h for c, a, h in oriented])

        def obb_gap(i, j):
            ca, cb = obbc[i], obbc[j]
            a, b = obba[i], obba[j]
            vec = np.cross(a[:, None, :], b[None, :, :]).reshape(9, 3)
            length = np.linalg.norm(vec, axis=1)
            good = length > 1e-7
            ax = np.vstack((a, b, vec[good] / length[good, None]))
            gap = (
                np.abs(ax @ (ca - cb))
                - abs(ax @ a.T) @ obbh[i]
                - abs(ax @ b.T) @ obbh[j]
            )
            return max(0.0, float(max(gap)))

        mins = {n: [float("inf"), None] for n in range(1, 5)}
        hits = []
        for i in range(old_count, len(names)):
            n, part, _ = names[i]
            lower = np.linalg.norm(
                np.maximum(0, np.maximum(lo[i] - hi, lo - hi[i])), axis=1
            )
            mask = np.array(
                [
                    not is_new or (j != i and leg != n)
                    for j, (leg, _, is_new) in enumerate(names)
                ]
            )
            # Resolve all pairs with a box gap below 0.10 mm. For the rest retain their conservative box bound.
            for j in np.where(mask & (lower < 0.1000001))[0]:
                obgap = obb_gap(i, j)
                if obgap > 1e-6:
                    lower[j] = max(lower[j], obgap)
                    continue
                m, label, _j_new = names[j]
                ra, ta = transforms[i]
                rb, tb = transforms[j]
                relative = tuple(
                    np.round(np.r_[(ra.T @ rb).ravel(), ra.T @ (tb - ta)], 7)
                )
                key = (i, j, relative)
                if key not in cache:
                    # Query in the original component frame to avoid global round-off.
                    a = shapes[i]
                    b = placed(shapes[j], ra.T @ rb, ra.T @ (tb - ta))
                    cache[key] = 0.0, interference(a, b)
                gap, volume = cache[key]
                lower[j] = gap
                if volume > 1e-5:
                    hits.append((n, part, m, label, volume))
            # Intentional mounting/seat and clamp contact is kept in the event list; report motion clearance separately.
            if part == "back_body":
                mask &= np.array(
                    [not (leg == n and nm == "lower_tube") for leg, nm, _ in names]
                )
            if part.startswith(("board_clamp", "tube_clamp")):
                mask &= np.array(
                    [not (leg == n and nm == "lower_tube") for leg, nm, _ in names]
                )
            j = np.argmin(np.where(mask, lower, np.inf))
            if lower[j] < mins[n][0]:
                mins[n] = [lower[j], (part, names[j][0], names[j][1])]
        poses[k] = mins, hits
        return mins, hits

    for st in archive["stages"]:
        for f in (0.0, 0.5, 1.0):
            q = (1 - f) * np.array(st["from_deg"]) + f * np.array(st["to_deg"])
            if only and len(poses) and tuple(q) not in poses:
                break
            mins, hits = sample(q)
            for n, (v, witness) in mins.items():
                rows.append(
                    [
                        st["stage"],
                        f,
                        *q,
                        n,
                        *witness,
                        v,
                        len([h for h in hits if h[0] == n]),
                    ]
                )
            for ev in hits:
                events.append([st["stage"], f, *ev])
            print("sample", st["stage"], f, "hits", hits, flush=True)
        if only:
            break
    if input_fingerprint() != fingerprint:
        raise RuntimeError("Geometry changed during robot folding check")
    (HERE / (out + "_inputs.json")).write_text(
        json.dumps(
            {"base": info, "head_sha256": fingerprint, "modified_tube": True}, indent=2
        )
        + "\n"
    )
    with (HERE / (out + "_poses.csv")).open("w", newline="") as dest:
        w = csv.writer(dest)
        w.writerow(
            [
                "stage",
                "progress",
                *(a + str(n) + "_deg" for n in range(1, 5) for a in ("yaw", "pitch")),
                "leg",
                "new_part",
                "other_leg",
                "other_part",
                "gap_lower_bound_mm",
                "interferences",
            ]
        )
        w.writerows(rows)
    with (HERE / (out + "_hits.csv")).open("w", newline="") as dest:
        w = csv.writer(dest)
        w.writerow(
            [
                "stage",
                "progress",
                "leg",
                "part",
                "other_leg",
                "other_part",
                "volume_mm3",
            ]
        )
        w.writerows(events)
    print("completed", len(rows), "rows", len(events), "positive contacts", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, required=True)
    parser.add_argument("--only-home", action="store_true")
    parser.add_argument("--out", default="robot")
    a = parser.parse_args()
    check(a.native, a.only_home, a.out)
