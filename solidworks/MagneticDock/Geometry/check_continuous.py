"""Continuously check cross-leg and chassis clearance over the 17 prescribed nominal strokes."""

import argparse
import csv
import hashlib
import json
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
from build_heads import FACE, HERE, WORK, combine, cylinder, placed, read_servo
from check_stroke import active, bounds, input_fingerprint, load
from OCP.Bnd import Bnd_OBB
from OCP.BRepBndLib import BRepBndLib

sys.path.insert(0, str(WORK / "solidworks/FourLeg/Verification"))
from examples.mechanical_assembly_motion import AssemblySweep
from examples.mechanical_harness_clearance import corners
from examples.mechanical_integration import inventory_part
from examples.mechanical_thin_yaw import Box
from verify_fold_ports import RUN, RobotModel, forward, frame_at, inspect_sources


def part(name, n, frame, shape):
    p = inventory_part(name, n, frame, shape)
    b = Bnd_OBB()
    BRepBndLib.AddOBB_s(shape, b, False, False, True)
    axes = np.array([getattr(b, k + "Direction")().Coord() for k in "XYZ"]).T
    half = np.array([getattr(b, k + "HSize")() for k in "XYZ"]) + 1e-6
    return replace(p, box=Box(name, np.array(b.Center().Coord()), axes, half))


class HeadSweep(AssemblySweep):
    def full_roll_gap(self, rotor_id, fixed_id, rotor_pose, fixed_pose, fixed_solid):
        if rotor_id not in self.roll_cover_cache:
            # Our local bounding boxes may be tilted relative to the rotor axis.
            points = corners(self.parts[rotor_id].box)
            lo, hi = points[:, 2].min() - 1e-6, points[:, 2].max() + 1e-6
            radius = np.linalg.norm(points[:, :2], axis=1).max() + 1e-6
            self.roll_cover_cache[rotor_id] = cylinder((0, 0, lo), (0, 0, 1), radius, hi - lo)
        return super().full_roll_gap(rotor_id, fixed_id, rotor_pose, fixed_pose, fixed_solid)


def inventory(native,candidate=None):
    labels, old, _, info = inspect_sources(native)
    m = RobotModel((RUN / "generate/robot.urdf").read_bytes())
    home = forward(m, np.zeros(8))
    roles = {
        r["part"]: r["motion_group"]
        for r in csv.DictReader(
            (WORK / "solidworks/R23/Motion/component_frames.csv").open(
                encoding="utf-8-sig"
            )
        )
    }
    tube = read_servo(HERE / "ModifiedTube/lower_tube.step")[0]
    parts = []
    for r, s in zip(labels, old):
        name, n, f = r["part"], int(r["leg"]), r["frame"]
        if name == "datum_foot":
            continue
        pose = frame_at(home, f)
        local = placed(s, pose.rotation.T, -pose.rotation.T @ pose.position * 1000)
        if name == "lower_tube":
            local = tube
        # Enclose pinion groups around their own input axes through all clock angles.
        role = roles.get(name, "")
        if role in ("YawInput", "PitchInput"):
            b = bounds(local)
            corners = np.array(
                [[x, y, z] for x in b[:, 0] for y in b[:, 1] for z in b[:, 2]]
            )
            if role == "YawInput":
                ang = math.radians([0, -60, 60, 60][n - 1])
                cx = 8.4 * math.cos(ang) - 14.549226783579 * math.sin(ang)
                cy = 8.4 * math.sin(ang) + 14.549226783579 * math.cos(ang)
                rad = np.linalg.norm(corners[:, :2] - [cx, cy], axis=1).max() + 1e-6
                local = cylinder(
                    (cx, cy, b[0, 2] - 1e-6), (0, 0, 1), rad, b[1, 2] - b[0, 2] + 2e-6
                )
            else:
                rad = np.linalg.norm(corners[:, [0, 2]] - [0, 9], axis=1).max() + 1e-6
                local = cylinder(
                    (0, b[0, 1] - 1e-6, 9), (0, 1, 0), rad, b[1, 1] - b[0, 1] + 2e-6
                )
        parts.append(part(name, n, f, local))
    cutoff = len(parts)
    fingerprint = input_fingerprint()
    new = load(candidate)
    if candidate:
        from check_stroke import drive_manifest
        journal=drive_manifest(candidate)
        with journal.open() as f:
            groups={r["part"]:r["group"] for r in csv.DictReader(f)}
        def verify_candidate():
            for item in candidate.values():
                if hashlib.sha256((HERE.parent/item["path"]).read_bytes()).hexdigest()!=item["sha256"]:
                    raise ValueError("Candidate geometry changed: "+item["path"])
        verify_candidate()
        for name,item in candidate.items():
            shape=placed(read_servo(HERE.parent/item["path"])[0],np.eye(3),np.array([0.,0.,-FACE]))
            group=groups[name] if name in groups else new[name][1]
            new[name]=(shape,group,None)
    for n in range(1, 5):
        for nm, (shape, g, _) in new.items():
            if active(g, 0.0):
                parts.append(
                    part(
                        nm,
                        n,
                        m.active[2 * n - 1].child,
                        placed(shape, np.eye(3), np.array([0.0, 0.0, FACE])),
                    )
                )
    head_end = len(parts)
    bus_base = HERE.parent / "Electronics"
    bus_rows = list(
        csv.DictReader((bus_base / "pitch_bus.csv").open(encoding="utf-8-sig"))
    )
    bus_paths = {
        r["part"]: bus_base / "BusParts" / (r["part"] + ".step")
        for r in bus_rows
        if r["group"] in ("bus_pitch", "bus_yaw")
    }

    def bus_hash():
        return {
            n: hashlib.sha256(path.read_bytes()).hexdigest()
            for n, path in bus_paths.items()
        }

    bus_fingerprint = bus_hash()
    annulus = combine(
        cylinder((0.0, -22.0, 0.0), (0.0, 1.0, 0.0), 12.55, 1.50),
        cylinder((0.0, -22.1, 0.0), (0.0, 1.0, 0.0), 6.25, 1.70),
        cut=True,
    )
    bus = [
        (r["part"], r["group"], read_servo(bus_paths[r["part"]])[0])
        for r in bus_rows
        if r["part"] in bus_paths
    ]
    for n in range(1, 5):
        for name, group, shape in bus + [
            ("flex_circumferential_envelope", "bus_yaw", annulus)
        ]:
            frame = m.active[2 * n - 1 if group == "bus_pitch" else 2 * n - 2].child
            if group == "bus_yaw":
                shape = placed(shape, np.eye(3), np.array([0.0, 0.0, 20.6]))
            parts.append(part(name, n, frame, shape))
    sweep = HeadSweep(m, parts, 0.10)
    cross = sweep.pairs[sweep.pairs[:, 1] >= cutoff]
    same = np.array(
        [
            (i, j)
            for i in range(cutoff)
            for j in range(cutoff, head_end)
            if parts[i].leg == parts[j].leg
            and sweep.dependencies[i] != sweep.dependencies[j]
        ]
    )
    pitch_pairs = np.vstack((cross, same))
    # A common rotation is rigid in a same-leg pair that shares the yaw joint.
    # The discrete assembly check covers its starting relationship.
    yaw_pairs = np.vstack(
        (cross, [pair for pair in same if not sweep.dependencies[pair[0]]])
    )
    stages = json.loads(
        (RUN / "r19_assembly_motion/r19_half_mm_strokes.json").read_bytes()
    )["stages"]
    def verify_inputs():
        if input_fingerprint() != fingerprint or bus_fingerprint != bus_hash():
            raise RuntimeError("Head or loom components changed during continuous motion check")
        if candidate:
            verify_candidate()
    inputs = dict(native_source=info, head_sha256=fingerprint, bus_parts_sha256=bus_fingerprint)
    if candidate:
        inputs["candidate_parts"]=candidate
    return sweep, yaw_pairs, pitch_pairs, stages, inputs, verify_inputs


def run(native):
    sweep, yaw_pairs, pitch_pairs, stages, inputs, verify_inputs = inventory(native)
    records = []
    for stage in stages:
        index = stage["stage"]
        path = np.deg2rad([stage["from_deg"], stage["to_deg"]])
        if index == 1:
            sweep.certified.clear()
        sweep.pairs = yaw_pairs if index == 0 else pitch_pairs
        out = sweep.check(path, index == 0)
        records.append(dict(stage=index, **out))
        print(
            index,
            out["verified"],
            out.get("clearance_lower_bound_mm"),
            out.get("witnesses"),
            flush=True,
        )
        if not out["verified"]:
            break
    verify_inputs()
    (HERE / "continuous_fold.json").write_text(
        json.dumps(
            {
                "margin_mm": 0.10,
                "scope": "new stowed parts against other legs, chassis and same-leg relative-motion parts; fixed pitch wiring and wire flexure annulus against other legs/chassis only; freely spun cylinders bound all joint input gears; nominal path",
                **inputs,
                "stages": records,
            },
            indent=2,
        ),
        encoding="utf8",
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--native", required=True, type=Path)
    run(p.parse_args().native)
