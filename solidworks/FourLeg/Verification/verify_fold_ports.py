"""Recheck all four docking feet against the chassis and the other legs at R19 stroke samples."""

import argparse
import csv
import hashlib
import json
import sys
from itertools import product
from pathlib import Path

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer

HERE = Path(__file__).resolve().parent
SWARM = HERE.parents[2] / "swarm-bots"
sys.path.insert(0, str(SWARM))
from examples.mechanical_integration import frame_at
from examples.mechanical_single_leg import placed, shared_volume
from OCP.STEPControl import STEPControl_Reader
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel

RUN = SWARM / "runs/mechanical_design_300g"


def inspect_sources(native_step):
    data = native_step or RUN / "r18_foot_datum/r18_four_leg_datum_assembly.step"
    reader = STEPControl_Reader()
    reader.ReadFile(str(data))
    if not reader.TransferRoots():
        raise ValueError(f"Cannot load solid geometry from {data}")
    explorer = TopExp_Explorer(reader.OneShape(), TopAbs_SOLID)
    with (HERE / "source_bodies.csv").open(encoding="utf-8") as stream:
        labels = sorted(csv.DictReader(stream), key=lambda r: int(r["archive_index"]))
    expected = np.array(
        [[float(row[f"center_{axis}_mm"]) for axis in "xyz"] for row in labels]
    )
    volumes = np.array([float(row["volume_mm3"]) for row in labels])
    if native_step:
        with (HERE.parent / "assembly_verification.csv").open(
            encoding="utf-8-sig"
        ) as stream:
            native = {
                (r["leg"], r["part"]): r
                for r in csv.DictReader(stream)
                if r["configuration"] == "Neutral"
            }
        if len(native) != len(labels):
            raise ValueError("SolidWorks inventory size mismatch")
        volumes = np.array(
            [float(native[r["leg"], r["part"]]["volume_mm3"]) for r in labels]
        )
        chassis_index = next(i for i, r in enumerate(labels) if r["part"] == "chassis")
        revised = json.loads((HERE / "chassis_relief.json").read_text())
        expected[chassis_index] = revised["modified_centroid_mm"]
    bodies, corners, centers, mass = [], [], [], []
    while explorer.More():
        solid = explorer.Current()
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(solid, props, True)
        centers.append(props.CentreOfMass().Coord())
        mass.append(props.Mass())
        bodies.append(solid)
        box = Bnd_Box()
        BRepBndLib.AddOptimal_s(solid, box, False, False)
        bounds = np.reshape(box.Get(), (2, 3))
        corners.append(np.array(list(product(*bounds.T))))
        explorer.Next()
    if len(bodies) != len(labels) or len(bodies) != 394:
        raise ValueError(f"Expected 394 solids, found {len(bodies)}")
    dv = np.abs(np.asarray(mass)[None, :] - volumes[:, None])
    dc = np.linalg.norm(expected[:, None, :] - np.asarray(centers)[None, :, :], axis=2)
    candidates = (
        ((dc <= 0.035) & (dv <= np.maximum(0.002, 0.003 * volumes[:, None])))
        if native_step
        else ((dc < 0.0005) & (dv <= 0.0001 * volumes[:, None]))
    )
    if not np.all(candidates.sum(axis=0) == 1) or not np.all(
        candidates.sum(axis=1) == 1
    ):
        for i, row in enumerate(candidates):
            if row.sum() != 1:
                j = np.argmin(dc[i] + dv[i] / max(1.0, volumes[i]))
                print(
                    "unmatched or ambiguous",
                    labels[i]["leg"],
                    labels[i]["part"],
                    row.sum(),
                    "candidate centroid error",
                    dc[i, j],
                    "volume delta",
                    dv[i, j],
                )
        raise ValueError("Missing or ambiguous body match; refusing to infer order")
    order = np.argmax(candidates, axis=1)
    matched = candidates.nonzero()
    info = {
        "source_step_sha256": hashlib.sha256(data.read_bytes()).hexdigest(),
        "source_step": data.name,
        "matched_solids": len(order),
        "max_centroid_difference_mm": float(dc[matched].max()),
        "max_relative_volume_difference": float((dv / volumes[:, None])[matched].max()),
    }
    return labels, [bodies[i] for i in order], np.array(corners)[order], info


def run(native_step, output):
    labels, bodies, corners, info = inspect_sources(native_step)
    leg = np.array([int(label["leg"]) for label in labels])
    feet = [i for i, label in enumerate(labels) if label["part"] == "datum_foot"]
    frames = [label["frame"] for label in labels]
    urdf = (RUN / "generate/robot.urdf").read_bytes()
    model = RobotModel(urdf)
    home = forward(model, np.zeros(8))
    archive = json.loads(
        (RUN / "r19_assembly_motion/r19_half_mm_strokes.json").read_bytes()
    )
    tolerance = json.loads(
        (RUN / "r20_fold_tolerance/r20_half_degree_verified.json").read_bytes()
    )
    if (
        len(archive["stages"]) != 17
        or archive["urdf_sha256"] != tolerance["urdf_sha256"]
        or archive["urdf_sha256"] != hashlib.sha256(urdf).hexdigest()
    ):
        raise ValueError("Motion reports use different URDFs or lack a stroke")
    cache = {}
    pair_cache = {}
    rows = []

    def sample(angles):
        key = tuple(angles)
        if key in cache:
            return cache[key]
        state = forward(model, np.deg2rad(angles))
        transforms = {}
        for frame in set(frames):
            before = frame_at(home, frame)
            after = frame_at(state, frame)
            rot = after.rotation @ before.rotation.T
            transforms[frame] = (rot, (after.position - rot @ before.position) * 1000)
        part_frames = frames.copy()
        if native_step:
            with (HERE.parents[1] / "R23/Motion/component_frames.csv").open(
                encoding="utf-8-sig"
            ) as stream:
                inputs = {
                    r["part"]: r["motion_group"]
                    for r in csv.DictReader(stream)
                    if r["motion_group"].endswith("Input")
                }
            for i, row in enumerate(labels):
                kind = inputs.get(row["part"])
                if not kind:
                    continue
                number = int(row["leg"])
                group = f"{number}_{kind}"
                part_frames[i] = group
                if group in transforms:
                    continue
                base = frame_at(home, model.active[2 * number - 1].name)
                yaw, pitch = np.deg2rad(angles[2 * number - 2 : 2 * number])
                if kind == "YawInput":
                    phase = np.deg2rad([0, -60, 60, 60][number - 1])
                    xyz = [
                        8.4 * np.cos(phase) - 14.549226783579 * np.sin(phase),
                        8.4 * np.sin(phase) + 14.549226783579 * np.cos(phase),
                        0,
                    ]
                    z, y = -5 * yaw, 0.0
                else:
                    xyz = [0, 0, 9.0]
                    z, y = yaw, -pitch
                c, s, u, v = np.cos(z), np.sin(z), np.cos(y), np.sin(y)
                rot = (
                    base.rotation
                    @ np.array([[c * u, -s, c * v], [s * u, c, s * v], [-v, 0, u]])
                    @ base.rotation.T
                )
                point = base.position * 1000 + base.rotation @ xyz
                transforms[group] = rot, point - rot @ point
        transformed = np.stack(
            [
                c @ transforms[f][0].T + transforms[f][1]
                for c, f in zip(corners, part_frames)
            ]
        )
        lo = transformed.min(axis=1)
        hi = transformed.max(axis=1)
        prepared = {}

        def actual(index):
            if index not in prepared:
                prepared[index] = placed(bodies[index], *transforms[part_frames[index]])
            return prepared[index]

        result = []
        for i in feet:
            bound = np.linalg.norm(
                np.maximum(0, np.maximum(lo[i] - hi, lo - hi[i])), axis=1
            )
            best, witness, overlap = float("inf"), None, 0.0
            for j in np.argsort(bound):
                if bound[j] > best + 1e-6:
                    break
                if leg[j] == leg[i]:
                    continue
                if bound[j] >= 2.0:
                    if bound[j] < best:
                        best, witness = bound[j], j
                    break
                ai = 2 * (leg[i] - 1)
                aj = 2 * (leg[j] - 1)
                pair = (
                    i,
                    j,
                    tuple(angles[ai : ai + 2]),
                    tuple(angles[aj : aj + 2]) if leg[j] else (),
                )
                if pair not in pair_cache:
                    measure = BRepExtrema_DistShapeShape(actual(i), actual(j))
                    if not measure.IsDone():
                        raise RuntimeError("Solid distance query failed")
                    gap = measure.Value()
                    volume = shared_volume(actual(i), actual(j)) if gap < 1e-6 else 0.0
                    pair_cache[pair] = gap, volume
                gap, volume = pair_cache[pair]
                if gap < best - 1e-9 or (gap <= best + 1e-9 and volume > overlap):
                    best, witness = gap, j
                overlap = max(overlap, volume)
            result.append(
                (leg[i], leg[witness], labels[witness]["part"], best, overlap)
            )
        cache[key] = result
        return result

    stages = archive["stages"]
    for a, t in zip(stages, tolerance["stages"], strict=True):
        if (
            a["from_deg"] != t["from_deg"]
            or a["to_deg"] != t["to_deg"]
            or not a["verified"]
            or not t["verified"]
        ):
            raise ValueError("Missing or mismatched archived stage")
        for fraction in (0.0, 0.5, 1.0):
            angles = (1 - fraction) * np.array(a["from_deg"]) + fraction * np.array(
                a["to_deg"]
            )
            for leg_id, target_leg, part, gap, volume in sample(angles):
                if gap < 0.50 or volume > 1e-5:
                    raise ValueError(
                        f"Unexpected contact at {angles}: leg {leg_id} vs {part}"
                    )
                rows.append(
                    [
                        a["stage"],
                        fraction,
                        *angles,
                        leg_id,
                        target_leg,
                        part,
                        gap,
                        volume,
                        a["clearance_lower_bound_mm"],
                        t["clearance_lower_bound_mm"],
                    ]
                )
        print("stage", a["stage"], "verified", flush=True)
    control_angles = [
        np.rad2deg(joint.limits[(i // 2) % 2]) if i % 2 else 0.0
        for i, joint in enumerate(model.active)
    ]
    control = sample(control_angles)
    if not any(
        {int(f), int(g)} == {2, 4} and part == "datum_foot" and vol > 40
        for f, g, part, gap, vol in control
    ):
        raise ValueError(
            "Expected interference in the excluded combination was not detected"
        )
    for f, g, part, gap, vol in control:
        rows.append(
            [
                "collision_control",
                1,
                0,
                -120,
                0,
                120,
                0,
                -120,
                0,
                120,
                f,
                g,
                part,
                gap,
                vol,
                "",
                "",
            ]
        )
    with output.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "stage",
                "progress",
                *(
                    f"{axis}{leg}_deg"
                    for leg in range(1, 5)
                    for axis in ("yaw", "pitch")
                ),
                "foot_leg",
                "witness_leg",
                "witness_part",
                "sample_gap_lower_bound_mm",
                "max_overlap_mm3",
                "archived_full_stroke_nominal_bound_mm",
                "archived_full_stroke_tolerance_bound_mm",
            ]
        )
        writer.writerows(rows)
    info["distinct_poses_including_control"] = len(cache)
    output.with_suffix(".source.json").write_text(
        json.dumps(info, indent=2) + "\n", encoding="utf-8"
    )
    print(
        "poses",
        len(cache),
        "minimum sampled gap lower bound",
        min(r[-4] for r in rows if r[0] != "collision_control"),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native-step", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    run(
        args.native_step,
        args.output
        or HERE / ("native_fold_ports.csv" if args.native_step else "fold_ports.csv"),
    )
