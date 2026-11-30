"""Reproduce the FL2 carrier clearance pocket and quantify the remaining strut sections."""

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer

HERE = Path(__file__).resolve().parent
SWARM = HERE.parents[2] / "swarm-bots"
sys.path.insert(0, str(SWARM))
import itertools

from examples.mechanical_chassis import STRUT_RADIUS_MM, branch_segment
from examples.mechanical_single_leg import block, placed, write_step
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel


def mass(shape):
    result = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, result, True)
    return result.Mass(), list(result.CentreOfMass().Coord())


def main(export):
    runs = SWARM / "runs/mechanical_design_300g"
    model = RobotModel((runs / "generate/robot.urdf").read_bytes())
    pose = forward(model, np.zeros(8)).joints["leg_2_joint_1"]
    rotation, origin = pose.rotation, pose.position * 1000
    low, high = np.array([3.25, -3, -12.8]), np.array([10.60, 3, -8.0])
    tool = block((low + high) / 2, (high - low) / 2)
    world_tool = placed(tool, rotation, origin)
    data = STEPControl_Reader()
    data.ReadFile(str(runs / "r18_foot_datum/r18_four_leg_datum_assembly.step"))
    data.TransferRoots()
    explorer = TopExp_Explorer(data.OneShape(), TopAbs_SOLID)
    with (HERE / "source_bodies.csv").open() as f:
        labels = sorted(csv.DictReader(f), key=lambda r: int(r["archive_index"]))
    solids = {}
    for row in labels:
        if row["leg"] == "0" or (
            row["leg"] == "2" and row["part"] in ("fixed_carrier", "carrier_screw_1")
        ):
            solids[row["part"]] = explorer.Current()
        explorer.Next()
    chassis = solids.pop("chassis")
    result = BRepAlgoAPI_Cut(chassis, world_tool).Shape()
    explorer = TopExp_Explorer(result, TopAbs_SOLID)
    new = explorer.Current()
    explorer.Next()
    if explorer.More() or not BRepCheck_Analyzer(new).IsValid():
        raise ValueError("Pocket disrupts the frame solid")
    start, center = mass(chassis)
    end, new_center = mass(new)
    removed = BRepAlgoAPI_Common(chassis, world_tool).Shape()
    report = {
        "basis": "R18 archived assembly, sphere-center world coordinates, mm",
        "leg2_yaw_pocket_min_mm": low.tolist(),
        "leg2_yaw_pocket_max_mm": high.tolist(),
        "original_mm3": start,
        "modified_mm3": end,
        "removed_mm3": start - end,
        "original_centroid_mm": center,
        "modified_centroid_mm": new_center,
        "hardware": {},
        "affected_straight_members": [],
    }
    for name, part in solids.items():
        before = mass(BRepAlgoAPI_Common(chassis, part).Shape())[0]
        gap = BRepExtrema_DistShapeShape(new, part).Value()
        if before <= 0.01 or gap < 0.20:
            raise ValueError(f"Incorrect clearance for {name}")
        report["hardware"][name] = {
            "original_intersection_mm3": before,
            "revised_gap_mm": gap,
        }

    radius = STRUT_RADIUS_MM
    branches = json.loads((runs / "r7_chassis_verified/r7_chassis.json").read_bytes())[
        "mount_routes"
    ]
    involved = []
    for branch in branches:
        points = (np.array(branch["route_mm"]) - origin) @ rotation
        for a, b in itertools.pairwise(points):
            if (np.maximum(a, b) + radius < low).any() or (
                np.minimum(a, b) - radius > high
            ).any():
                continue
            cylinder, _ = branch_segment(a, b, "member")
            clip = mass(BRepAlgoAPI_Common(tool, cylinder).Shape())[0]
            if clip < 1e-6:
                continue
            involved.append(placed(cylinder, rotation, origin))
            direction = (b - a) / np.linalg.norm(b - a)
            # The clipping half-space reaches its worst axial station at the highest centerline Z.
            h = (low[2] - max(a[2], b[2])) / math.sqrt(1 - direction[2] ** 2)
            h = max(-radius, min(radius, h))
            area = radius**2 * (math.pi / 2 + math.asin(h / radius)) + h * math.sqrt(
                radius**2 - h**2
            )
            report["affected_straight_members"].append(
                {
                    "leg": branch["leg"],
                    "branch": branch["interface"],
                    "from_leg2_yaw_mm": a.tolist(),
                    "to_leg2_yaw_mm": b.tolist(),
                    "original_diameter_mm": 2 * radius,
                    "min_remaining_depth_mm": radius + h,
                    "min_area_mm2": area,
                    "min_area_fraction": area / (math.pi * radius**2),
                }
            )
    if len(involved) != 2:
        raise ValueError("Unexpected affected struts")
    combined = BRepAlgoAPI_Fuse(*involved).Shape()
    report["removed_material_outside_two_struts_mm3"] = mass(
        BRepAlgoAPI_Cut(removed, combined).Shape()
    )[0]
    if abs(report["removed_material_outside_two_struts_mm3"]) > 1e-4:
        raise ValueError("Pocket also cuts other structures")
    (HERE / "chassis_relief.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8"
    )
    if export:
        write_step(export, [new])
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export", type=Path)
    main(parser.parse_args().export)
