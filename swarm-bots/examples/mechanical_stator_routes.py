"""Locate fixed lead routes inside the continuous motion bounds of the four legs."""

from __future__ import annotations

import argparse
import json
from itertools import product
from pathlib import Path

import numpy as np

from examples.mechanical_assembly_motion import part_joint_indices
from examples.mechanical_foot_datum import make_inventory
from examples.mechanical_harness_clearance import corners
from examples.mechanical_integration import Part, frame_at, posed_box, posed_solid
from examples.mechanical_mass_budget import ARGUMENTS
from examples.mechanical_packaging import input_reports
from examples.mechanical_slip_ring_mount import STATOR_BUNDLE_RADIUS, STATOR_END, direction
from examples.mechanical_single_leg import write_step
from swarmbots.design_analysis.kinematics import ForwardResult, forward
from swarmbots.design_analysis.model import RobotModel

WIRE_GAP_MM = .50


def minimum_sinusoid(base: np.ndarray, cosine: np.ndarray, sine: np.ndarray, limits: tuple[float, float]) -> np.ndarray:
    start, stop = limits
    turning = np.arctan2(sine, cosine) + np.pi
    turning = start + np.remainder(turning - start, 2 * np.pi)
    end_min = np.minimum(base + cosine * np.cos(start) + sine * np.sin(start),
                         base + cosine * np.cos(stop) + sine * np.sin(stop))
    return np.where(turning <= stop, base - np.hypot(sine, cosine), end_min)


def motion_planes(robot: RobotModel, state: ForwardResult, parts: list[Part]) -> tuple[np.ndarray, np.ndarray, list[str]]:
    normals, distances, witnesses = [], [], []
    for leg, (yaw, pitch) in enumerate(zip(robot.active[::2], robot.active[1::2], strict=True), 1):
        yaw_pose, pitch_pose = state.joints[yaw.name], state.joints[pitch.name]
        vector = yaw_pose.rotation @ yaw.axis
        pitch_axis = pitch_pose.rotation @ pitch.axis
        pivot = pitch_pose.position * 1000
        bounds = []
        for part in parts:
            if part.leg != leg or not part_joint_indices(robot, part):
                continue
            vertices = corners(posed_box(part, frame_at(state, part.frame)))
            projection = vertices @ vector
            if part.frame == pitch.child:
                radius = vertices - pivot
                along = (radius @ pitch_axis)[:, None] * pitch_axis
                rotated = radius - along
                projection = minimum_sinusoid((pivot + along) @ vector, rotated @ vector,
                                               np.cross(pitch_axis, rotated) @ vector, pitch.limits)
            bounds.append((float(projection.min()), part.name))
        distance, witness = min(bounds)
        normals.append(vector)
        distances.append(distance)
        witnesses.append(witness)
    return np.asarray(normals), np.asarray(distances), witnesses


def radial_profiles(robot: RobotModel, state: ForwardResult, parts: list[Part]) -> list[dict]:
    profiles = []
    for index, (yaw, pitch) in enumerate(zip(robot.active[::2], robot.active[1::2], strict=True)):
        axis = state.joints[yaw.name].rotation @ yaw.axis
        origin = state.joints[yaw.name].position * 1000
        start, stop = pitch.limits
        count = int(round(np.rad2deg(stop - start) / 5))
        step = (stop - start) / count
        samples = np.zeros((count, len(robot.active)))
        samples[:, 2 * index + 1] = start + (np.arange(count) + .5) * step
        moving_state = forward(robot, samples)
        intervals = []
        for part in parts:
            if part.leg != index + 1 or not part_joint_indices(robot, part):
                continue
            pitch_moving = part.frame == pitch.child
            pose = frame_at(moving_state if pitch_moving else state, part.frame)
            box = posed_box(part, pose)
            vertices = box.center[..., None, :] + np.einsum("ki,...ji->...kj",
                np.asarray(list(product((-1, 1), repeat=3))) * box.half, box.axes)
            points = vertices - origin
            axial = points @ axis
            radius = np.linalg.norm(points - axial[..., :, None] * axis, axis=-1)
            center = box.center - origin
            polar = center - (center @ axis)[..., None] * axis
            center_radius = np.linalg.norm(polar, axis=-1)
            radial_direction = polar / np.maximum(center_radius[..., None], 1e-12)
            radial_half = np.abs(np.einsum("...j,...ji->...i", radial_direction, box.axes)) @ box.half
            swing = (2 * np.sin(step / 4) * np.linalg.norm(np.cross(corners(part.box), pitch.axis), axis=1).max()
                     if pitch_moving else 0.)
            intervals.extend(np.atleast_2d(np.stack((np.maximum(0., center_radius - radial_half - swing), radius.max(axis=-1) + swing,
                                                     axial.min(axis=-1) - swing, axial.max(axis=-1) + swing), axis=-1)).tolist())
        profiles.append({"leg": index + 1, "axis": axis.tolist(), "origin_mm": origin.tolist(), "rz_bounds_mm": intervals})
    return profiles


def leads(robot: RobotModel, state: ForwardResult, stator: dict) -> list[dict]:
    outlets = []
    for leg, (yaw, trials) in enumerate(zip(robot.active[::2], stator["stator_clock_tests"], strict=True), 1):
        row = trials[0]
        radial = direction(row["clock_deg"])
        bend = row["bend_radius_mm"]
        local = (bend + 3.30) * radial + [0., 0., STATOR_END - .08 - bend]
        frame = state.joints[yaw.name]
        outlets.append({"leg": leg, "tip_mm": (frame.position * 1000 + frame.rotation @ local).tolist(),
                        "tangent": (frame.rotation @ radial).tolist()})
    return outlets


def pocket_ports(pockets: dict, normals: np.ndarray, offsets: np.ndarray) -> list[dict]:
    ports = []
    for site in pockets["sites"]:
        trial = site["trials"][-1]
        if not trial["certified"]:
            continue
        center, axes, half = np.asarray(site["center_mm"]), np.asarray(site["axes"]), np.asarray(trial["dimensions_mm"]) / 2
        for axis, sign in product(range(3), (-1, 1)):
            approach = axes[:, axis] * sign
            others = np.asarray([k for k in range(3) if k != axis])
            for relative in product((-.55, 0., .55), repeat=2):
                point = center + half[axis] * approach + axes[:, others] @ (half[others] * relative)
                residual = float(np.min(offsets - normals @ point) - STATOR_BUNDLE_RADIUS - WIRE_GAP_MM)
                ports.append({"site": site["site"], "point_mm": point.tolist(), "outward": approach.tolist(),
                              "wire_motion_plane_slack_mm": residual})
    return ports


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in (*ARGUMENTS, "r27-report"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    robot, r3, r7 = input_reports(args.urdf, args.r3_report, args.r7_report, args.motor_step, args.pitch_step)
    members: list[Part] = []
    parts, _ = make_inventory(args, robot, r3, r7, chassis_members_out=members)
    state = forward(robot, np.zeros(len(robot.active)))
    normals, offsets, witnesses = motion_planes(robot, state, parts)
    r13 = json.loads((args.r13_dir / "r13_slip_ring_mount.json").read_bytes())
    pockets = json.loads(args.r27_report.read_bytes())
    outlets = leads(robot, state, r13)
    tips = np.asarray([outlet["tip_mm"] for outlet in outlets])
    fixed = []
    args.output.mkdir(parents=True, exist_ok=True)
    for part in members + [p for p in parts if p.leg and not part_joint_indices(robot, p)]:
        pose = frame_at(state, part.frame)
        box = posed_box(part, pose)
        row = {"leg": part.leg, "part": part.name, "center_mm": box.center.tolist(), "axes": box.axes.tolist(), "half_mm": box.half.tolist()}
        # Preserve exact solids at the outlets and for the offset motor bodies that constrain the turns.
        near_tips = (np.abs((tips - box.center) @ box.axes) <= box.half + STATOR_BUNDLE_RADIUS + WIRE_GAP_MM + .15).all(axis=-1)
        if part.name == "yaw_motor" or np.any(near_tips):
            local = Path("outlet_obstacles") / f"{len(fixed):03d}_{part.name}.step"
            path = args.output / local
            path.parent.mkdir(parents=True, exist_ok=True)
            write_step(path, [posed_solid(part, pose)])
            row["exact_step"] = local.as_posix()
        fixed.append(row)
    report = {"cad_inventory_size": len(parts), "normals": normals.tolist(), "motion_offsets_mm": offsets.tolist(),
              "motion_limit_parts": witnesses, "outlets": outlets,
              "radial_profiles": radial_profiles(robot, state, parts),
              "available_approach_ports": pocket_ports(pockets, normals, offsets), "fixed_boxes": fixed,
              "wire_radius_mm": STATOR_BUNDLE_RADIUS, "required_wire_gap_mm": WIRE_GAP_MM}
    (args.output / "r28_stator_corridor.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
