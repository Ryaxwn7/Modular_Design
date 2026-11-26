"""Verify cross-leg and chassis clearance along the R18 indexed fold paths."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from dataclasses import asdict, dataclass
from itertools import combinations
from pathlib import Path

import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.TopoDS import TopoDS_Shape

from examples.mechanical_cad_screen import projected_gap, yaw_rotation
from examples.mechanical_foot_datum import make_inventory
from examples.mechanical_foot_phases import motion_paths
from examples.mechanical_harness_clearance import corners
from examples.mechanical_integration import CONTACT_TOL_MM3, Part, frame_at, inventory_part, posed_box, posed_solid
from examples.mechanical_packaging import input_reports
from examples.mechanical_single_leg import block, placed, shared_volume, volume
from examples.mechanical_yaw_retention import axial, gap_mm
from swarmbots.design_analysis.kinematics import Poses, forward
from swarmbots.design_analysis.model import RobotModel

DEFAULT_YAW_DEG = (-45., 135., -75., 165.)


@dataclass(frozen=True)
class PoseAllowance:
    yaw_error_deg: float = 0.
    pitch_error_deg: float = 0.
    part_error_mm: float = 0.

    def __post_init__(self) -> None:
        values = tuple(asdict(self).values())
        if not np.isfinite(values).all() or min(values) < 0.:
            raise ValueError("Pose and part allowances must be finite and nonnegative")


def rotation_displacement(radius_mm: np.ndarray | float, angle_rad: np.ndarray | float) -> np.ndarray:
    """Bound a point displacement for any signed rotation up to angle_rad."""
    return 2 * np.asarray(radius_mm) * np.sin(np.minimum(np.asarray(angle_rad) / 2, np.pi / 2))


def moving_joint(model: RobotModel, part: Part, yaw_stage: bool) -> int:
    """Return the joint whose angle can change this solid's pose in the stage."""
    if part.leg == 0:
        return -1
    first = 2 * (part.leg - 1)
    yaw, pitch = model.active[first:first + 2]
    if yaw_stage:
        return first if part.frame in (yaw.child, pitch.name, pitch.child) else -1
    return first + 1 if part.frame == pitch.child else -1


def part_joint_indices(model: RobotModel, part: Part) -> tuple[int, ...]:
    yaw = moving_joint(model, part, True)
    return () if yaw < 0 else (yaw, yaw + 1) if moving_joint(model, part, False) >= 0 else (yaw,)


def split_spindles(parts: list[Part]) -> list[Part]:
    """Keep the flange from inflating the bounding box at the opposite end of the shaft."""
    result = []
    for part in parts:
        if part.name != "flanged_spindle":
            result.append(part)
            continue
        start = part.box.center[2] - part.box.half[2]
        end = part.box.center[2] + part.box.half[2]
        boundaries = np.linspace(start, end, int(np.ceil((end - start) / 2.0)) + 1)
        parts_volume = 0.0
        for number, (lo, hi) in enumerate(zip(boundaries[:-1], boundaries[1:], strict=True)):
            center = part.box.center.copy()
            center[2] = (lo + hi) / 2
            half = part.box.half.copy()
            half[2] = (hi - lo) / 2
            common = BRepAlgoAPI_Common(part.shape, block(center, half))
            if not common.IsDone():
                raise RuntimeError("Unable to section the spindle for the clearance audit")
            piece = common.Shape()
            piece_volume = volume(piece)
            if piece_volume > 0.:
                result.append(inventory_part(f"{part.name}_{number}", part.leg, part.frame, piece))
                parts_volume += piece_volume
        if abs(parts_volume - volume(part.shape)) > 1e-4:
            raise RuntimeError("The spindle sections do not conserve the original solid volume")
    return result


def full_roll_cover(part: Part) -> TopoDS_Shape:
    """Enclose a Yaw-frame solid in a cylinder independent of its clocking."""
    maximum = 0.
    direction_step = np.pi / 12
    for angle in np.arange(12) * direction_step:
        shape = placed(part.shape, yaw_rotation(angle), np.zeros(3))
        bounds = Bnd_Box()
        BRepBndLib.AddOptimal_s(shape, bounds, False, False)
        low, _, _, high, _, _ = bounds.Get()
        maximum = max(maximum, abs(low), abs(high))
    radius = maximum / np.cos(direction_step / 2) + 1e-6
    center_z, half_z = part.box.center[2], part.box.half[2]
    return axial(radius, center_z - half_z, center_z + half_z)


class AssemblySweep:
    """Use pose-independent box metrics and cache each two-part motion."""

    def __init__(self, model: RobotModel, parts: list[Part], margin_mm: float,
                 chassis_members: list[Part] | None = None, allowance: PoseAllowance = PoseAllowance()) -> None:
        self.model = model
        self.parts = parts
        self.margin = margin_mm
        self.allowance = allowance
        self.half = np.stack([part.box.half for part in parts])
        self.pairs = np.array([(i, j) for i, j in combinations(range(len(parts)), 2) if parts[i].leg != parts[j].leg])
        self.dependencies = [part_joint_indices(model, part) for part in parts]
        self.certified: dict[tuple, float] = {}
        self.roll_cover_cache: dict[int, TopoDS_Shape] = {}
        self.roll_gaps: dict[tuple, float] = {}
        home = forward(model, np.zeros(len(model.active)))
        self.chassis_boxes = [posed_box(part, frame_at(home, part.frame)) for part in (chassis_members or [])]
        self.chassis_id = next((i for i, part in enumerate(parts) if part.leg == 0 and part.name == "chassis"), -1)
        if self.chassis_boxes:
            self.chassis_centers = np.stack([box.center for box in self.chassis_boxes])
            self.chassis_axes = np.stack([box.axes for box in self.chassis_boxes])
            self.chassis_half = np.stack([box.half for box in self.chassis_boxes])

    def full_roll_gap(self, rotor_id: int, fixed_id: int, rotor_pose: Poses, fixed_pose: Poses,
                      fixed_solid: TopoDS_Shape) -> float:
        key = (rotor_id, fixed_id, *rotor_pose.position, *rotor_pose.rotation[:, 2],
               *fixed_pose.position, *fixed_pose.rotation.ravel())
        if key not in self.roll_gaps:
            if rotor_id not in self.roll_cover_cache:
                self.roll_cover_cache[rotor_id] = full_roll_cover(self.parts[rotor_id])
            cylinder = placed(self.roll_cover_cache[rotor_id], rotor_pose.rotation, rotor_pose.position * 1000)
            if shared_volume(cylinder, fixed_solid) > CONTACT_TOL_MM3:
                distance = 0.
            else:
                distance = gap_mm(cylinder, fixed_solid)
            self.roll_gaps[key] = distance
        return self.roll_gaps[key]

    def setup(self, path: np.ndarray, yaw_stage: bool) -> tuple[np.ndarray, np.ndarray]:
        initial = forward(self.model, path[0])
        delta = path[1] - path[0]
        indices = np.array([moving_joint(self.model, part, yaw_stage) for part in self.parts])
        travel = np.where(indices >= 0, abs(delta[indices]), 0.)
        radius = np.zeros(len(self.parts))
        for index in np.flatnonzero(travel):
            part = self.parts[index]
            joint = self.model.active[indices[index]]
            pivot = frame_at(initial, joint.name)
            pose = frame_at(initial, part.frame)
            relative = corners(part.box) @ pose.rotation.T + (pose.position - pivot.position) * 1000
            axis = pivot.rotation @ joint.axis
            radius[index] = np.linalg.norm(np.cross(relative, axis), axis=1).max()
        return travel, radius

    def tracking_displacements(self, path: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Bound independent output-angle errors around every nominal point in the stage."""
        yaw_error = np.zeros(len(self.parts))
        pitch_error = np.zeros(len(self.parts))
        if not (self.allowance.yaw_error_deg or self.allowance.pitch_error_deg):
            return yaw_error, pitch_error
        at_start = forward(self.model, path[0])
        for i, (part, dependencies) in enumerate(zip(self.parts, self.dependencies, strict=True)):
            if not dependencies:
                continue
            yaw = self.model.active[dependencies[0]]
            origin = frame_at(at_start, yaw.name)
            axis = origin.rotation @ yaw.axis
            frame = frame_at(at_start, part.frame)
            points = corners(part.box) @ frame.rotation.T
            yaw_radius = np.linalg.norm(np.cross(points + (frame.position - origin.position) * 1000, axis), axis=1).max()
            if len(dependencies) == 2:
                pitch = self.model.active[dependencies[1]]
                pivot = frame_at(at_start, pitch.name)
                from_pitch = points + (frame.position - pivot.position) * 1000
                pitch_axis = pivot.rotation @ pitch.axis
                pitch_radius = np.linalg.norm(np.cross(from_pitch, pitch_axis), axis=1).max()
                if path[0, dependencies[1]] != path[1, dependencies[1]]:
                    # Pitch preserves distance to its center, which bounds the Yaw radius throughout this stroke.
                    offset = np.linalg.norm(np.cross((pivot.position - origin.position) * 1000, axis))
                    yaw_radius = offset + np.linalg.norm(from_pitch, axis=1).max()
                pitch_error[i] = rotation_displacement(pitch_radius, np.deg2rad(self.allowance.pitch_error_deg))
            yaw_error[i] = rotation_displacement(yaw_radius, np.deg2rad(self.allowance.yaw_error_deg))
        return yaw_error, pitch_error

    def check(self, path: np.ndarray, yaw_stage: bool, *, max_witnesses: int = 4) -> dict:
        travel, radius = self.setup(path, yaw_stage)
        hold_yaw_error, hold_pitch_error = self.tracking_displacements(path)
        tracking = hold_yaw_error + hold_pitch_error
        moving = (travel > 0) | (tracking > 0)
        displaced = tracking + self.allowance.part_error_mm
        yaw_rotor = np.array([part.leg > 0 and part.frame == self.model.active[2 * (part.leg - 1)].child
                              for part in self.parts])
        first, second = self.pairs.T
        active = np.flatnonzero(moving[first] | moving[second])
        keys = [(i, *path[:, self.dependencies[first[i]] + self.dependencies[second[i]]].ravel()) for i in active]
        pending = np.array([i for i, key in zip(active, keys, strict=True) if key not in self.certified], dtype=int)
        minimum = np.full(len(first), np.inf)
        motion_pairs = len(active)
        reused = motion_pairs - len(pending)
        exact_checks = 0
        witnesses: list[dict] = []
        stopped: set[int] = set()
        intervals = [(0., 1., pending)]
        while intervals and len(witnesses) < max_witnesses:
            lo, hi, pairs = intervals.pop()
            if not len(pairs):
                continue
            if stopped:
                pairs = pairs[~np.isin(pairs, list(stopped))]
            if not len(pairs):
                continue
            fraction = (lo + hi) / 2
            angles = path[0] + fraction * (path[1] - path[0])
            state = forward(self.model, angles)
            boxes = [posed_box(part, frame_at(state, part.frame)) for part in self.parts]
            centers = np.stack([box.center for box in boxes])
            axes = np.stack([box.axes for box in boxes])
            aabb_half = (abs(axes) @ self.half[:, :, None])[:, :, 0]
            a, b = first[pairs], second[pairs]
            maximum_motion = rotation_displacement(radius, travel * (hi - lo) / 2)
            error = displaced[a] + displaced[b]
            motion = maximum_motion[a] + maximum_motion[b] + error
            gaps = (abs(centers[a] - centers[b]) - aabb_half[a] - aabb_half[b]).max(axis=1)
            near = gaps <= motion + self.margin + 1e-6
            if near.any():
                aa, bb = a[near], b[near]
                gaps[near] = projected_gap(centers[aa], axes[aa], self.half[aa], centers[bb], axes[bb], self.half[bb])
            if self.chassis_boxes:
                enclosed = ((a == self.chassis_id) | (b == self.chassis_id)) & (gaps <= motion + self.margin + 1e-6)
                other = np.where(a[enclosed] == self.chassis_id, b[enclosed], a[enclosed])
                if len(other):
                    # The uncut R7 construction members contain the fused, bore-cut chassis.
                    bounds = projected_gap(centers[other, None], axes[other, None], self.half[other, None],
                                           self.chassis_centers, self.chassis_axes, self.chassis_half)
                    gaps[enclosed] = np.maximum(gaps[enclosed], bounds.min(axis=-1))
            tiny_interval = hi - lo <= 2.0**-11
            cad = (gaps <= 1e-6) | ((gaps <= motion + self.margin + 1e-6) & tiny_interval)
            solids = {}
            for row in np.flatnonzero(cad):
                pair = int(pairs[row])
                pa, pb = (self.parts[k] for k in (a[row], b[row]))
                for k in (a[row], b[row]):
                    if k not in solids:
                        part = self.parts[k]
                        solids[k] = posed_solid(part, frame_at(state, part.frame))
                resolved_by_cover = False
                for rotor_id, fixed_id in ((a[row], b[row]), (b[row], a[row])):
                    if not (yaw_rotor[rotor_id] and moving[rotor_id] and travel[fixed_id] == 0.):
                        continue
                    rotor_pose = frame_at(state, self.parts[rotor_id].frame)
                    fixed_pose = frame_at(state, self.parts[fixed_id].frame)
                    bound = self.full_roll_gap(rotor_id, fixed_id, rotor_pose, fixed_pose, solids[fixed_id])
                    cover_allowance = motion[row] - maximum_motion[rotor_id] - hold_yaw_error[rotor_id]
                    if bound > cover_allowance + self.margin + 1e-6:
                        gaps[row], motion[row] = bound, cover_allowance
                        resolved_by_cover = True
                        break
                if resolved_by_cover:
                    continue
                sa, sb = (solids[k] for k in (a[row], b[row]))
                common = shared_volume(sa, sb)
                exact_checks += 1
                if exact_checks % 250 == 0:
                    print(f"  {exact_checks} exact checks, {len(witnesses)} clearance witnesses", flush=True)
                label = [[pa.leg, pa.name, pa.frame], [pb.leg, pb.name, pb.frame]]
                if common > CONTACT_TOL_MM3:
                    stopped.add(pair)
                    witnesses.append({"reason": "interference", "parts": label, "interval": [lo, hi],
                                      "fraction": fraction, "angles_deg": np.rad2deg(angles).tolist(),
                                      "intersection_mm3": float(common)})
                else:
                    gaps[row] = gap_mm(sa, sb)
                    too_close_for_allowance = error[row] > 0. and gaps[row] <= error[row] + self.margin + 1e-6
                    if too_close_for_allowance or (tiny_interval and gaps[row] <= motion[row] + self.margin + 1e-6):
                        stopped.add(pair)
                        witnesses.append({"reason": "clearance not proven", "parts": label, "interval": [lo, hi],
                                          "fraction": fraction, "angles_deg": np.rad2deg(angles).tolist(),
                                          "gap_mm": float(gaps[row]), "motion_allowance_mm": float(motion[row]),
                                          "pose_and_part_allowance_mm": float(error[row])})
                if len(witnesses) >= max_witnesses:
                    break
            lower = gaps - motion
            clear = lower > self.margin + 1e-6
            minimum[pairs[clear]] = np.minimum(minimum[pairs[clear]], lower[clear])
            if not tiny_interval:
                unresolved = pairs[~clear]
                if len(unresolved):
                    intervals.extend(((lo, fraction, unresolved), (fraction, hi, unresolved)))
        result = {"motion_pairs": motion_pairs, "reused_pairs": reused, "exact_boolean_calls": exact_checks,
                  "full_turn_enclosures_evaluated": len(self.roll_gaps), "witnesses": witnesses, "verified": not witnesses,
                  "maximum_yaw_displacement_mm": float(hold_yaw_error.max()),
                  "maximum_pitch_displacement_mm": float(hold_pitch_error.max())}
        if not witnesses and len(active):
            finite = minimum[active]
            for key, distance in zip(keys, finite, strict=True):
                if np.isfinite(distance):
                    self.certified[key] = float(distance)
            result["clearance_lower_bound_mm"] = min(self.certified[key] for key in keys)
        return result


def write_acceptance_sheet(path: Path, report: dict) -> None:
    """Export both directions of a complete, certified tolerance profile."""
    stages = report["stages"]
    if sorted(stage["stage"] for stage in stages) != list(range(17)) or not all(stage["verified"] for stage in stages):
        raise ValueError("The recording sheet requires all seventeen stages to pass")
    profile = report["allowance"]
    fieldnames = [
        "stage", "direction", "start_interleaved_yaw_pitch_deg", "end_interleaved_yaw_pitch_deg",
        "yaw_error_limit_deg", "pitch_error_limit_deg", "part_error_limit_mm", "certified_gap_mm",
        *(f"leg_{leg}_{axis}_verified_error_deg" for leg in range(1, 5) for axis in ("yaw", "pitch")),
        "max_verified_part_error_mm", "min_observed_gap_mm", "angle_reference", "max_sample_interval_ms",
        "test_load_and_contact_state", "log_reference", "notes",
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        for stage in sorted(stages, key=lambda row: row["stage"]):
            for direction, start, end in (
                ("forward", stage["from_deg"], stage["to_deg"]), ("return", stage["to_deg"], stage["from_deg"]),
            ):
                writer.writerow({
                    "stage": stage["stage"], "direction": direction,
                    "start_interleaved_yaw_pitch_deg": json.dumps(start),
                    "end_interleaved_yaw_pitch_deg": json.dumps(end),
                    "yaw_error_limit_deg": profile["yaw_error_deg"], "pitch_error_limit_deg": profile["pitch_error_deg"],
                    "part_error_limit_mm": profile["part_error_mm"],
                    "certified_gap_mm": stage["clearance_lower_bound_mm"],
                })


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "r7-report", "r10-dir", "r11-dir", "r12-dir", "r13-dir", "r15-dir", "r17-dir",
                 "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--yaw-deg", nargs=4, type=float, default=DEFAULT_YAW_DEG)
    parser.add_argument("--margin-mm", type=float, default=0.1)
    parser.add_argument("--yaw-error-deg", type=float, default=0.)
    parser.add_argument("--pitch-error-deg", type=float, default=0.)
    parser.add_argument("--part-error-mm", type=float, default=0.)
    parser.add_argument("--acceptance-csv", type=Path)
    parser.add_argument("--all-stages", action="store_true", help="Record clearance witnesses for all sixteen Pitch strokes")
    parser.add_argument("--stages", nargs="+", type=int, choices=range(17))
    args = parser.parse_args()
    allowance = PoseAllowance(args.yaw_error_deg, args.pitch_error_deg, args.part_error_mm)
    model, r3, r7 = input_reports(args.urdf, args.r3_report, args.r7_report, args.motor_step, args.pitch_step)
    chassis_members: list[Part] = []
    parts, _ = make_inventory(args, model, r3, r7, chassis_members_out=chassis_members)
    analyses = {}
    stages = []
    args.output.parent.mkdir(parents=True, exist_ok=True)
    paths = motion_paths(model, np.asarray(args.yaw_deg))
    report = {"yaw_deg": args.yaw_deg, "margin_mm": args.margin_mm, "allowance": asdict(allowance), "part_count": len(parts),
              "urdf_sha256": hashlib.sha256(args.urdf.read_bytes()).hexdigest(), "stages": stages}
    for index in args.stages or range(len(paths)):
        path = paths[index]
        print(f"Checking stage {index}", flush=True)
        yaw_stage = index == 0
        if yaw_stage not in analyses:
            sweep_parts = split_spindles(parts) if yaw_stage or allowance.yaw_error_deg else parts
            analyses[yaw_stage] = AssemblySweep(model, sweep_parts, args.margin_mm, chassis_members, allowance)
        analysis = analyses[yaw_stage]
        result = analysis.check(path, yaw_stage=yaw_stage)
        stages.append({"stage": index, "from_deg": np.rad2deg(path[0]).tolist(),
                       "to_deg": np.rad2deg(path[1]).tolist(), "analysis_part_count": len(analysis.parts), **result})
        print(f"Stage {index}: {result}", flush=True)
        args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        if not result["verified"] and not args.all_stages:
            break
    if args.acceptance_csv is not None:
        write_acceptance_sheet(args.acceptance_csv, report)


if __name__ == "__main__":
    main()
