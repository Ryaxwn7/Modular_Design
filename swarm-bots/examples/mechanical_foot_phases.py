"""Find equal-progress full-stroke folding paths free of cross-leg distal contacts."""

from __future__ import annotations

import argparse
import json
from itertools import combinations, product
from pathlib import Path

import numpy as np

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_foot_datum import FOOT_NAME
from examples.mechanical_harness_clearance import corners
from examples.mechanical_integration import CONTACT_TOL_MM3, Part, frame_at, inventory_part, posed_box, posed_solid
from examples.mechanical_single_leg import shared_volume
from examples.mechanical_thin_yaw import Box, gap
from examples.mechanical_yaw_retention import archived_pitch_groups, gap_mm
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel

PHASES_DEG = np.arange(-180., 180., 15.)


def candidate_phases(model: RobotModel, groups: list[dict[str, Part]]) -> np.ndarray:
    """Rank four Yaw setpoints using a deterministic coarse paired sweep."""
    progress = np.linspace(0., 1., 13)
    pair_slots: dict[tuple[int, int], np.ndarray] = {}
    for i, j in combinations(range(4), 2):
        separate = np.full((len(PHASES_DEG), len(PHASES_DEG)), np.inf)
        for a_sign, b_sign in product((0, 1), repeat=2):
            states = []
            for leg, sign in ((i, a_sign), (j, b_sign)):
                joints = np.zeros((len(PHASES_DEG), len(progress), len(model.active)))
                joints[:, :, 2 * leg] = np.deg2rad(PHASES_DEG)[:, None]
                joints[:, :, 2 * leg + 1] = model.active[2 * leg + 1].limits[sign] * progress
                states.append(forward(model, joints))
            for name_a, name_b in product(groups[i], groups[j]):
                first, second = groups[i][name_a], groups[j][name_b]
                a = posed_box(first, frame_at(states[0], first.frame))
                b = posed_box(second, frame_at(states[1], second.frame))
                a = Box(a.name, a.center[:, None], a.axes[:, None], a.half)
                b = Box(b.name, b.center[None], b.axes[None], b.half)
                separate = np.minimum(separate, gap(a, b).min(axis=-1))
        pair_slots[i, j] = separate
    indices = np.indices((len(PHASES_DEG),) * 4).reshape(4, -1).T
    scores = np.minimum.reduce([matrix[indices[:, i], indices[:, j]] for (i, j), matrix in pair_slots.items()])
    phase_list = PHASES_DEG[indices]
    selected = np.lexsort((np.sum(abs(phase_list), axis=1), -scores))
    print(f"Best coarse box clearance {scores[selected[0]]:.3f} mm", flush=True)
    return phase_list[selected[:32]]


def motion_paths(model: RobotModel, yaw_degrees: np.ndarray) -> list[np.ndarray]:
    """Yaw indexing at neutral Pitch, then all sixteen signed synchronized strokes."""
    limits = np.asarray([joint.limits for joint in model.active[1::2]])
    yaw = np.deg2rad(yaw_degrees)
    first = np.zeros((2, len(model.active)))
    first[1, ::2] = yaw
    paths = [first]
    for signs in product((0, 1), repeat=4):
        path = np.zeros((2, len(model.active)))
        path[:, ::2] = yaw
        path[1, 1::2] = limits[np.arange(4), signs]
        paths.append(path)
    return paths


def verify_path(model: RobotModel, path: np.ndarray, parts: list[Part], cache: dict[tuple, float],
                margin_mm: float) -> dict:
    """Bound each inter-leg distance throughout an indexed motion segment."""
    state_start = forward(model, path[0])
    neutral_yaw_radius = {}
    neutral_pitch_radius = {}
    for part in parts:
        yaw, pitch = model.active[2 * part.leg - 2:2 * part.leg]
        surface_box = corners(part.box)
        radius = np.linalg.norm(np.cross(surface_box, pitch.axis), axis=1).max()
        neutral_pitch_radius[id(part)] = radius
        pose = frame_at(state_start, part.frame)
        yaw_pose = frame_at(state_start, yaw.name)
        # A Yaw-only segment holds Pitch fixed, so this radius stays constant.
        relative = (surface_box @ pose.rotation.T + (pose.position - yaw_pose.position) * 1000) @ yaw_pose.rotation
        neutral_yaw_radius[id(part)] = np.linalg.norm(np.cross(relative, yaw.axis), axis=1).max()
    chords = {}
    for part in parts:
        start = 2 * part.leg - 2
        dy, dp = abs(path[1, start:start + 2] - path[0, start:start + 2])
        if dy and dp:
            raise ValueError("Use a separate indexing stage and a separate folding stage")
        chords[id(part)] = (dy, dp)

    pairs = [(first, second) for first, second in combinations(parts, 2) if first.leg != second.leg]
    checked = 0
    minimum = np.inf
    reference = {}
    for first, second in pairs:
        joint_indices = [2 * leg - offset for leg in (first.leg, second.leg) for offset in (2, 1)]
        key = (id(first), id(second), *path[:, joint_indices].ravel())
        if key in cache:
            minimum = min(minimum, cache[key])
            continue
        pair_minimum = np.inf
        intervals = [(0., 1.)]
        while intervals:
            left, right = intervals.pop()
            midpoint = (left + right) / 2
            if midpoint not in reference:
                reference[midpoint] = forward(model, path[0] + midpoint * (path[1] - path[0]))
            state = reference[midpoint]
            motion = 0.
            for part in (first, second):
                dy, dp = chords[id(part)]
                motion += 2 * (np.sin(dy * (right - left) / 4) * neutral_yaw_radius[id(part)]
                               + np.sin(dp * (right - left) / 4) * neutral_pitch_radius[id(part)])
            a, b = (frame_at(state, part.frame) for part in (first, second))
            clearance = float(gap(posed_box(first, a), posed_box(second, b)))
            can_subdivide = right - left > 1 / (2**12)
            if clearance <= 0 or (clearance <= motion + margin_mm and not can_subdivide):
                first_solid, second_solid = posed_solid(first, a), posed_solid(second, b)
                checked += 1
                clearance = gap_mm(first_solid, second_solid)
                if shared_volume(first_solid, second_solid) > CONTACT_TOL_MM3:
                    return {"ok": False, "reason": "intersection", "motion_fraction": midpoint,
                            "pair": [first.leg, first.name, second.leg, second.name]}
            if clearance > motion + margin_mm + 1e-6:
                pair_minimum = min(pair_minimum, clearance - motion)
            elif can_subdivide:
                intervals.extend(((left, midpoint), (midpoint, right)))
            else:
                return {"ok": False, "reason": "unresolved clearance", "motion_fraction": midpoint,
                        "pair": [first.leg, first.name, second.leg, second.name]}
        cache[key] = pair_minimum
        minimum = min(minimum, pair_minimum)
    return {"ok": True, "pairs": len(pairs), "exact_distance_calls": checked, "gap_lower_bound_mm": float(minimum)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r10-dir", "r11-dir", "pitch-step", "foot-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--yaw-deg", nargs=4, type=float, help="Check an existing indexing phase instead of searching")
    parser.add_argument("--margin-mm", type=float, default=0.5)
    args = parser.parse_args()
    model = RobotModel(args.urdf.read_bytes())
    _, lower = archived_pitch_groups(args.pitch_step, args.r10_dir, args.r11_dir)
    shapes = {name: shape for name, shape in lower if name in {"pitch_fork", "lower_tube"}}
    shapes[FOOT_NAME] = read_servo(args.foot_step)[0]
    groups = [{name: inventory_part(name, index, joint.child, shape) for name, shape in shapes.items()}
              for index, joint in enumerate(model.active[1::2], 1)]
    phases = candidate_phases(model, groups) if args.yaw_deg is None else np.asarray([args.yaw_deg])
    parts = [part for group in groups for part in group.values()]
    trials = []
    cache = {}
    for candidate in phases:
        checks = []
        for index, path in enumerate(motion_paths(model, candidate)):
            checked = verify_path(model, path, parts, cache, args.margin_mm)
            checks.append({"index": index, **checked})
            if not checked["ok"]:
                break
        trials.append({"yaw_deg": candidate.tolist(), "segments": checks})
        print(f"Yaw {candidate.tolist()}, covered {len(checks)} stages, last result {checks[-1]}", flush=True)
        if checks[-1]["ok"]:
            break
    args.output.parent.mkdir(parents=True, exist_ok=True)
    report = {"trials": trials, "scope": list(shapes), "requested_margin_mm": args.margin_mm}
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
