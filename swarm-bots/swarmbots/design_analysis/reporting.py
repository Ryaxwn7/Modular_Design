from __future__ import annotations

import csv
import json
from collections.abc import Iterable
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .collision import FOLDED_POSE_DEG, PENETRATION_TOLERANCE_M, CollisionModel
from .kinematics import forward, sample_angles
from .model import RobotModel


def write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")


def write_csv(path: Path, header: list[str], rows: Iterable[Iterable[object]]) -> None:
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(header)
        writer.writerows(rows)


def _pyplot() -> object:
    try:
        import matplotlib
    except ImportError as exc:
        raise ValueError("Install the plot extra for PNGs, or pass --no-plots") from exc
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    return plt


def workspace_report(robot: RobotModel, output: Path, grid: int, seed: int, plots: bool) -> dict:
    if grid < 3:
        raise ValueError("Expected at least three samples per workspace axis")
    _, bounds = sample_angles(robot, 1, seed)
    collision = CollisionModel(robot)
    reference = np.clip(np.zeros(8), *bounds.T)
    raw = []
    metrics = []
    for leg in range(4):
        yaw = np.linspace(*bounds[2 * leg], grid, endpoint=False)
        pitch = np.linspace(*bounds[2 * leg + 1], grid)
        pairs = np.stack(np.meshgrid(yaw, pitch, indexing="ij"), axis=-1).reshape(-1, 2)
        angles = np.broadcast_to(reference, (len(pairs), 8)).copy()
        angles[:, 2 * leg:2 * leg + 2] = pairs
        result = forward(robot, angles)
        positions = result.connectors.position[:, leg]
        rotations = result.connectors.rotation[:, leg]
        singular_values = np.linalg.svd(result.linear_jacobian[:, leg], compute_uv=False)
        clearance = [
            min(pair.distance_m for pair in collision.distances(sample) if not pair.adjacent)
            for sample in angles
        ]
        free = np.asarray(clearance) >= -PENETRATION_TOLERANCE_M
        raw.append((positions, free))
        metrics.append({
            "leg": leg + 1, "samples": len(angles), "collision_free": int(free.sum()),
            "position_rank_below_two": int(np.count_nonzero(singular_values[:, 1] <= 1e-9)),
            "min_radius_m": float(np.linalg.norm(positions, axis=1).min()),
            "max_radius_m": float(np.linalg.norm(positions, axis=1).max()),
        })
        write_csv(output / f"workspace_leg_{leg + 1}.csv",
                  ["yaw_rad", "pitch_rad", "x_m", "y_m", "z_m",
                   *[f"r{row}{column}" for row in range(3) for column in range(3)],
                   "sigma1_m", "sigma2_m", "clearance_m", "collision_free"],
                  ((*q, *pos, *rot.ravel(), *sigma, distance, int(valid))
                   for q, pos, rot, sigma, distance, valid in
                   zip(pairs, positions, rotations, singular_values, clearance, free, strict=True)))
    write_csv(output / "workspace_metrics.csv", list(metrics[0]), (entry.values() for entry in metrics))
    if plots:
        plt = _pyplot()
        axis_names = ("X", "Y", "Z")
        for name, dims in (("3d", (0, 1, 2)), ("xy", (0, 1)), ("xz", (0, 2))):
            fig = plt.figure(figsize=(7, 6))
            axis = fig.add_subplot(projection="3d" if len(dims) == 3 else None)
            labeled_collision = False
            for leg, (points, free) in enumerate(raw, 1):
                axis.scatter(*points[free][:, dims].T, s=6, alpha=0.6, label=f"Leg {leg}")
                if (~free).any():
                    axis.scatter(*points[~free][:, dims].T, s=9, marker="x", color="black", alpha=0.5,
                                 label=None if labeled_collision else "Interference")
                    labeled_collision = True
            for setter, dim in zip((axis.set_xlabel, axis.set_ylabel,
                                    getattr(axis, "set_zlabel", None)), dims):
                setter(axis_names[dim] + " [m]")
            axis.set_title("Connector workspace, other legs at reference angles")
            axis.set_aspect("equal")
            axis.legend(loc="upper left", bbox_to_anchor=(1.12, 1))
            fig.savefig(output / f"workspace_{name}.png", dpi=150, bbox_inches="tight")
            plt.close(fig)
    return {"grid_per_axis": grid, "bounds_rad": bounds.tolist(),
            "reference_angles_rad": reference.tolist(), "legs": metrics}


def collision_report(robot: RobotModel, output: Path, count: int, seed: int, plots: bool) -> dict:
    collision = CollisionModel(robot)
    random, bounds = sample_angles(robot, count, seed)
    zero = np.clip(np.zeros(8), *bounds.T)
    endpoints = np.broadcast_to(zero, (8, 8)).copy()
    for leg in range(4):
        endpoints[2 * leg:2 * leg + 2, 2 * leg + 1] = bounds[2 * leg + 1]
    corners = np.stack(np.meshgrid(*bounds[1::2], indexing="ij"), axis=-1).reshape(-1, 4)
    simultaneous = np.broadcast_to(zero, (len(corners), 8)).copy()
    simultaneous[:, 1::2] = corners
    groups = {"reference": zero[None], "single_pitch_endpoints": endpoints,
              "simultaneous_pitch_endpoints": simultaneous, "random": random}
    folded = np.deg2rad(FOLDED_POSE_DEG)
    if np.all((folded >= bounds[:, 0]) & (folded <= bounds[:, 1])):
        groups["historical_fold"] = folded[None]
    details = []
    summary = {}
    worst = {}
    pair_counts = {}
    for group, angles in groups.items():
        positions = forward(robot, angles).connectors.position
        blocked = 0
        for index, (sample, docks) in enumerate(zip(angles, positions, strict=True)):
            distances = collision.distances(sample)
            closest = min((pair for pair in distances if not pair.adjacent), key=lambda pair: pair.distance_m)
            blocked += closest.penetrating
            details.append([group, index, *sample, *docks.ravel(), *closest.bodies,
                            closest.distance_m, int(closest.penetrating)])
            for pair in distances:
                if pair.penetrating:
                    pair_counts[pair.geoms] = pair_counts.get(pair.geoms, 0) + 1
                    if pair.geoms not in worst or pair.distance_m < worst[pair.geoms]["distance_m"]:
                        worst[pair.geoms] = {
                            **asdict(pair), "group": group, "index": index,
                            "angles_rad": sample.tolist(), "connector_positions_m": docks.tolist(),
                        }
        summary[group] = {"samples": len(angles), "colliding": blocked,
                          "collision_free_ratio": (len(angles) - blocked) / len(angles)}
    write_csv(output / "collision_statistics.csv",
              ["group", "sample", *[joint.name + "_rad" for joint in robot.active],
               *[f"dock{leg}_{axis}_m" for leg in range(1, 5) for axis in ("x", "y", "z")],
               "body_a", "body_b", "clearance_m", "penetrating"], details)
    write_csv(output / "collision_pairs.csv",
              ["body_a", "body_b", "geom_a", "geom_b", "assembly_interface", "penetrations", "worst_distance_m"],
              ((*entry["bodies"], *key, int(entry["adjacent"]), pair_counts[key], entry["distance_m"])
               for key, entry in sorted(worst.items())))
    write_json(output / "representative_collisions" / "worst_by_pair.json",
               [worst[key] for key in sorted(worst)])
    if plots:
        plt = _pyplot()
        fig, axes = plt.subplots(2, 2, figsize=(9, 7), layout="constrained")
        clearances = np.asarray([row[-2] for row in details if row[0] == "random"])
        bound = max(1e-3, float(np.max(np.abs(clearances))) * 1000)
        for leg, axis in enumerate(axes.flat):
            yaw, pitch = np.rad2deg(random[:, 2 * leg:2 * leg + 2]).T
            scatter = axis.scatter(yaw, pitch, c=clearances * 1000, s=9, cmap="coolwarm_r", vmin=-bound, vmax=bound)
            axis.set(xlabel="Yaw [deg]", ylabel="Pitch [deg]", title=f"Leg {leg + 1}")
        fig.colorbar(scatter, ax=axes, label="Minimum non-adjacent clearance [mm]")
        fig.savefig(output / "collision_heatmap.png", dpi=150)
        plt.close(fig)
    return {"bounds_rad": bounds.tolist(), "groups": summary,
            "worst_pairs": list(worst.values())}
