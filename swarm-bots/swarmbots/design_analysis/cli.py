from __future__ import annotations

import argparse
import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from dataclasses import asdict
from importlib.metadata import version
from pathlib import Path

from .audit import inspect
from .collision import PENETRATION_TOLERANCE_M
from .docking import DockingSearch, DockTolerance
from .kinematics import RootPose
from .model import DEFAULT_CONFIG, RobotModel, parameterize, read_config
from .reporting import collision_report, workspace_report, write_json


def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="CPU analysis of the tetrahedral concept geometry")
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("inspect", "generate", "workspace", "collision", "dock"):
        command = commands.add_parser(name)
        source = command.add_mutually_exclusive_group()
        source.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
        source.add_argument("--urdf", type=Path)
        command.add_argument("--output", type=Path, required=True, help="Directory for the run artifacts")
        if name in {"workspace", "collision"}:
            command.add_argument("--seed", type=int, default=42)
            command.add_argument("--no-plots", action="store_true")
        if name == "workspace":
            command.add_argument("--grid", type=int, default=33)
        if name == "collision":
            command.add_argument("--samples", type=int, default=2048)
        if name == "dock":
            command.add_argument("--poses", type=Path, required=True)
            command.add_argument("--ports", type=int, nargs=2, default=(1, 1))
            command.add_argument("--grid", type=int, default=7)
            command.add_argument("--refine-rounds", type=int, default=6)
            command.add_argument("--distance-m", type=float)
            command.add_argument("--normal-deg", type=float)
            command.add_argument("--twist-count", type=int)
            command.add_argument("--twist-deg", type=float)
    return parser


def run(args: argparse.Namespace) -> dict:
    if args.urdf is None:
        path, overrides, assumptions, connector = read_config(args.config)
        source = path.read_bytes()
        robot, parameters = parameterize(
            source, overrides, baseline_motor_mass_kg=assumptions["baseline_motor_mass_kg"],
        )
    else:
        path = args.urdf.resolve()
        source = path.read_bytes()
        robot = RobotModel(source)
        overrides, assumptions, parameters, connector = {}, {}, {}, {}

    args.output.mkdir(parents=True, exist_ok=True)
    model_output = args.output / "robot.urdf"
    if model_output.resolve() == path:
        raise ValueError("Output robot.urdf would overwrite the input model")
    manifest = {
        "command": args.command, "source": str(path), "config": None if args.urdf else str(args.config),
        "template_sha256": hashlib.sha256(source).hexdigest(), "urdf_sha256": robot.sha256,
        "unit_system": "SI; docking tolerances and angles labeled deg are in degrees",
        "parameters": parameters, "parameter_overrides": overrides, "assumptions": assumptions,
        "versions": {name: version(name) for name in ("numpy", "mujoco")},
        "python": sys.version.split()[0], "penetration_tolerance_m": PENETRATION_TOLERANCE_M,
    }
    if args.command in {"inspect", "generate"}:
        summary = inspect(robot)
        write_json(args.output / "inspection.json", summary)
    elif args.command == "workspace":
        summary = workspace_report(robot, args.output, args.grid, args.seed, not args.no_plots)
    elif args.command == "collision":
        summary = collision_report(robot, args.output, args.samples, args.seed, not args.no_plots)
    else:
        def pick(value: int | float | None, key: str, default: int | float | None) -> int | float | None:
            return connector.get(key, default) if value is None else value

        tolerance = DockTolerance(
            pick(args.distance_m, "distance_threshold", 0.00206),
            pick(args.normal_deg, "normal_angle_tolerance_deg", 15.0),
            pick(args.twist_count, "twist_count", 8),
            pick(args.twist_deg, "twist_tolerance_deg", None),
        )
        cases = json.loads(args.poses.read_text(encoding="utf-8"))
        if not isinstance(cases, list) or not cases:
            raise ValueError("Docking requires a nonempty list of pose cases")
        search = DockingSearch(robot, tuple(args.ports), tolerance, args.grid, args.refine_rounds)
        results = []
        for case in cases:
            roots = tuple(RootPose(**case[key]) for key in ("a", "b"))
            results.append({"name": case.get("name"), **search.search(roots, case.get("angles_rad"))})
        found = sum(result["status"] == "candidate_found" for result in results)
        summary = {"cases": results, "candidates_found": found, "pose_set_reachability": found / len(cases)}
        manifest["docking"] = {"ports": args.ports, "tolerance": asdict(tolerance), "grid": args.grid,
                               "refine_rounds": args.refine_rounds, "pose_inputs": cases}

    if args.command in {"workspace", "collision"}:
        manifest["seed"] = args.seed
        if not args.no_plots:
            manifest["versions"]["matplotlib"] = version("matplotlib")
    model_output.write_bytes(robot.source)
    write_json(args.output / "summary.json", summary)
    write_json(args.output / "manifest.json", manifest)
    return summary


def main() -> None:
    parser = make_parser()
    args = parser.parse_args()
    try:
        summary = run(args)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, ET.ParseError) as exc:
        parser.exit(2, f"{parser.prog}: {exc}\n")
    print(args.output / "summary.json")
    if args.command in {"inspect", "generate"} and summary["diagnostics"]:
        parser.exit(1, "See inspection.json for model diagnostics\n")


if __name__ == "__main__":
    main()
