"""Route a common stationary chassis between the existing four-leg drive interfaces."""

from __future__ import annotations

import argparse
import hashlib
import json
from collections import deque
from dataclasses import dataclass, replace
from itertools import product
from pathlib import Path

import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepPrimAPI import BRepPrimAPI_MakeSphere
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_Pnt

from examples.mechanical_cad_screen import yaw_rotation
from examples.mechanical_integration import (
    CONTACT_TOL_MM3,
    NYLON,
    Part,
    build_parts,
    fixed_mount_sweep,
    frame_at,
    inventory_part,
    mass_ledger,
    posed_box,
    posed_solid,
    require_one_solid,
)
from examples.mechanical_single_leg import annulus, cylinder, shared_volume, write_step
from examples.mechanical_thin_yaw import Box, gap
from examples.mechanical_yaw_carrier import BRIDGES, cassette, combine, shape_metrics
from examples.mechanical_yaw_driveline import Trial, drivetrain, placed_boxes
from swarmbots.design_analysis.kinematics import ForwardResult, Poses, forward
from swarmbots.design_analysis.model import RobotModel

CORE_RADIUS_MM = 7.5
CORE_BORE_MM = 3.25
CORE_HEIGHT_MM = 4.0
CORE_CENTER_Z_MM = 4.0
STRUT_RADIUS_MM = 1.65
ROUTE_CLEARANCE_MM = 0.30
START_RECESS_MM = 3.5
PAD_RADIUS_MM = 2.2
PAD_BORE_MM = 1.1
SLIP_RING_FACE_MM = -10.35
SLIP_RING_OD_MM = 6.0
SLIP_RING_LENGTH_MM = 11.9
GRID_RADIUS_MM = 36
MOTOR_TAB_CENTERS = {(1, 2): (-12.0, 0.5), (3, 1): (-6.5, -7.0), (4, 1): (-6.5, -7.0)}
CRADLE_ALTERNATE_RADIUS_MM = {(2, 2): 10.5}


@dataclass(frozen=True)
class MountPad:
    leg: int
    interface: str
    face_mm: np.ndarray
    outward: np.ndarray
    recess: float = START_RECESS_MM
    modified_interface: bool = False

    @property
    def route_start(self) -> np.ndarray:
        return self.face_mm - self.recess * self.outward


def mount_pads(robot: RobotModel, neutral: ForwardResult, r3: dict) -> list[MountPad]:
    selected = r3["candidate_combined"]
    trial = Trial(*(selected[key] for key in ("teeth", "module", "plane_mm", "mesh")))
    reference = Poses(np.zeros(3), np.eye(3))
    pads = []
    for leg, (yaw, bridges, mount) in enumerate(zip(
        robot.active[::2], BRIDGES, r3["combined_detail"]["mounts"], strict=True,
    ), 1):
        pivot = neutral.joints[yaw.name]
        yaw_normal = pivot.rotation[:, 2]
        for number, (azimuth, radius) in enumerate(bridges, 1):
            modified = (leg, number) in CRADLE_ALTERNATE_RADIUS_MM
            radius = CRADLE_ALTERNATE_RADIUS_MM.get((leg, number), radius)
            point = yaw_rotation(np.deg2rad(azimuth)) @ [radius, 0, trial.plane_mm - 7.25]
            pads.append(MountPad(leg, f"cradle_{number}", pivot.position * 1000 + pivot.rotation @ point, yaw_normal,
                                 modified_interface=modified))
        shaft = placed_boxes(drivetrain(trial, mount["side"]), reference, mount["azimuth_deg"])[1]
        for number, lateral in enumerate((-4.25, 4.25), 1):
            modified = (leg, number) in MOTOR_TAB_CENTERS
            axial, lateral = MOTOR_TAB_CENTERS.get((leg, number), (-9.2, lateral))
            point = shaft.center + axial * shaft.axes[:, 1] - lateral * shaft.axes[:, 0]
            point[2] = trial.plane_mm - 6
            pads.append(MountPad(leg, f"motor_face_{number}", pivot.position * 1000 + pivot.rotation @ point, yaw_normal,
                                 modified_interface=modified))
    return pads


def update_mount_interfaces(drives: list[Part], pads: list[MountPad], neutral: ForwardResult) -> list[Part]:
    updated = []
    for pad in pads:
        if not pad.modified_interface:
            continue
        is_motor = pad.interface.startswith("motor")
        name = "motor_face_plate" if is_motor else "cradle_inner"
        part = next(part for part in drives if part.leg == pad.leg and part.name == name)
        pose = frame_at(neutral, part.frame)
        point = pose.rotation.T @ (pad.face_mm - pose.position * 1000)
        normal = np.array([0, 0, 1.])
        depth = 2.0 if is_motor else 3.5
        shape = part.shape
        if is_motor:
            tab = cylinder(tuple(point), tuple(normal), 2.65, depth)
            shape = combine(shape, tab)
        bore = cylinder(tuple(point - 0.01 * normal), tuple(normal), PAD_BORE_MM, depth + 0.02)
        shape = combine(shape, bore, cut=True)
        require_one_solid(shape, name)
        density = 0.0027 if is_motor else NYLON
        updated.append(inventory_part(name, part.leg, part.frame, shape, density=density))
    return updated


def route_obstacles(robot: RobotModel, neutral: ForwardResult, parts: list[Part], r3: dict) -> list[Box]:
    plane = r3["candidate_combined"]["plane_mm"]
    boxes = [posed_box(part, frame_at(neutral, part.frame)) for part in parts if part.name not in {
        "cradle_inner", "cradle_outer",
    }]
    for yaw, bridges in zip(robot.active[::2], BRIDGES, strict=True):
        cradle_boxes, _ = cassette(neutral.joints[yaw.name], plane, bridges)
        boxes.extend(cradle_boxes)
    return boxes


def slip_ring_parts(robot: RobotModel) -> list[Part]:
    stator_end = SLIP_RING_FACE_MM - SLIP_RING_LENGTH_MM
    axis = (0, 0, 1)
    body = cylinder((0, 0, stator_end), axis, SLIP_RING_OD_MM / 2, SLIP_RING_LENGTH_MM)
    nose = cylinder((0, 0, SLIP_RING_FACE_MM), axis, 1.15, 2.0)
    leads = cylinder((0, 0, stator_end - 1.5), axis, 1.4, 1.5)
    return [inventory_part(name, number, yaw.name, shape)
            for number, yaw in enumerate(robot.active[::2], 1)
            for name, shape in (("mmc118_body", body), ("mmc118_rotor_nose", nose), ("stator_lead_reservation", leads))]


def capsule_separation(parts: list[Part], neutral: ForwardResult) -> float:
    bodies = [posed_solid(part, frame_at(neutral, part.frame)) for part in parts if part.name == "mmc118_body"]
    return min(BRepExtrema_DistShapeShape(bodies[first], bodies[second]).Value()
               for first in range(len(bodies)) for second in range(first))


def clear_segments(first: np.ndarray, second: np.ndarray, obstacles: list[Box], margin: float) -> np.ndarray:
    """Reject a line segment where its margin-expanded obstacle box cannot separate it."""
    first, second = np.broadcast_arrays(first, second)
    clear = np.full(first.shape[:-1], True)
    for box in obstacles:
        if not clear.any():
            break
        a = (first[clear] - box.center) @ box.axes
        b = (second[clear] - box.center) @ box.axes
        step = b - a
        half = box.half + margin
        parallel = np.abs(step) < 1e-10
        misses_parallel = (parallel & (np.abs(a) > half)).any(axis=-1)
        safe_step = np.where(parallel, 1.0, step)
        low = (-half - a) / safe_step
        high = (half - a) / safe_step
        begin = np.maximum(0, np.where(parallel, -np.inf, np.minimum(low, high)).max(axis=-1))
        end = np.minimum(1, np.where(parallel, np.inf, np.maximum(low, high)).min(axis=-1))
        clear[clear] = misses_parallel | (begin > end)
    return clear


class RouteGrid:
    """Build a shared route tree around the fixed geometry, then smooth each branch."""

    def __init__(self, obstacles: list[Box]) -> None:
        self.obstacles = obstacles
        self.margin = STRUT_RADIUS_MM + ROUTE_CLEARANCE_MM
        axes = np.arange(-GRID_RADIUS_MM - 1, GRID_RADIUS_MM + 2)
        self.size = size = len(axes)
        self.grid = np.stack(np.meshgrid(axes, axes, axes, indexing="ij"), axis=-1)
        self.points = self.grid.reshape(-1, 3)
        self.parents = np.full(len(self.points), -2, dtype=int)
        self.distance = np.full(len(self.points), np.inf)
        self.endpoints = {}
        free = np.linalg.norm(self.grid, axis=-1) <= GRID_RADIUS_MM
        # With axis-aligned steps, the nearest endpoint is at most 0.5 mm away.
        for obstacle in obstacles:
            half = obstacle.half + self.margin + 0.5
            extent = np.abs(obstacle.axes) @ half
            limits = np.clip(np.array([np.ceil(obstacle.center - extent), np.floor(obstacle.center + extent) + 1])
                             - axes[0], 0, size).astype(int)
            region = tuple(slice(lo, hi) for lo, hi in limits.T)
            points = (self.grid[region] - obstacle.center) @ obstacle.axes
            free[region] &= ~(np.abs(points) <= half).all(axis=-1)

        angles = np.deg2rad(np.arange(0, 360, 15))
        self.attachments = np.stack((6.0 * np.cos(angles), 6.0 * np.sin(angles),
                                     np.full_like(angles, CORE_CENTER_Z_MM)), axis=-1)
        free = free.ravel()
        queue = deque()
        for attach in self.attachments:
            nearby = self.neighbors(attach, 1.6)
            candidates = nearby[free[nearby]]
            for neighbor in candidates[clear_segments(attach, self.points[candidates], obstacles, self.margin)]:
                if self.parents[neighbor] == -2:
                    self.parents[neighbor] = -1
                    self.distance[neighbor] = 0
                    self.endpoints[neighbor] = attach
                    queue.append(int(neighbor))
        offsets = (size * size, size, 1, -size * size, -size, -1)
        while queue:
            index = queue.popleft()
            for step in offsets:
                neighbor = index + step
                if free[neighbor] and self.parents[neighbor] == -2:
                    self.parents[neighbor] = index
                    self.distance[neighbor] = self.distance[index] + 1
                    queue.append(neighbor)

    def neighbors(self, point: np.ndarray, radius: float) -> np.ndarray:
        offsets = np.array(list(product(range(-int(radius + 1), int(radius + 1) + 1), repeat=3)))
        candidates = np.round(point).astype(int) + offsets
        near = (np.linalg.norm(candidates - point, axis=1) <= radius) & (np.abs(candidates) <= GRID_RADIUS_MM).all(axis=1)
        return np.ravel_multi_index((candidates[near] + GRID_RADIUS_MM + 1).T, self.grid.shape[:3])

    def route(self, start: np.ndarray) -> np.ndarray | None:
        direct = clear_segments(start, self.attachments, self.obstacles, self.margin)
        if direct.any():
            choices = self.attachments[direct]
            nearest = np.linalg.norm(choices - start, axis=1).argmin()
            return np.stack((start, choices[nearest]))
        nearby = self.neighbors(start, 2.6)
        nearby = nearby[np.isfinite(self.distance[nearby])]
        viable = nearby[clear_segments(start, self.points[nearby], self.obstacles, self.margin)]
        if not len(viable):
            return None
        travel = self.distance[viable] + np.linalg.norm(self.points[viable] - start, axis=1)
        node = viable[travel.argmin()]
        route = [start]
        while self.parents[node] != -1:
            route.append(self.points[node])
            node = self.parents[node]
        route.extend((self.points[node], self.endpoints[node]))
        points = np.array(route)
        reduced = [points[0]]
        first = 0
        while first < len(points) - 1:
            clear = clear_segments(points[first], points[first + 1:], self.obstacles, self.margin)
            first += 1 + np.flatnonzero(clear)[-1]
            reduced.append(points[first])
        return np.array(reduced)


def branch_segment(first: np.ndarray, second: np.ndarray, name: str) -> tuple[TopoDS_Shape, Box]:
    displacement = second - first
    length = np.linalg.norm(displacement)
    axis = displacement / length
    transverse = np.cross(np.eye(3)[np.argmin(np.abs(axis))], axis)
    transverse /= np.linalg.norm(transverse)
    axes = np.column_stack((transverse, np.cross(axis, transverse), axis))
    box = Box(name, (first + second) / 2, axes, np.array([STRUT_RADIUS_MM, STRUT_RADIUS_MM, length / 2]))
    return cylinder(tuple(first), tuple(axis), STRUT_RADIUS_MM, float(length)), box


def build_chassis(pads: list[MountPad], routes: list[np.ndarray]) -> tuple[TopoDS_Shape, list[Part]]:
    root = "base_link"
    spine = annulus((0, 0, CORE_CENTER_Z_MM - CORE_HEIGHT_MM / 2), (0, 0, 1), CORE_RADIUS_MM, CORE_BORE_MM, CORE_HEIGHT_MM)
    component_proxies = [inventory_part("core_annulus", 0, root, spine)]
    for pad, route in zip(pads, routes, strict=True):
        collar = annulus(tuple(pad.route_start - 0.65 * pad.outward), tuple(pad.outward),
                         PAD_RADIUS_MM, PAD_BORE_MM, pad.recess + 0.65)
        branch = collar
        for point, end in zip(route[:-1], route[1:], strict=True):
            name = f"strut_{pad.interface}"
            piece, box = branch_segment(point, end, name)
            bend = BRepPrimAPI_MakeSphere(gp_Pnt(*point), STRUT_RADIUS_MM).Shape()
            branch = combine(combine(branch, bend), piece)
            component_proxies.append(Part(name, pad.leg, root, piece, box, None, box.center, "chassis strut"))
            component_proxies.append(inventory_part(f"joint_{pad.interface}", pad.leg, root, bend))
        component_proxies.append(inventory_part(f"pad_{pad.interface}", pad.leg, root, collar))
        screw_path = cylinder(tuple(pad.route_start - 2.0 * pad.outward), tuple(pad.outward), PAD_BORE_MM,
                              pad.recess + 2.02)
        spine = combine(spine, combine(branch, screw_path, cut=True))
    require_one_solid(spine, "chassis")
    return spine, component_proxies


def check_neutral(chassis: list[Part], parts: list[Part], neutral: ForwardResult) -> list[dict]:
    hits = []
    solids = [(part, posed_box(part, frame_at(neutral, part.frame)), posed_solid(part, frame_at(neutral, part.frame)))
              for part in parts]
    for member, (part, box, shape) in product(chassis, solids):
        if member.leg == part.leg and member.name == part.name:
            continue
        if gap(member.box, box) > 1e-6:
            continue
        overlap = shared_volume(member.shape, shape)
        if overlap > CONTACT_TOL_MM3:
            hits.append({"chassis_leg": member.leg, "chassis": member.name, "drive_leg": part.leg,
                         "drive": part.name, "intersection_mm3": overlap})
    return hits


def analyze(urdf: Path, r3_report: Path, motor_step: Path, pitch_step: Path, output: Path, export_assembly: bool) -> None:
    r3 = json.loads(r3_report.read_text(encoding="utf-8"))
    for key, path in (("urdf", urdf), ("motor_step", motor_step), ("pitch_step", pitch_step)):
        if r3[f"{key}_sha256"] != hashlib.sha256(path.read_bytes()).hexdigest():
            raise ValueError(f"Mismatched input file: {path.name}")
    robot = RobotModel(urdf.read_bytes())
    neutral = forward(robot, np.zeros(8))
    drives = [part for part in build_parts(robot, r3, motor_step, pitch_step) if part.name != "slip_ring"]
    pads = mount_pads(robot, neutral, r3)
    modified = update_mount_interfaces(drives, pads, neutral)
    key = {(p.leg, p.name) for p in modified}
    original = [part for part in drives if (part.leg, part.name) in key]
    drives = [part for part in drives if (part.leg, part.name) not in key] + modified
    capsules = slip_ring_parts(robot)
    parts = drives + capsules
    obstacles = route_obstacles(robot, neutral, parts, r3)
    grid = RouteGrid(obstacles)
    choices = []
    for pad in pads:
        variants = [replace(pad, recess=recess) for recess in (2.1, 2.6, 3.5, 4.0, 4.5, 5.0)]
        candidates = [(variant, grid.route(variant.route_start)) for variant in variants]
        candidates = [(variant, route) for variant, route in candidates if route is not None]
        choices.append(min(candidates, key=lambda item: np.linalg.norm(np.diff(item[1], axis=0), axis=1).sum() + item[0].recess)
                       if candidates else (pad, None))
    pads, routes = zip(*choices, strict=True)
    output.mkdir(parents=True, exist_ok=True)
    world_capsules = [inventory_part(part.name, part.leg, robot.root, posed_solid(part, frame_at(neutral, part.frame)))
                      for part in capsules]
    world_replacements = [inventory_part(part.name, part.leg, robot.root, posed_solid(part, frame_at(neutral, part.frame)))
                          for part in modified]
    result = {"urdf_sha256": r3["urdf_sha256"], "r3_report_sha256": hashlib.sha256(r3_report.read_bytes()).hexdigest(),
              "mount_routes": [{"leg": pad.leg, "interface": pad.interface, "seating_point_mm": pad.face_mm.tolist(),
                                "modified_interface": pad.modified_interface, "recess_mm": pad.recess,
                                "route_mm": route.tolist() if route is not None else None}
                               for pad, route in zip(pads, routes, strict=True)],
              "slip_ring_candidate": {"sku": "MOFLON MMC118-S06", "body_diameter_mm": SLIP_RING_OD_MM,
                                      "body_length_mm": SLIP_RING_LENGTH_MM,
                                      "rotor_face_local_z_mm": SLIP_RING_FACE_MM,
                                      "inter_capsule_body_minimum_gap_mm": capsule_separation(capsules, neutral),
                                      "capsules_to_drives_contacts": check_neutral(world_capsules, drives, neutral),
                                      "capsule_and_exit_reservation_contacts": check_neutral(world_capsules, capsules, neutral)},
              "replacements_to_assembly_contacts": check_neutral(world_replacements, parts, neutral),
              "mount_revision_mass_delta_g": sum(p.mass_g for p in modified) - sum(p.mass_g for p in original)}
    write_step(output / "r7_interfaces_and_slip_rings.step", [part.shape for part in world_replacements + world_capsules])
    if all(route is not None for route in routes):
        chassis, components = build_chassis(list(pads), list(routes))
        mass, com = shape_metrics(chassis, NYLON)
        contacts = check_neutral(components, parts, neutral)
        result.update({"chassis_mass_g": mass, "chassis_com_mm": com, "neutral_contacts": contacts})
        ledger = mass_ledger(robot, [*parts, inventory_part("body_chassis", 0, robot.root, chassis, density=NYLON)], np.zeros(8))
        result["mass_ledger_neutral"] = {key: ledger[key] for key in ("subtotal_g", "target_balance_g", "subtotal_com_mm")}
        write_step(output / "r7_chassis.step", [chassis])
        if export_assembly:
            shapes = [posed_solid(part, frame_at(neutral, part.frame)) for part in parts]
            write_step(output / "r7_full_neutral_assembly.step", [*shapes, chassis])
    (output / "r7_chassis.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    if "chassis_mass_g" in result:
        result["single_leg_motion_screen"] = fixed_mount_sweep(robot, drives, fixed_parts=components + modified + capsules)
        (output / "r7_chassis.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "r3-report", "motor-step", "pitch-step", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--export-assembly", action="store_true")
    args = parser.parse_args()
    analyze(args.urdf, args.r3_report, args.motor_step, args.pitch_step, args.output, args.export_assembly)


if __name__ == "__main__":
    main()
