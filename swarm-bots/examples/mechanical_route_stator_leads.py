"""Route the fixed stator continuations to electronics pockets through a certified corridor."""

from __future__ import annotations

import argparse
import hashlib
import json
from itertools import product
from pathlib import Path

import numpy as np
from numpy.polynomial import Polynomial
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe
from OCP.Geom import Geom_BezierCurve
from OCP.TColgp import TColgp_Array1OfPnt
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_Ax2, gp_Circ, gp_Dir, gp_Pnt

from examples.mechanical_cad_screen import read_servo
from examples.mechanical_chassis import clear_segments
from examples.mechanical_drive_lightening import gap_mm
from examples.mechanical_first_article import export_part
from examples.mechanical_single_leg import shared_volume, write_step
from examples.mechanical_slip_ring_mount import rod
from examples.mechanical_thin_yaw import Box

MINIMUM_BEND_RADIUS_MM = 2.50
SUBDIVISIONS = 48


def curve_points(control: np.ndarray, steps: int) -> tuple[np.ndarray, float]:
    t = np.linspace(0., 1., steps + 1)
    weights = np.stack(((1 - t)**3, 3 * t * (1 - t)**2, 3 * t**2 * (1 - t), t**3), axis=-1)
    # A twice-differentiable curve departs from each linear interpolant by at most M h² / 8.
    acceleration = 6 * np.diff(control, n=2, axis=-2)
    sag = float(np.linalg.norm(acceleration, axis=-1).max() / (8 * steps**2))
    return weights @ control, sag


def minimum_bend_radius(control: np.ndarray) -> float:
    velocity = 3 * np.diff(control, axis=0)
    polys = [Polynomial((a, 2 * (b - a), a - 2 * b + c)) for a, b, c in velocity.T]
    accel = [p.deriv() for p in polys]
    speed_squared = sum(p * p for p in polys)
    crossed = [polys[i] * accel[j] - polys[j] * accel[i] for i, j in ((1, 2), (2, 0), (0, 1))]
    cross_squared = sum(p * p for p in crossed)

    def candidates(p: Polynomial) -> list[float]:
        return [0., 1., *(float(r.real) for r in p.roots() if abs(r.imag) < 1e-7 and 0. < r.real < 1.)]

    if min(speed_squared(t) for t in candidates(speed_squared.deriv())) <= 1e-9:
        return 0.
    derivative = cross_squared.deriv() * speed_squared - 3 * cross_squared * speed_squared.deriv()
    curvature_squared = max(cross_squared(t) / speed_squared(t)**3 for t in candidates(derivative))
    return float(curvature_squared**-.5) if curvature_squared > 1e-18 else float("inf")


def tube(control: np.ndarray, radius: float) -> TopoDS_Shape:
    poles = TColgp_Array1OfPnt(1, 4)
    for index, point in enumerate(control, 1):
        poles.SetValue(index, gp_Pnt(*point))
    curve = Geom_BezierCurve(poles)
    spine = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(curve).Edge()).Wire()
    direction = control[1] - control[0]
    rim = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(*control[0]), gp_Dir(*direction)), radius)).Edge()
    face = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(rim).Wire()).Face()
    pipe = BRepOffsetAPI_MakePipe(spine, face)
    if not pipe.IsDone():
        raise ValueError("Failed to sweep the stator continuation")
    return pipe.Shape()


def sites_as_boxes(power: dict) -> list[Box]:
    return [Box(str(row["site"]), np.asarray(row["center_mm"]), np.asarray(row["axes"]), np.asarray(row["trials"][-1]["dimensions_mm"]) / 2)
            for row in power["sites"] if row["trials"][-1]["certified"]]


def profile_gap(samples: np.ndarray, profiles: list[tuple[np.ndarray, np.ndarray, np.ndarray]], lookahead: float) -> float:
    lower = lookahead
    for origin, axis, bounds in profiles:
        center = samples - origin
        z = center @ axis
        r = np.linalg.norm(center - z[:, None] * axis, axis=1)
        bounds = bounds[(bounds[:, 0] <= r.max() + lookahead) & (bounds[:, 1] >= r.min() - lookahead)
                        & (bounds[:, 2] <= z.max() + lookahead) & (bounds[:, 3] >= z.min() - lookahead)]
        if not len(bounds):
            continue
        radial_gap = np.maximum(0., np.maximum(bounds[:, 0] - r[:, None], r[:, None] - bounds[:, 1]))
        axial_gap = np.maximum(0., np.maximum(bounds[:, 2] - z[:, None], z[:, None] - bounds[:, 3]))
        lower = min(lower, float(np.hypot(radial_gap, axial_gap).min()))
    return lower


def moving_gap(samples: np.ndarray, sag: float, radius: float, gap: float, normals: np.ndarray, offsets: np.ndarray,
               profiles: list[tuple[np.ndarray, np.ndarray, np.ndarray]]) -> float:
    plane_bound = float((offsets - samples @ normals.T).min() - radius - sag)
    if plane_bound >= gap:
        return plane_bound
    interpolation = float(np.linalg.norm(np.diff(samples, axis=0), axis=-1).max() / 2 + sag)
    clearance = profile_gap(samples, profiles, radius + gap + interpolation + 1.)
    return clearance - radius - interpolation


def locate(outlet: dict, route_data: dict, pockets: list[Box], exact_shapes: dict[str, TopoDS_Shape]) -> list[dict]:
    origin, tangent = np.asarray(outlet["tip_mm"]), np.asarray(outlet["tangent"])
    normals, offsets = np.asarray(route_data["normals"]), np.asarray(route_data["motion_offsets_mm"])
    profiles = [(np.asarray(p["origin_mm"]), np.asarray(p["axis"]), np.asarray(p["rz_bounds_mm"])) for p in route_data["radial_profiles"]]
    radius, gap = route_data["wire_radius_mm"], route_data["required_wire_gap_mm"]
    fixed, exact = [], []
    mating = None
    for row in route_data["fixed_boxes"]:
        if row["part"] == "stator_wire_envelope" and row["leg"] == outlet["leg"]:
            mating = exact_shapes.get(row.get("exact_step"))
            continue
        box = Box(row["part"], np.asarray(row["center_mm"]), np.asarray(row["axes"]), np.asarray(row["half_mm"]))
        if row.get("exact_step") in exact_shapes:
            exact.append((row["leg"], row["part"], exact_shapes[row["exact_step"]], box))
        else:
            fixed.append(box)
    ranks = []
    for port in route_data["available_approach_ports"]:
        endpoint, outward = np.asarray(port["point_mm"]), np.asarray(port["outward"])
        if (origin - endpoint) @ outward < 0:
            continue
        obstacles = fixed + [box for box in pockets if box.name != str(port["site"])]
        centers = np.asarray([box.center for box in obstacles])
        widths = np.asarray([np.abs(box.axes) @ box.half for box in obstacles]) + radius + gap + .15
        for first, last in product((3., 5., 7., 9., 12., 16.), repeat=2):
            control = np.array([origin, origin + first * tangent, endpoint + last * outward, endpoint])
            if np.min((control - endpoint) @ outward) < -1e-8:
                continue
            if mating is None and np.min((control - origin) @ tangent) < -1e-8:
                continue
            active = np.flatnonzero(((centers + widths >= control.min(axis=0)) & (centers - widths <= control.max(axis=0))).all(axis=1))
            near = [obstacles[i] for i in active]
            coarse, sag = curve_points(control, 10)
            if not clear_segments(coarse[:-1], coarse[1:], near, radius + gap).all():
                continue
            length = float(np.linalg.norm(np.diff(coarse, axis=0), axis=1).sum())
            ranks.append((length, port, control, near))
    results = []
    used = set()
    for _, port, control, obstacles in sorted(ranks, key=lambda row: row[0]):
        key = tuple(port["point_mm"])
        if key in used:
            continue
        bend = minimum_bend_radius(control)
        if bend < MINIMUM_BEND_RADIUS_MM + .01:
            continue
        samples, sag = curve_points(control, SUBDIVISIONS)
        allowance = radius + gap + sag
        available = moving_gap(samples, sag, radius, gap, normals, offsets, profiles)
        if available < gap or not clear_segments(samples[:-1], samples[1:], obstacles, allowance).all():
            continue
        active = [(leg, label, body) for leg, label, body, box in exact
                  if not clear_segments(samples[:-1], samples[1:], [box], allowance).all()]
        shape = tube(control, radius)
        fixed_gap, fixed_leg, fixed_part = min(((gap_mm(shape, body), leg, label) for leg, label, body in active),
                                               default=(gap, 0, "box screen"))
        if fixed_gap < gap or any(shared_volume(shape, body) > 1e-5 for _, _, body in active):
            continue
        if mating is not None and shared_volume(shape, mating) > 1e-5:
            continue
        used.add(key)
        results.append({"leg": outlet["leg"], "site": port["site"], "control_points_mm": control.tolist(),
                        "bend_radius_lower_mm": bend if np.isfinite(bend) else None,
                        "sag_bound_mm": sag, "moving_clearance_lower_mm": available,
                        "nearest_exact_stationary_gap_mm": fixed_gap, "nearest_exact_stationary": [fixed_leg, fixed_part],
                        "centerline_length_lower_mm": float(np.linalg.norm(np.diff(samples, axis=0), axis=-1).sum())})
        if len(results) >= 16:
            break
    return results


def compatible(a: dict, b: dict, radius: float, gap: float) -> bool:
    left, left_sag = curve_points(np.asarray(a["control_points_mm"]), SUBDIVISIONS)
    right, right_sag = curve_points(np.asarray(b["control_points_mm"]), SUBDIVISIONS)
    # Every point on each chord lies within half the longest chord of a sampled endpoint.
    corrections = left_sag + right_sag + sum(np.linalg.norm(np.diff(row, axis=0), axis=-1).max() / 2 for row in (left, right))
    return np.linalg.norm(left[:, None, :] - right[None, :, :], axis=-1).min() >= 2 * radius + gap + corrections


def exit_checks(outlet: dict, corridor: dict, exact: dict[str, TopoDS_Shape]) -> list[dict]:
    origin, tangent = np.asarray(outlet["tip_mm"]), np.asarray(outlet["tangent"])
    radius, gap = corridor["wire_radius_mm"], corridor["required_wire_gap_mm"]
    normals, offsets = np.asarray(corridor["normals"]), np.asarray(corridor["motion_offsets_mm"])
    available = [row for row in corridor["fixed_boxes"]
                 if not (row["leg"] == outlet["leg"] and row["part"] == "stator_wire_envelope")]
    indexed = [(row, Box(row["part"], np.asarray(row["center_mm"]), np.asarray(row["axes"]), np.asarray(row["half_mm"])))
               for row in available]
    static = [box for row, box in indexed if row.get("exact_step") not in exact]
    modeled = [(row, box, exact[row["exact_step"]]) for row, box in indexed if row.get("exact_step") in exact]
    results = []
    for extension in (.5, 1., 2., 3., 5.):
        end = origin + extension * tangent
        shape = rod(origin, end, radius)
        close = [(row, solid) for row, box, solid in modeled if not bool(clear_segments(origin, end, [box], radius + gap + 1.))]
        choice = min(((gap_mm(shape, solid), row["leg"], row["part"]) for row, solid in close), default=(gap + 1., 0, "box screen"))
        intersections = [{"leg": row["leg"], "part": row["part"], "volume_mm3": volume}
                         for row, solid in close if (volume := shared_volume(shape, solid)) > 1e-5]
        blockers = [item.name for item in static if not bool(clear_segments(origin, end, [item], radius + gap))]
        moving = float((offsets - np.stack((origin, end)) @ normals.T).min() - radius)
        results.append({"extension_mm": extension, "nearest_exact_fixed_gap_mm": choice[0], "nearest_fixed_part": [choice[1], choice[2]],
                        "intersections": intersections, "other_fixed_box_blockers": sorted(set(blockers)), "moving_gap_lower_mm": moving,
                        "certified": choice[0] >= gap and not intersections and not blockers and moving >= gap})
    return results


def choose(routes: list[list[dict]], radius: float, gap: float) -> list[dict]:
    best: list[dict] = []

    def visit(index: int, selected: list[dict]) -> None:
        nonlocal best
        if len(selected) > len(best):
            best = selected
        if index == len(routes) or len(selected) + len(routes) - index <= len(best):
            return
        for route in routes[index]:
            if all(compatible(route, incumbent, radius, gap) for incumbent in selected):
                visit(index + 1, [*selected, route])
        visit(index + 1, selected)

    visit(0, [])
    return best


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--corridor", type=Path, required=True)
    parser.add_argument("--pockets", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    sources = {"corridor": args.corridor.read_bytes(), "pockets": args.pockets.read_bytes()}
    corridor, power = (json.loads(sources[name]) for name in ("corridor", "pockets"))
    pockets = sites_as_boxes(power)
    exact = {row["exact_step"]: read_servo(args.corridor.parent / row["exact_step"])[0]
             for row in corridor["fixed_boxes"] if "exact_step" in row}
    exits = [{"leg": outlet["leg"], "checks": exit_checks(outlet, corridor, exact)} for outlet in corridor["outlets"]]
    pathways = [locate(outlet, corridor, pockets, exact) for outlet in corridor["outlets"]]
    radius, gap = corridor["wire_radius_mm"], corridor["required_wire_gap_mm"]
    selected = choose(pathways, radius, gap)
    args.output.mkdir(parents=True, exist_ok=True)
    shapes = []
    parts = []
    for route in selected:
        shape = tube(np.asarray(route["control_points_mm"]), radius)
        shapes.append(shape)
        parts.append(export_part(args.output, Path(f"leg_{route['leg']}_fixed_lead.step"), "base_link", shape, "wire_envelope"))
    if shapes:
        write_step(args.output / "r28_fixed_stator_leads.step", shapes)
    report = {"sha256": {name: hashlib.sha256(source).hexdigest() for name, source in sources.items()},
              "route_candidates_per_leg": [len(rows) for rows in pathways], "selected": selected, "parts": parts, "outlet_extension_checks": exits}
    (args.output / "r28_stator_routes.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"Route candidates {report['route_candidates_per_leg']}, simultaneously routed legs {[r['leg'] for r in selected]}")


if __name__ == "__main__":
    main()
