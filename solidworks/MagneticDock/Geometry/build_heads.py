"""Generate the common three-pin docking head in the leg Pitch coordinate system (mm)."""

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_MakeWire,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepGProp import BRepGProp
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
from OCP.BRepPrimAPI import (
    BRepPrimAPI_MakeCone,
    BRepPrimAPI_MakeCylinder,
    BRepPrimAPI_MakePrism,
    BRepPrimAPI_MakeRevol,
)
from OCP.GC import GC_MakeArcOfCircle
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_EDGE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

HERE = Path(__file__).resolve().parent
WORK = HERE.parents[2]
sys.path.insert(0, str(WORK / "swarm-bots"))
from examples.mechanical_cad_screen import read_servo
from examples.mechanical_single_leg import block, cylinder, placed, write_step
from examples.mechanical_yaw_carrier import combine

FACE = 53.56
AXIS = (0.0, 0.0, 1.0)
PINS = (0.0, 120.0, 240.0)
LIFT = 0.70
TURN = 26.0
R_PIN = 5.0
MAG_R = 2.55
ROOT_SHIFT = 0.035
EXTRA_DEPTH = 0.020
CORNER = 0.060
TIP_ADVANCE = 0.015


def rz(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def xy(radius, deg):
    return tuple(
        radius * np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])
    )


def disk(r, z0, z1, center=(0.0, 0.0)):
    return cylinder((*center, z0), AXIS, r, z1 - z0)


def ring(ri, ro, z0, z1):
    return combine(disk(ro, z0, z1), disk(ri, z0 - 0.01, z1 + 0.01), cut=True)


def cone(center, r0, r1, z0, z1):
    return BRepPrimAPI_MakeCone(
        gp_Ax2(gp_Pnt(*center, z0), gp_Dir(0, 0, 1)), r0, r1, z1 - z0
    ).Shape()


def tube_socket():
    # Opposing 0.10 mm glue lines connect the unbroken square tube to both socket walls.
    loft = BRepOffsetAPI_ThruSections(True, True, 1e-7)
    for z, h in ((44.00 - FACE, 2.28), (45.15 - FACE, 2.60), (51.52 - FACE, 2.60)):
        polygon = BRepBuilderAPI_MakePolygon()
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            polygon.Add(gp_Pnt(-2 + h * sx, -3.25 + h * sy, z))
        polygon.Close()
        loft.AddWire(polygon.Wire())
    loft.Build()
    bore = block(np.array([-2.0, -3.25, -6.0]), np.array([2.10, 2.10, 5.0]))
    socket = combine(loft.Shape(), bore, cut=True)
    # The unloaded return stroke brings the internal gear into this one corner.
    # Cross the local wall only over gear thickness and retain continuous walls above and below.
    socket = combine(socket, sector(5.08, 6.55, -4.54, -3.60, -102.0, -74.0), cut=True)
    return combine(
        socket,
        block(np.array([0.61, -0.63, -4.07]), np.array([0.19, 0.20, 0.47])),
        cut=True,
    )


def sector(ri, ro, z0, z1, a, b):
    native = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(0, 0, z0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)),
        ro,
        z1 - z0,
        math.radians(b - a),
    ).Shape()
    return placed(
        combine(native, disk(ri, z0 - 0.02, z1 + 0.02), cut=True), rz(a), np.zeros(3)
    )


def lane(r, half, z0, z1, start, end):
    s = sector(r - half, r + half, z0, z1, start, end)
    for a in (start, end):
        s = combine(s, disk(half, z0, z1, xy(r, a)))
    return s


def undercut_profile(angle, inner, outer, rad, top):
    wire = BRepBuilderAPI_MakeWire()

    def point(r, z):
        return gp_Pnt(*xy(r, angle), z)

    def line(a, b):
        wire.Add(BRepBuilderAPI_MakeEdge(point(*a), point(*b)).Edge())

    def curve(a, b, c):
        wire.Add(
            BRepBuilderAPI_MakeEdge(
                GC_MakeArcOfCircle(point(*a), point(*b), point(*c)).Value()
            ).Edge()
        )

    diagonal = rad * math.sqrt(0.5)
    line((inner, -0.75), (outer, -0.75))
    line((outer, -0.75), (outer, top - rad))
    curve(
        (outer, top - rad),
        (outer - rad + diagonal, top - rad + diagonal),
        (outer - rad, top),
    )
    line((outer - rad, top), (inner + rad, top))
    curve(
        (inner + rad, top),
        (inner + rad - diagonal, top - rad + diagonal),
        (inner, top - rad),
    )
    line((inner, top - rad), (inner, -0.75))
    return wire.Wire()


def blend_section(center, direction, level, radius):
    center = np.asarray(center)
    direction = np.asarray(direction)
    base = gp_Pnt(*center, level)
    upper = gp_Pnt(*center, level + radius)
    outer = gp_Pnt(*(center + direction * radius), level)
    tangent = radius * (1 - math.sqrt(0.5))
    mid = gp_Pnt(*(center + direction * tangent), level + tangent)
    wire = BRepBuilderAPI_MakeWire()
    wire.Add(BRepBuilderAPI_MakeEdge(base, upper).Edge())
    wire.Add(
        BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(upper, mid, outer).Value()).Edge()
    )
    wire.Add(BRepBuilderAPI_MakeEdge(outer, base).Edge())
    return BRepBuilderAPI_MakeFace(wire.Wire()).Face()


def shoulder_radius(root, level, angle, sweep, radius, outward):
    return BRepPrimAPI_MakeRevol(
        blend_section(xy(root, angle), xy(outward, angle), level, radius),
        gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)),
        math.radians(sweep),
    ).Shape()


def rounded_stem_ends(tray, stem_i, stem_o, angle, half_angle, radius):
    # Complete the rolling circular blend around the two radial cut ends and their
    # four corners. Each corner is a surface of revolution centred on its own vertex.
    level = -1.425
    for side in (-1, 1):
        clock = angle + side * half_angle
        outward = xy(1.0, clock + side * 90.0)
        distance = xy(stem_o - stem_i, clock)
        section = blend_section(xy(stem_i, clock), outward, level, radius)
        tray = combine(
            tray, BRepPrimAPI_MakePrism(section, gp_Vec(*distance, 0.0)).Shape()
        )
        for root in (stem_i, stem_o):
            center = xy(root, clock)
            section = blend_section(center, outward, level, radius)
            ax = gp_Ax1(gp_Pnt(*center, level), gp_Dir(0, 0, 1))
            tray = combine(tray, BRepPrimAPI_MakeRevol(section, ax).Shape())
    return tray


def ramp_void(entry, root_shift=0.0, extra_depth=0.0, corner=0.070):
    # Radial ruled sections approximate a helical undercut. The last section leaves a flat land.
    loft = BRepOffsetAPI_ThruSections(True, True, 1e-7)
    for phase in range(-15, 41):
        angle = entry - phase
        depth = 0.24 + (0.08 + extra_depth) * min(1.0, max(0.0, (phase - 3.0) / 10.0))
        loft.AddWire(
            undercut_profile(
                angle, 4.12 + root_shift, 5.88 - root_shift, corner, -depth
            )
        )
    loft.Build()
    if not loft.IsDone():
        raise RuntimeError("lip loft failed")
    return loft.Shape()


def pin_radial(ri, ro, theta, z, r):
    return cylinder((*xy(ri, theta), z), (*xy(1.0, theta), 0.0), r, ro - ri)


def round_key(base):
    fillet = BRepFilletAPI_MakeFillet(base)
    edges = TopExp_Explorer(base, TopAbs_EDGE)
    added = set()
    expected = [(-2.0, -4.35), (-2.0, -2.15), (-3.10, -3.25), (-0.90, -3.25)]
    while edges.More():
        edge = TopoDS.Edge_s(edges.Current())
        g = GProp_GProps()
        BRepGProp.LinearProperties_s(edge, g)
        x, y, z = g.CentreOfMass().Coord()
        for i, (a, b) in enumerate(expected):
            if (
                i not in added
                and abs(z + 2.06) < 1.0e-5
                and math.hypot(x - a, y - b) < 1.0e-5
                and abs(g.Mass() - 2.2) < 0.001
            ):
                fillet.Add(0.35, edge)
                added.add(i)
        edges.Next()
    if len(added) != 4:
        raise ValueError(f"Missing key-root edge {added}")
    fillet.Build()
    if not fillet.IsDone():
        raise ValueError("Unresolved key fillet")
    return fillet.Shape()


def revised_tube():
    tube = read_servo(
        WORK
        / "swarm-bots/runs/mechanical_design_300g/r23_first_article/foot/lower_tube.step"
    )[0]
    loft = BRepOffsetAPI_ThruSections(True, True, 1e-7)
    for z, half in [(51.15, 1.20), (51.501, 1.551)]:
        poly = BRepBuilderAPI_MakePolygon()
        for x, y in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
            poly.Add(gp_Pnt(-2 + half * x, -3.25 + half * y, z))
        poly.Close()
        loft.AddWire(poly.Wire())
    loft.Build()
    tube = combine(tube, loft.Shape(), cut=True)
    if not BRepCheck_Analyzer(tube).IsValid():
        raise ValueError("Invalid tube inlet chamfer")
    out = HERE / "ModifiedTube"
    out.mkdir(exist_ok=True)
    write_step(out / "lower_tube.step", [tube])


def bracket_rib(start, end):
    strap = lane(5.52, 1.25, -2.89, -2.035, start, end)
    blend = BRepFilletAPI_MakeFillet(strap)
    edges = TopExp_Explorer(strap, TopAbs_EDGE)
    while edges.More():
        edge = TopoDS.Edge_s(edges.Current())
        g = GProp_GProps()
        BRepGProp.LinearProperties_s(edge, g)
        if abs(g.CentreOfMass().Z() + 2.89) < 1e-6 and g.Mass() > 0.2:
            blend.Add(0.24, edge)
        edges.Next()
    blend.Build()
    if not blend.IsDone():
        raise ValueError("Back rib edge fillet failed")
    strap = blend.Shape()
    return strap


def split_bodies(
    root_shift=ROOT_SHIFT,
    extra_depth=EXTRA_DEPTH,
    corner=CORNER,
    tip_advance=TIP_ADVANCE,
    single_shoulder=True,
    outer_wing=True,
    inner_support=False,
    rotor_worst=False,
    end_blends=True,
):
    path = (
        WORK
        / "swarm-bots/runs/mechanical_design_300g/r23_first_article/foot/datum_foot.step"
    )
    ref = placed(read_servo(path)[0], np.eye(3), np.array([0.0, 0.0, -FACE]))
    base = BRepAlgoAPI_Common(
        ref, block(np.array([0.0, 0.0, -11.795]), np.array([9.0, 9.0, 10.0]))
    ).Shape()
    base = round_key(base)
    hub = disk(3.735, -1.805, -0.71)
    wall = combine(ring(6.39, 6.80, -1.805, -0.71), ring(6.22, 6.40, -0.97, -0.71))
    base = combine(combine(base, hub), wall)
    face = BRepAlgoAPI_Common(
        ref, block(np.array([0.0, 0.0, 0.09]), np.array([8.0, 8.0, 0.80]))
    ).Shape()
    tray = ring(3.77, 5.58, -1.74, -1.44)
    tray = combine(tray, cone((0.0, 0.0), 3.77, 3.89, -1.545, -1.425), cut=True)
    # Reinforce the Ti back plate around the existing carbon tube; preserve the original key.
    pusher = xy(0.90, 60.0)
    pad = disk(4.46, -3.15, -1.79)
    square = block(np.array([-2.0, -3.25, -3.06]), np.array([2.10, 2.10, 1.00]))
    pad = combine(pad, square, cut=True)
    pad = combine(pad, disk(0.64, -3.2, -1.78, pusher), cut=True)
    base = combine(combine(base, pad), tube_socket())
    # A rounded backing rib follows the two rivets' travel and closes the long
    # ligament around both slot ends. Existing carrier posts land on the old plane.
    strap = bracket_rib(39.0, 164.0) if not outer_wing else bracket_rib(20.0, 133.0)
    for angle in (145.0, 168.0):
        strap = combine(strap, disk(0.55, -2.92, -2.03, xy(5.0, angle)), cut=True)
    base = combine(base, strap)
    if outer_wing:
        extra = combine(bracket_rib(260.0, 373.0), square, cut=True)
        base = combine(base, extra)
        for axis in (71.0, 311.0):
            base = combine(
                base,
                lane(
                    5.895,
                    0.300,
                    -4.52 if axis == 311.0 else -2.91,
                    -1.77,
                    axis - 45.0,
                    axis + 30.0 + TURN,
                ),
                cut=True,
            )
    else:
        base = combine(
            base, lane(5.945, 0.345, -2.91, -1.77, 45.0, 135.0 + TURN), cut=True
        )
    relief = ring(3.745, 5.615, -0.780, -0.595)
    round_tool = BRepFilletAPI_MakeFillet(relief)
    edges = TopExp_Explorer(relief, TopAbs_EDGE)
    while edges.More():
        edge = TopoDS.Edge_s(edges.Current())
        props = GProp_GProps()
        BRepGProp.LinearProperties_s(edge, props)
        if (
            abs(props.CentreOfMass().Z() + 0.595) < 1.0e-5
            and abs(props.Mass() - 2 * math.pi * 3.745) < 0.001
        ):
            round_tool.Add(0.105, edge)
            break
        edges.Next()
    round_tool.Build()
    if not round_tool.IsDone():
        raise ValueError("Could not blend the carrier pocket")
    face = combine(face, round_tool.Shape(), cut=True)

    base = combine(base, disk(0.375, -2.09, 0.02, pusher), cut=True)
    face = combine(face, disk(0.375, -2.09, 0.02, pusher), cut=True)
    pieces = {}
    for i, a in enumerate(PINS, 1):
        if inner_support:
            base = combine(base, lane(3.78, 0.32, -1.805, -0.710, a + 18.0, a + 48.0))
            face = combine(face, lane(3.78, 0.32, -0.710, -0.575, a + 18.0, a + 48.0))
            tray = combine(
                tray,
                sector(3.67, 4.14, -1.79, -1.38, a + 10.0 - TURN, a + 56.0),
                cut=True,
            )
        guide_inner = 3.49 if single_shoulder else 3.37
        guide_half = 5.65 if single_shoulder else 2.8
        base = combine(
            base,
            sector(
                guide_inner,
                3.76,
                -1.77,
                -0.68,
                a + 76.0 - guide_half,
                a + 76.0 + guide_half,
            ),
            cut=True,
        )
        # The lower wall picks up reverse-cam force before the T heads rub on the peer lip.
        base = combine(
            base,
            sector(
                guide_inner,
                3.76,
                -1.020,
                -0.725,
                a + 76.0 - guide_half,
                a + 76.0 + TURN + guide_half,
            ),
            cut=True,
        )
        base = combine(
            base,
            sector(
                guide_inner,
                3.76,
                -1.020,
                -0.58,
                a + 76.0 + TURN - guide_half,
                a + 76.0 + TURN + guide_half,
            ),
            cut=True,
        )
        cam_clock = 20.0 if outer_wing else 30.0
        for r0, r1, beta in (
            (3.37, 3.95, 76.0),
            (5.46, 6.21 if outer_wing else 6.13, cam_clock),
        ):
            width = guide_half if beta == 76.0 else 2.8
            face = combine(
                face,
                sector(
                    r0,
                    r1,
                    -0.725,
                    -0.595,
                    a + beta + TURN - width,
                    a + beta + TURN + width,
                ),
                cut=True,
            )
        # Open radial installation access to cross-pin the outer cam follower after nesting.
        base = combine(
            base, pin_radial(6.37, 6.9, a + cam_clock, -1.59, 0.15), cut=True
        )
        # The integral inner boss clears the travelling straight-dowel flange at the
        # common azimuth; the through-wall cam follower is installed independently.
        inner_follower = (
            sector(3.52, 3.80, -1.710, -1.450, a + 71.0, a + 81.0)
            if single_shoulder
            else pin_radial(3.42, 3.80, a + 76.0, -1.59, 0.12)
        )
        tray = combine(tray, inner_follower)
        peg = pin_radial(
            5.08, 6.185 if outer_wing else 6.10, a + cam_clock, -1.59, 0.12
        )
        tray = combine(tray, peg, cut=True)
        pieces[f"outer_follower_{i}"] = (peg, "tray", "ti64")
        tray = combine(tray, sector(3.90, 5.45, -1.45, -1.425, a + 68.0, a + 91.0))
        if outer_wing:
            if end_blends:
                tray = combine(
                    tray, sector(4.20, 5.56, -1.45, -1.425, a - 14.5, a + 15.5)
                )
            tray = combine(
                tray,
                sector(
                    5.30,
                    5.995 if rotor_worst else 6.00,
                    -1.755 if rotor_worst else -1.765,
                    -1.425,
                    a - 14.0,
                    a + 16.0,
                ),
            )
            # Counterface above the extra rotor wing. The terminal axial take-up
            # is shared with the other three flat thrust lands.
            face = combine(
                face,
                sector(5.52, 6.04, -0.750, -0.595, a + TURN - 14.6, a + TURN + 16.6),
                cut=True,
            )
        # Axial tension pushes these stationary keys into carrier pockets at full lock.
        # The broad flat pads carry axial force; the pocket sidewalls arrest both twist signs.
        face = combine(face, sector(4.80, 5.38, -0.705, -0.570, a + 100.5, a + 105.8))
        tray = combine(
            tray,
            sector(
                4.77,
                5.41,
                -1.565,
                -1.405,
                a + 100.5 - TURN - 0.35,
                a + 105.8 - TURN + 0.35,
            ),
            cut=True,
        )
        hdeg = math.degrees(1.15 / R_PIN)
        ndeg = math.degrees(1.05 / R_PIN)
        mouth = math.degrees(1.24 / R_PIN)
        stem_i, stem_o = (4.430, 5.570) if rotor_worst else (4.425, 5.575)
        stem = sector(stem_i, stem_o, -1.50, -0.340 + tip_advance, a - ndeg, a + ndeg)
        mushroom = sector(
            stem_i if single_shoulder else 4.225,
            5.769 if rotor_worst else 5.775,
            -0.350 + tip_advance,
            -0.025 + tip_advance - (0.006 if rotor_worst else 0.0),
            a - hdeg,
            a + hdeg,
        )
        tray = combine(combine(tray, stem), mushroom)
        if outer_wing:
            tray = combine(
                tray,
                shoulder_radius(
                    stem_o,
                    -1.425,
                    a - ndeg,
                    2 * ndeg,
                    0.140 if rotor_worst else 0.150,
                    1,
                ),
            )
            tray = combine(
                tray,
                shoulder_radius(
                    stem_i,
                    -1.425 if end_blends else -1.440,
                    a - ndeg,
                    2 * ndeg,
                    (0.140 if rotor_worst else 0.150)
                    if end_blends
                    else (0.110 if rotor_worst else 0.120),
                    -1,
                ),
            )
            if end_blends:
                tray = rounded_stem_ends(
                    tray, stem_i, stem_o, a, ndeg, 0.140 if rotor_worst else 0.150
                )
            face = combine(
                face,
                sector(5.40, 5.82, -0.745, -0.465, a - 15.0, a + TURN + 16.0),
                cut=True,
            )
        track_inner = 4.225 if single_shoulder else 4.375
        face = combine(
            face,
            sector(
                track_inner, 5.625, -0.725, 0.02, a - ndeg - 0.8, a + TURN + ndeg + 0.8
            ),
            cut=True,
        )
        face = combine(
            face, sector(4.16, 5.84, -0.725, 0.02, a - mouth, a + mouth), cut=True
        )
        entry = a + 60.0
        face = combine(
            face,
            sector(
                track_inner,
                5.625,
                -0.725,
                0.02,
                entry - TURN - ndeg - 0.8,
                entry + ndeg + 0.8,
            ),
            cut=True,
        )
        face = combine(
            face,
            sector(4.16, 5.84, -0.725, 0.02, entry - mouth, entry + mouth),
            cut=True,
        )
        # The ruled entry surface lets the approaching T head centre before the straight bore.
        entry_tool = BRepOffsetAPI_ThruSections(True, True, 1e-7)
        for z, delta in ((-0.16, 0.0), (0.002, 0.162)):
            sweep = math.degrees(delta / 4.16)
            corners = [
                (r, deg)
                for r, angle0, angle1 in (
                    (4.16 - delta, entry - mouth - sweep, entry + mouth + sweep),
                    (5.84 + delta, entry + mouth + sweep, entry - mouth - sweep),
                )
                for deg in np.linspace(angle0, angle1, 17)
            ]
            wire = BRepBuilderAPI_MakePolygon()
            for r, deg in corners:
                wire.Add(gp_Pnt(*xy(r, deg), z))
            wire.Close()
            entry_tool.AddWire(wire.Wire())
        entry_tool.Build()
        face = combine(face, entry_tool.Shape(), cut=True)
        theta = a + 98.0
        ctr = xy(4.28, theta)
        # The stationary straight guide transfers twist directly to the opposite receiver body.
        face = combine(face, disk(0.375, -0.725, 0.02, ctr), cut=True)
        receiver = xy(4.28, a + 82.0)
        face = combine(face, disk(0.380, -0.725, 0.02, receiver), cut=True)
        face = combine(face, cone(receiver, 0.380, 0.5094, -0.16, 0.005), cut=True)
        foot = disk(0.455, -1.65, -1.545, ctr)
        key = combine(
            combine(foot, disk(0.345, -1.565, -0.19, ctr)),
            cone(ctr, 0.345, 0.17, -0.19, -0.008),
        )
        pieces[f"shear_dowel_{i}"] = (key, "plunger", "ti64")
        tray = combine(
            tray,
            lane(4.28, 0.475, -1.675, -1.52, theta - TURN - 9.0, theta + 0.5),
            cut=True,
        )
        tray = combine(
            tray,
            lane(4.28, 0.365, -1.55, -1.4, theta - TURN - 9.0, theta + 0.5),
            cut=True,
        )
        tray = combine(
            tray, disk(0.485, -1.675, -1.40, xy(4.28, theta - TURN - 9.0)), cut=True
        )
        face = combine(
            face, ramp_void(entry, root_shift, extra_depth, corner), cut=True
        )
    for i, a in enumerate(range(0, 360, 60), 1):
        center = xy(MAG_R, a)
        bore = disk(1.08, -1.50, 0.02, center)
        base = combine(base, bore, cut=True)
        face = combine(face, bore, cut=True)
        pieces[f"magnet_{i}_{'N' if i % 2 else 'S'}"] = (
            disk(1.0, -1.30, -0.30, center),
            "fixed",
            "ndfeb",
        )
    for i, a in enumerate(range(30, 390, 60), 1):
        # The plug ends flush to the intersecting guide relief. Its as-welded surface is dressed
        # before pins and magnets are installed.
        tool = disk(0.39, -0.86, 0.005, xy(3.33, a))
        if i % 2:
            arc = lane(3.33, 0.365, -0.93, 0.005, a - 13.0, a + 13.0)
            if inner_support:
                arc = combine(arc, lane(3.805, 0.235, -0.93, 0.005, a - 10.0, a + 13.0))
            for angle in (a - 30.0, a + 30.0):
                arc = combine(arc, disk(1.23, -0.95, 0.02, xy(MAG_R, angle)), cut=True)
            tool = combine(tool, arc)
        top = BRepAlgoAPI_Common(face, tool).Shape()
        root = BRepAlgoAPI_Common(base, tool).Shape()
        pieces[f"hub_plug_weld_{i}"] = (combine(top, root), "fixed", "ti64")
        face = combine(face, tool, cut=True)
        base = combine(base, tool, cut=True)
    # Reserve the fusion root below the plate. Welded plate metal above this interface
    # remains associated with the receiver, preserving the sheet as a single CAD part.
    root_band = ring(6.27, 6.49, -0.86, -0.71)
    base = combine(base, root_band, cut=True)
    pieces["rim_laser_weld"] = (root_band, "fixed", "ti64")
    pieces.update(
        {
            "back_body": (base, "fixed", "ti64"),
            "receiver_plate": (face, "fixed", "ti64"),
            "lift_rotor": (tray, "tray", "ti1023"),
        }
    )
    return pieces


def metrics(s):
    gs = GProp_GProps()
    BRepGProp.VolumeProperties_s(s, gs, True)
    return gs.Mass(), np.array(gs.CentreOfMass().Coord())


def eject_lift(deg):
    a = max(0.0, -deg)
    return math.radians(
        0.30 * max(0.0, min(a, 18.0) - 3.0)
        + 0.52 * max(0.0, min(a, 34.0) - 18.0)
        + 0.78 * max(0.0, min(a, 45.0) - 34.0)
    )


def poses():
    states = [
        ("Approach", 0.0, 0.0, 0.0, 3.0),
        ("PilotGuided", 0.50, 0.0, 30 * 0.50 / LIFT, 0.15),
        ("Captured", 0.0, 0.0, 0.0, 0.0),
        ("Inserted", LIFT, 0.0, 30.0, 0.0),
        ("Locked", LIFT, TURN, 30.0 + TURN, 0.0),
        (
            "LoadedLocked",
            LIFT + 0.130,
            TURN,
            30.0 + TURN,
            0.160 + TIP_ADVANCE - EXTRA_DEPTH,
        ),
        ("Released", 0.0, 0.0, 0.0, 0.0),
        ("Ejected", 0.0, 0.0, -45.0, eject_lift(-45.0) - 0.04),
        ("Withdrawn", 0.0, 0.0, 0.0, 3.0),
    ]
    return [
        {
            "name": name,
            "active_tray_dz_mm": lift,
            "active_tray_rot_deg": turn,
            "active_drive_rot_deg": drive,
            "ejector_lift_mm": eject_lift(-45.0) if name == "Ejected" else 0.0,
            "face_gap_mm": gap,
            "passive_clock_deg": 60.0,
            "passive_tray_dz_mm": 0.0,
            "passive_tray_rot_deg": 0.0,
        }
        for name, lift, turn, drive, gap in states
    ]


def main(only=None):
    if only is None:
        revised_tube()
    pieces = split_bodies()
    output = HERE / "Parts"
    output.mkdir(exist_ok=True)
    rows = []
    for name, (s, group, mat) in pieces.items():
        solids = TopExp_Explorer(s, TopAbs_SOLID)
        if not solids.More():
            raise ValueError(f"empty {name}")
        solid = solids.Current()
        solids.Next()
        if solids.More() or not BRepCheck_Analyzer(solid).IsValid():
            raise ValueError(f"invalid solid {name}")
        q = placed(solid, np.eye(3), np.array([0.0, 0.0, FACE]))
        v, c = metrics(q)
        if only is None or name in only:
            write_step(output / f"{name}.step", [q])
        rows.append([name, group, mat, v, *c])
    with (HERE / "geometry.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "part",
                "group",
                "material_basis",
                "volume_mm3",
                "com_x_mm",
                "com_y_mm",
                "com_z_pitch_mm",
            ]
        )
        w.writerows(rows)
    (HERE / "poses.json").write_text(
        json.dumps(poses(), indent=2) + "\n", encoding="utf-8"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--only", nargs="+")
    main(parser.parse_args().only)
