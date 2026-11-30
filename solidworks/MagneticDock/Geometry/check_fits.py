"""Worst-case dimensional screening for one assembled head. Values are proposed drawing allocations."""

import csv
import math
from itertools import product
from math import radians

import numpy as np
from build_heads import (
    EXTRA_DEPTH,
    FACE,
    HERE,
    LIFT,
    TIP_ADVANCE,
    TURN,
    metrics,
    placed,
    read_servo,
    sector,
    xy,
)
from check_stroke import interference
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common


def run():
    rows = []

    def check(name, nominal, loss, unit, criterion="positive residual"):
        result = nominal - loss
        if result <= 0:
            raise ValueError(f"{name} fails: {result}")
        rows.append([name, nominal, loss, result, unit, criterion])

    # Relative in-plane offset and roll after the registration sensor approves insertion.
    offset = 0.020
    roll = 0.16
    check("T head insertion radial", (0.065), 0.010 + offset, "mm")
    check(
        "T head insertion tangential at r=4.225",
        4.225 * 0.09 / 5,
        0.010 + offset + 4.225 * radians(roll),
        "mm",
    )
    check("T neck radial in track", 0.050, 0.010 + offset, "mm")
    # Form a simultaneous envelope after both tapered guides act, not independent maxima.
    check(
        "Stationary dowel, centred in receiver",
        (0.760 - 0.690) / 2,
        0.003 + 0.002 + 0.015 + 4.28 * radians(0.14),
        "mm",
    )
    check(
        "Head underside to terminal lip",
        LIFT - 0.025 + TIP_ADVANCE - 0.325 - 0.320 - EXTRA_DEPTH,
        0.004 + 0.004 + 0.006 + 0.003,
        "mm",
    )
    check(
        "Deployed T tip to opposing cavity floor",
        0.710 - (LIFT - 0.025 + TIP_ADVANCE),
        0.004 + 0.004 + 0.005,
        "mm",
    )
    check("Retracted head below face", 0.025 - TIP_ADVANCE, 0.003 + 0.003 + 0.002, "mm")
    check(
        "Reverse travel with gauged shoulder clearance",
        0.022,
        0.010 + 0.003 + 0.003,
        "mm",
        "assembled head shoulder gap measured under guide stop load",
    )
    check(
        "Load key minimum axial engagement",
        0.130 - 0.020,
        0.005 + 0.005 + 0.005 + 0.015,
        "mm",
    )
    check("Load key minimum flank width", 0.580, 0.040, "mm")
    check("Load-key phase, each side", 0.350, 0.100 + 0.060, "deg")
    check("Unloaded carrier passes below load keys", 0.020, 0.005 + 0.005 + 0.003, "mm")
    check(
        "Lead-in T mouth at R4.225",
        0.065 + 0.160,
        0.010 + 0.070 + 4.225 * radians(0.45),
        "mm",
    )
    check(
        "Dowel entry cone full shaft at mouth",
        0.5055 - 0.345,
        0.005 + 0.070 + 4.28 * radians(0.45),
        "mm",
    )
    check("Outer lip radial overlap", 5.775 - 5.625, 0.010 + offset, "mm")
    check(
        "Open inner side excludes axial bearing",
        4.425 - 4.225,
        0.010 + offset + 0.010,
        "mm",
    )
    inside_radius = 5.625
    engaged = inside_radius * (radians(TURN) + (1.15 - 1.24) / 5)
    check(
        "Terminal bearing length at smallest radius",
        engaged,
        0.02 + offset + inside_radius * radians(roll),
        "mm",
    )
    check("Magnet minimum diametral fit", 2.16 - 2.0, 0.10 + 0.015, "mm")
    check(
        "Magnet root seating clearance at max magnet thickness",
        1.50 - 0.30 - 1.0,
        0.05 + 0.10 + 0.02,
        "mm",
    )
    check(
        "Opposed pusher separation at nearest valid clock",
        0.90 - (0.750 + 0.630) / 2,
        0.015 + offset + (0.90 * radians(roll)),
        "mm",
    )
    check("Shear dowel guide radial play", (0.750 - 0.690) / 2, 0.005 + 0.008, "mm")
    # Bearing land at the final pose. Intersect each radial lip with the T-head footprint
    # in a 0.002 mm slice immediately inside the flat receiver land.
    face = placed(
        read_servo(HERE / "Parts/receiver_plate.step")[0],
        np.eye(3),
        np.array([0.0, 0.0, -FACE]),
    )
    bearing = []
    for radial, tangent, clock in product(
        (-0.020, 0.0, 0.020), (-0.020, 0.0, 0.020), (-0.16, 0.0, 0.16)
    ):
        a = 60.0 - TURN + clock
        v1 = xy(radial, a)
        v2 = xy(tangent, a + 90)
        offset = np.array([v1[0] + v2[0], v1[1] + v2[1], 0.0])
        for name, ri, ro in [("outer", 5.625, 5.775)]:
            h = math.degrees(1.15 / 5)
            prism = placed(
                sector(
                    ri, ro, -0.319 - EXTRA_DEPTH, -0.317 - EXTRA_DEPTH, a - h, a + h
                ),
                np.eye(3),
                offset,
            )
            patch = BRepAlgoAPI_Common(face, prism).Shape()
            area = metrics(patch)[0] / 0.002
            if area < 0.2:
                raise ValueError(f"Insufficient seated lip contact: {name}, {area}")
            bearing.append((name, radial, tangent, clock, area))
    with (HERE / "bearing_lands.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "lip",
                "radial_offset_mm",
                "tangent_offset_mm",
                "roll_deg",
                "bearing_area_mm2",
            ]
        )
        w.writerows(bearing)
    tube = read_servo(HERE / "ModifiedTube/lower_tube.step")[0]
    base = read_servo(HERE / "Parts/back_body.step")[0]
    volume = interference(tube, base)
    if volume > 1e-5:
        raise ValueError(f"Carbon tube clashes with key: {volume}")
    rows.append(
        [
            "Revised carbon tube / key positive intersection",
            volume,
            0,
            volume,
            "mm3",
            "zero interference",
        ]
    )
    with (HERE / "tolerance_stack.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "feature",
                "nominal_margin",
                "adverse_allowance",
                "worst_margin",
                "unit",
                "criterion",
            ]
        )
        w.writerows(rows)
    print(len(rows), "checks; tube volume", volume)


if __name__ == "__main__":
    run()
