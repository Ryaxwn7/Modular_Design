"""Gravity work available to leave the zero-tension lock detent from rest (N mm)."""

import argparse
import csv
import json
from math import asin, cos, degrees, hypot, radians, sin, sqrt
from pathlib import Path

HERE = Path(__file__).resolve().parent
G = 9.80665e-3  # N per gram


def moment_and_mass(parts, center):
    mass = sum(float(p["mass_g"]) for p in parts)
    moment = [sum(float(p["mass_g"]) * (float(p[key]) - offset) for p in parts)
              for key, offset in zip(("com_x_mm", "com_y_mm"), center)]
    return hypot(*moment), mass


def run(head_mass=HERE.parent/"Loads/head_mass.csv",output=HERE/"power_off_detent.csv",
        nominal_thickness=.090,minimum_thickness=.080,gears=None):
    if not 0 < minimum_thickness <= nominal_thickness <= .100:
        raise ValueError("The drive torque calculation bounds leaves up to 0.100 mm")
    with head_mass.open() as f:
        rows = list(csv.DictReader(f))
    cx, cy = 4.5 * cos(radians(12)), 4.5 * sin(radians(12))
    ratios=json.loads(gears.read_bytes()) if gears else dict(compound_per_cam=6,motor_pinion_per_cam=-18)
    shafts = dict(drive=(0, 0, 1), tray=(0, 0, 1), compound=(cx, cy, ratios["compound_per_cam"]),
                  pinion=(cx + 2.88 * cos(radians(45)), cy + 2.88 * sin(radians(45)), ratios["motor_pinion_per_cam"]))
    gm = float(next(r["mass_g"] for r in rows if r["part"] == "motor_0308_03B_envelope"))
    leaf = float(next(r["mass_g"] for r in rows if r["group"] == "detent_rest"))
    sliding = sum(float(r["mass_g"]) for r in rows if r["group"] in ("tray", "plunger"))
    result = []
    for name, E, wide, thick, span, rise in (
        ("nominal", 200000, .48, nominal_thickness, 2.40, .080),
        ("acceptance_lower_bound", 190000, .46, minimum_thickness, 2 * 5.94 * sin(radians(15)), .060),
    ):
        stiffness = E * wide * thick**3 / (4 * span**3)
        rim = sqrt(.29**2 - (.29 - rise)**2)
        escape = 2 * asin(rim/(2 * 5.94))
        barrier = stiffness * rise**2 / 2
        rotation_work = 0.
        for group, (x, y, ratio) in shafts.items():
            first, mass = moment_and_mass([r for r in rows if r["group"] == group], (x, y))
            # Bound the mass centre displacement by its chord; do not depend on
            # the actual orientation of the hanging complete module.
            rotation_work += G * (first + .025 * mass) * 2 * sin(abs(ratio) * escape / 2)
        # Bound the largest axial motion permitted by either side of the last
        # 5 degrees of the follower groove, and permit the whole free float.
        max_slope = .70/radians(30) + .145/radians(3)
        axial_work = G * sliding * (max_slope * escape + .130)
        leaf_work = G * leaf * rise
        # For the sealed motor and all planetary stages, the sum of mass times
        # radial mass-centre eccentricity bounds the total potential change,
        # irrespective of their individual phase or the number of revolutions.
        other = rotation_work + axial_work + leaf_work
        max_unbalance = (barrier - other) / (2 * G)
        allowed_mean = max_unbalance / gm
        assumed_internal = G * 2 * gm * .020
        work = other + assumed_internal
        result.append([name, stiffness, rise, degrees(escape), barrier,
                       rotation_work, axial_work, leaf_work, max_unbalance, allowed_mean,
                       assumed_internal, work, barrier/work, barrier-work,thick])
    with output.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow("case stiffness_N_per_mm useful_rise_mm escape_deg spring_energy_Nmm "
                        "external_rotors_gravity_Nmm slider_gravity_Nmm leaf_gravity_Nmm "
                        "max_internal_unbalance_g_mm max_equivalent_eccentricity_mm_for_entire_gearmotor "
                        "internal_gravity_at_0p020mm_Nmm total_gravity_work_Nmm energy_ratio energy_remaining_Nmm thickness_mm".split())
        writer.writerows(result)
    for row in result:
        print(row[0], "energy ratio", row[12], "allowable equivalent eccentricity mm", row[9])


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--head-mass",type=Path,default=HERE.parent/"Loads/head_mass.csv")
    parser.add_argument("--output",type=Path,default=HERE/"power_off_detent.csv")
    parser.add_argument("--nominal-thickness",type=float,default=.090)
    parser.add_argument("--minimum-thickness",type=float,default=.080)
    parser.add_argument("--gears",type=Path)
    args=parser.parse_args()
    run(args.head_mass,args.output,args.nominal_thickness,args.minimum_thickness,args.gears)
