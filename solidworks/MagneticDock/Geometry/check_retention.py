"""Verify that the loaded fixed keys stop the carrier in either torsional direction."""

import csv

import numpy as np
from build_heads import FACE, HERE, LIFT, TURN, placed, read_servo, rz
from check_stroke import interference


def check():
    def read_part(name):
        body = read_servo(HERE / "Parts" / (name + ".step"))[0]
        return placed(body, np.eye(3), np.array([0.0, 0.0, -FACE]))

    carrier = read_part("lift_rotor")
    plate = read_part("receiver_plate")
    records = []
    for floating in (0.0, 0.130):
        for offset in (-1.0, -0.36, -0.34, 0.0, 0.34, 0.36, 1.0):
            body = placed(
                carrier, rz(TURN + offset), np.array([0.0, 0.0, LIFT + floating])
            )
            volume = interference(body, plate)
            stop_expected = floating > 0 and abs(offset) > 0.35
            if (volume > 1.0e-6) != stop_expected:
                raise ValueError((floating, offset, volume, stop_expected))
            records.append((floating, offset, volume, stop_expected))
    with (HERE / "retention_stops.csv").open("w", newline="") as target:
        writer = csv.writer(target)
        writer.writerow(
            (
                "carrier_float_mm",
                "angle_relative_to_locked_deg",
                "forbidden_overlap_mm3",
                "positive_stop",
            )
        )
        writer.writerows(records)


if __name__ == "__main__":
    check()
