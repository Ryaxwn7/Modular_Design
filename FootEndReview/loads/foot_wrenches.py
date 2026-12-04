"""Neutral CF12 B port wrenches; no joint actuator capacity or weld impulse assumed."""

from pathlib import Path
import csv
import json
import sys
import xml.etree.ElementTree as ET

import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
CF = ROOT / "solidworks/CF12Compact"
sys.path.insert(0, str(CF))
from layout import FRAMES, rz

G = 9.80665
rows = list(csv.DictReader((CF / "mass_budget.csv").open()))
rows = [row for row in rows if row["option"] == "B"]
weight = np.array([float(row["mass_g"]) * 0.001 for row in rows])
points = [[float(row[k + "_mm"]) for k in "xyz"] for row in rows]
base_mass = weight.sum()
base_com = np.average(points, weights=weight, axis=0)
summary = next(
    row
    for row in csv.DictReader((CF / "mass_summary.csv").open())
    if row["option"] == "B"
)
face = float(summary["neutral_face_radius_mm"])
assert abs(1000 * base_mass - float(summary["budget_g"])) < 0.0001


# With four identical changes at equivalent leg-local positions, symmetry cancels their first moment
# only for on-axis changes. Supply actual net first moment if asymmetric.
def build_case(edges):
    poses = [(np.eye(3), np.zeros(3))]
    cuts = []
    for parent, port, peer in edges:
        rot, center = poses[parent]
        f = rot @ FRAMES[port - 1]
        p = center + f[:, 2] * face
        r = f @ rz(60) @ np.diag([1.0, -1.0, -1.0]) @ FRAMES[peer - 1].T
        t = p - r @ FRAMES[peer - 1][:, 2] * face
        assert np.allclose(p, t + r @ FRAMES[peer - 1][:, 2] * face)
        poses.append((r, t))
        cuts.append((f, p))
    return poses, cuts


def subtree(edges, cut):
    members = {cut + 1}
    for child, (parent, _, _) in enumerate(edges, start=1):
        if parent in members:
            members.add(child)
    return sorted(members)


def write(name, rows):
    with (OUT / name).open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def envelope(mass, com):
    scenarios = {
        "two": [(0, 1, 1)],
        "three_chain": [(0, 1, 1), (1, 2, 1)],
        "four_chain": [(0, 1, 1), (1, 2, 1), (2, 2, 1)],
        "branched": [(0, 1, 1), (1, 2, 1), (1, 3, 1)],
        "terminal_payload_100g": [(0, 1, 1)],
    }
    records = []
    simultaneous = []
    for name, edges in scenarios.items():
        poses, cuts = build_case(edges)
        centers = [t + r @ com for r, t in poses]
        if name == "two":
            # SolidWorks XML transform stores axes by rows and position in metres.
            peer = ET.parse(CF / "full_layout.xml").find(
                ".//assembly[@name='CC_B_Pair']"
            )
            if peer is None:
                peer = next(
                    a
                    for a in ET.parse(CF / "full_layout.xml").iter("assembly")
                    if a.get("name", "").endswith("B_Pair")
                )
            pose = np.fromstring(peer.find(".//at[@cfg='Face']").text, sep=" ")
            assert np.allclose(poses[1][0], pose[:9].reshape(3, 3).T) and np.allclose(
                poses[1][1], pose[9:12] * 1000
            )
        for cut, (frame, origin) in enumerate(cuts):
            members = subtree(edges, cut)
            downstream_mass = mass * len(members)
            first = sum(mass * (centers[i] - origin) for i in members)
            if name.startswith("terminal_payload"):
                downstream_mass += 0.1
                first += 0.1 * (poses[-1][1] - origin)
            a = frame.T @ first
            skew = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            _, bend, vt = np.linalg.svd(skew[:2, :], full_matrices=False)
            for factor in [1.0, 1.5]:
                g = G * factor
                records.append(
                    dict(
                        case=name,
                        cut=cut + 1,
                        modules_downstream=len(members),
                        gravity_factor=factor,
                        tension_N=g * downstream_mass,
                        shear_N=g * downstream_mass,
                        bending_Nmm=g * bend[0],
                        torsion_Nmm=g * np.linalg.norm(skew[2]),
                    )
                )
                for label, direction in [
                    ("max_bending", vt[0]),
                    ("local_axial", [0, 0, 1]),
                    ("local_transverse", [1, 0, 0]),
                ]:
                    d = np.array(direction)
                    wrench = np.r_[downstream_mass * g * d, g * skew @ d]
                    simultaneous.append(
                        dict(
                            case=name,
                            cut=cut + 1,
                            factor=factor,
                            direction=label,
                            **dict(
                                zip(
                                    (
                                        "Fx_N",
                                        "Fy_N",
                                        "Fz_N",
                                        "Mx_Nmm",
                                        "My_Nmm",
                                        "Mz_Nmm",
                                    ),
                                    wrench,
                                )
                            ),
                        )
                    )
    write("collective_envelope.csv", records)
    write("simultaneous_wrenches.csv", simultaneous)
    return records


def impact(mass):
    # Normal relative contact speed measured immediately before impact.
    # The effective mass of a commanded robot depends on its fixture and servo impedance.
    records = []
    for fixture, meff in [
        ("one_translating_against_fixed", mass),
        ("two_equal_free_translating", mass / 2),
    ]:
        for speed in [10, 30, 50, 100]:
            e = 0.5 * meff * (speed / 1000) ** 2 * 1000  # N mm
            for travel in [0.05, 0.2, 0.5]:
                records.append(
                    dict(
                        fixture=fixture,
                        m_eff_kg=meff,
                        contact_speed_mm_s=speed,
                        arrest_mm=travel,
                        kinetic_Nmm=e,
                        mean_additional_N=e / travel,
                        linear_spring_peak_additional_N=2 * e / travel,
                    )
                )
    write("impact_sensitivity.csv", records)


def transport(mass, com):
    """Externally guided two-robot bench; both bodies translate together without rotating."""
    poses, cuts = build_case([(0, 1, 1)])
    frame, origin = cuts[0]
    rotation, translation = poses[1]
    arm = frame.T @ (translation + rotation @ com - origin)
    duration, stroke = 0.25, 0.01
    # Add both analytic extrema of d2/dt2 smoothstep to the output grid.
    phases = np.unique(
        np.r_[np.linspace(0, 1, 101), (3 - np.sqrt(3)) / 6, (3 + np.sqrt(3)) / 6]
    )
    records = []
    for phase in phases:
        disp = stroke * (10 * phase**3 - 15 * phase**4 + 6 * phase**5)
        speed = stroke / duration * (30 * phase**2 - 60 * phase**3 + 30 * phase**4)
        accel = stroke / duration**2 * (60 * phase - 180 * phase**2 + 120 * phase**3)
        # Local gravity +Z pulls the hanging peer away. Fixture commands travel along +X.
        force = mass * np.array([-accel, 0, G])
        moment = np.cross(arm, force)
        records.append(
            dict(
                time_s=phase * duration,
                travel_mm=disp * 1000,
                speed_mm_s=speed * 1000,
                accel_m_s2=accel,
                **dict(
                    zip(
                        ("Fx_N", "Fy_N", "Fz_N", "Mx_Nmm", "My_Nmm", "Mz_Nmm"),
                        np.r_[force, moment],
                    )
                ),
                bend_Nmm=np.linalg.norm(moment[:2]),
            )
        )
    assert abs(records[0]["speed_mm_s"]) + abs(records[-1]["speed_mm_s"]) < 1e-8
    assert np.isclose(records[-1]["travel_mm"], 10.0)
    write("guided_pair_motion.csv", records)


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--added-mass-g", type=float, default=0, help="total change for four feet"
    )
    ap.add_argument("--added-first-moment-gmm", type=float, nargs=3, default=[0, 0, 0])
    args = ap.parse_args()
    mass = base_mass + args.added_mass_g * 0.001
    com = (base_mass * base_com + 0.001 * np.array(args.added_first_moment_gmm)) / mass
    results = envelope(mass, com)
    impact(mass)
    transport(mass, com)
    (OUT / "basis.json").write_text(
        json.dumps(
            dict(
                reference_mass_kg=base_mass,
                analysis_mass_kg=mass,
                com_mm=com.tolist(),
                port_radius_mm=face,
                edges="neutral, 60 deg clock, each non-root attached by port 1",
            ),
            indent=2,
        )
    )
    print([r for r in results if r["cut"] == 1 and r["gravity_factor"] == 1.5])
