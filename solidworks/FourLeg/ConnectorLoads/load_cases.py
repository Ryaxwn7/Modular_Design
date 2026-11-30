"""Evaluate R18 docking-interface demands in the foot's local axes (N, mm, MPa)."""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
from itertools import product

import numpy as np

from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel


HERE = Path(__file__).resolve().parent
RUNS = HERE.parents[2] / "swarm-bots/runs/mechanical_design_300g"
GRAVITY = 9.80665
AXES = np.eye(3)
ZERO = np.zeros(3)


@dataclass(frozen=True)
class Section:
    width: float
    root_to_face: np.ndarray

    def response(self, force: np.ndarray, face_moment: np.ndarray) -> dict[str, float]:
        mx, my, mz = face_moment + np.cross(self.root_to_face, force)
        a = self.width
        direct = force[2] / a**2
        bending = 6 * (abs(mx) + abs(my)) / a**3
        return {
            "root_mx_nmm": mx, "root_my_nmm": my, "root_mz_nmm": mz,
            "root_normal_min_mpa": direct - bending,
            "root_normal_max_mpa": direct + bending,
            "root_transverse_shear_bound_mpa": 1.5 * np.linalg.norm(force[:2]) / a**2,
            "root_torsion_shear_peak_mpa": abs(mz) / (.208 * a**3),
        }


def table(path: Path, rows: list[dict]) -> None:
    with path.open("w", newline="", encoding="utf-8") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def fields(prefix: str, v: np.ndarray, unit: str) -> dict[str, float]:
    return {f"{prefix}{k}_{unit}": float(value) for k, value in zip("xyz", v, strict=True)}


def change_chassis(mass_kg: float, com_mm: np.ndarray, old_volume: float, old_com: np.ndarray,
                   new_volume: float, new_com: np.ndarray, kg_per_mm3: float) -> tuple[float, np.ndarray]:
    mass = mass_kg + kg_per_mm3 * (new_volume - old_volume)
    first_moment = mass_kg * com_mm + kg_per_mm3 * (new_volume * new_com - old_volume * old_com)
    return mass, first_moment / mass


def input_data() -> tuple:
    files = {
        "urdf": RUNS / "generate/robot.urdf",
        "mass_budget": RUNS / "r21_mass_budget/r21_mass_budget.json",
        "foot_datum_report": RUNS / "r18_foot_datum/r18_foot_datum.json",
        "joint_load_report": RUNS / "r22_joint_loads/r22_joint_loads.json",
        "foot_step": RUNS / "r18_foot_datum/r18_datum_foot.step",
        "chassis_relief": HERE.parent / "Verification/chassis_relief.json",
        "native_chassis_revision": HERE.parent / "Verification/chassis_revision.csv",
        "chassis_mass_ledger": RUNS / "r21_mass_budget/r21_first_article_weighing.csv",
    }
    hashes = {k: hashlib.sha256(p.read_bytes()).hexdigest() for k, p in files.items()}
    joint = json.loads(files["joint_load_report"].read_bytes())
    if any(joint["input_sha256"][k] != hashes[k] for k in joint["input_sha256"]):
        raise ValueError("R22 inputs differ from the CAD mass/geometry baseline")
    report = json.loads(files["foot_datum_report"].read_bytes())["design"]
    # R18 lower tube and the mating square key share the (-2.00, -3.25) axis.
    section = Section(report["key_width_mm"], np.array([2., 3.25, report["pad_extrusion_mm"]]))
    baseline = json.loads(files["mass_budget"].read_bytes())["aluminum"]
    mass = baseline["mass_g"] * .001
    if not np.isclose(mass, joint["variants"]["aluminum"]["mass_kg"], rtol=0, atol=1e-10):
        raise ValueError("R21 and R22 mass budgets disagree")
    with files["chassis_mass_ledger"].open(encoding="utf-8-sig") as ledger:
        frame, = (row for row in csv.DictReader(ledger) if row["part"] == "chassis")
    if not frame["basis_aluminum"].startswith("CAD volume, ") or not frame["basis_aluminum"].endswith(" g/cm³"):
        raise ValueError("Unexpected frame density basis in R21 mass ledger")
    density_g_cm3 = float(frame["basis_aluminum"].split(", ")[1].split()[0])
    relief = json.loads(files["chassis_relief"].read_bytes())
    with files["native_chassis_revision"].open(encoding="utf-8-sig") as native:
        volumes = {r["native_revision"]: float(r["volume_mm3"]) for r in csv.DictReader(native)}
    native_loss = volumes["Baseline"] - volumes["Revised"]
    mass, com = change_chassis(mass, np.array(baseline["neutral_com_mm"]),
                               relief["original_mm3"], np.array(relief["original_centroid_mm"]),
                               relief["modified_mm3"], np.array(relief["modified_centroid_mm"]),
                               density_g_cm3 * 1e-6)
    metadata = {"input_sha256": hashes, "r21_aluminum_mass_g": baseline["mass_g"],
                "r21_neutral_com_mm": baseline["neutral_com_mm"],
                "chassis_density_g_cm3": density_g_cm3,
                "chassis_removed_mm3": relief["removed_mm3"],
                "native_chassis_removed_mm3": native_loss,
                "native_minus_occt_mass_loss_g": (native_loss - relief["removed_mm3"]) * density_g_cm3 * .001,
                "chassis_delta_g": (relief["modified_mm3"] - relief["original_mm3"]) * density_g_cm3 * .001,
                "updated_neutral_com_mm": com.tolist()}
    robot = RobotModel(files["urdf"].read_bytes())
    pose = forward(robot, np.zeros(len(robot.active))).connectors
    ports = np.repeat(np.eye(4)[None, :, :], len(robot.docks), axis=0)
    ports[:, :3, 3] = pose.position * 1000
    ports[:, :3, :3] = pose.rotation
    return section, mass, com, ports, report, metadata


def docked_modules(ports: np.ndarray, entry: int, links: list[tuple[int, int]]) -> list[np.ndarray]:
    """Rigid zero-joint modules; each child arrives on its own port 1, clocked by Rx(pi)."""
    poses = [np.linalg.inv(ports[entry])]
    opposed = np.diag([1., -1., -1., 1.])
    for parent, parent_port in links:
        poses.append(poses[parent] @ ports[parent_port] @ opposed @ np.linalg.inv(ports[0]))
    return poses


def demands(masses: list[float], centers: list[np.ndarray], effective_g: np.ndarray) -> tuple:
    body_forces = np.array(masses)[:, None] * effective_g
    return -body_forces.sum(axis=0), -np.cross(centers, body_forces).sum(axis=0)


def skew(r: np.ndarray) -> np.ndarray:
    x, y, z = r
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def orientation_limits(mass: float, com: np.ndarray, sec: Section, face_radius: float) -> dict[str, float]:
    """Independent maxima over the gravity sphere; each moment equals r cross F."""
    weight = mass * GRAVITY
    rho = np.linalg.norm(com[:2])
    # Maximise (|M_xy| + R Fz) over gravity direction before dividing by the ideal couple arm.
    pull_numerator = weight * np.hypot(com[2], rho + face_radius)
    root_op = skew(com + sec.root_to_face)
    corner_vectors = [
        AXES[2] / sec.width**2 + 6 * (x * root_op[0] + y * root_op[1]) / sec.width**3
        for x, y in product((-1., 1.), repeat=2)
    ]
    return {
        "total_mass_kg": mass, **fields("com_", com, "mm"),
        "max_face_tension_n": weight, "max_face_shear_n": weight,
        "max_face_bend_nmm": weight * np.linalg.norm(skew(com)[:2], ord=2),
        "max_face_torsion_nmm": weight * rho,
        "rim_lock_tension_lower_bound_n": max(weight, pull_numerator / (2*face_radius)),
        "center_lock_tension_lower_bound_n": max(weight, pull_numerator / face_radius),
        "tangential_force_sum_lower_bound_n": max(weight, weight * rho / face_radius),
        "max_root_abs_normal_mpa": weight * max(np.linalg.norm(v) for v in corner_vectors),
    }


def evaluate() -> tuple:
    section, mass, com, ports, report, metadata = input_data()
    rows, limits = [], []
    def record(name: str, kind: str, entry: int, condition: str, f: np.ndarray, m: np.ndarray) -> None:
        rows.append({"case": name, "category": kind, "port": entry, "condition": condition,
                     **fields("f", f, "n"), **fields("m", m, "nmm"),
                     "tension_n": max(0., f[2]), "compression_n": max(0., -f[2]),
                     "shear_n": np.linalg.norm(f[:2]), "bend_nmm": np.linalg.norm(m[:2]),
                     "torsion_nmm": abs(m[2]), **section.response(f, m)})

    f8 = report["external_force_assumption_n"]
    radius = report["reference_face_diameter_mm"] / 2
    for k, v in zip("xyz", AXES, strict=True):
        for sign, label in [(-1, "minus"), (1, "plus")]:
            record(f"bench_F{k}_{label}", "coupon", 0, "centered", sign*f8*v, ZERO)
            record(f"bench_M{k}_{label}", "coupon", 0, "pure_couple", ZERO, sign*f8*radius*v)
    for sign, label in [(-1, "minus"), (1, "plus")]:
        f = sign * f8 * np.array([1., 1., 1.]) / np.sqrt(3)
        record(f"bench_edge_{label}", "coupon", 0, "rim_x", f, np.cross([radius, 0., 0.], f))

    # A rooted free body: upstream module/fixture reacts at the cut; listed children are downstream.
    topologies = [
        ("LC04_two", [], 0.), ("LC05_three", [(0, 1)], 0.),
        ("LC05_four", [(0, 1), (1, 1)], 0.), ("LC05_branch", [(0, 1), (0, 2)], 0.),
        ("LC05_payload", [], .100),
    ]
    for name, links, payload_kg in topologies:
        for entry in range(4):
            # Use ports other than the entry port on the first downstream module.
            exits = [i for i in range(4) if i != entry]
            chosen = [(parent, exits[p - 1] if parent == 0 else p) for parent, p in links]
            poses = docked_modules(ports, entry, chosen)
            centers = [(pose @ np.r_[com, 1])[:3] for pose in poses]
            masses = [mass] * len(centers)
            if payload_kg:
                centers.append((poses[0] @ ports[exits[0]])[:3, 3])
                masses.append(payload_kg)
            center = np.average(centers, axis=0, weights=masses)
            limits.append({"case": name, "port": entry + 1,
                           **orientation_limits(sum(masses), center, section, radius)})
            for k, axis in zip("xyz", AXES, strict=True):
                for sign, label in [(-1, "minus"), (1, "plus")]:
                    f, m = demands(masses, centers, sign * GRAVITY * axis)
                    record(name, "gravity", entry+1, "gravity_"+k+"_"+label, f, m)
            if name == "LC04_two":
                # LC06 is prescribed rigid translation; constant coasting velocity adds no inertial load.
                for accel in (-.5, 0., .5):
                    f, m = demands(masses, centers, -GRAVITY * (AXES[2] + accel * AXES[0]))
                    record("LC06_translate", "inertia", entry+1, f"ax_{accel:+g}g", f, m)
    # Axial impact sensitivity: fixed target, one translating module, rising triangular force vs travel.
    for speed, stroke in product((.05, .10), (.25, .50)):
        peak = mass * speed**2 / (stroke * .001)
        record("impact_stop", "sensitivity", 0, f"{speed:g}mps_{stroke:g}mm",
               -peak * AXES[2], ZERO)
    return rows, limits, {**metadata, "aluminum_mass_kg": mass,
                          "face_to_key_section_mm": (-section.root_to_face).tolist(),
                          "section_side_mm": section.width, "gravity_m_s2": GRAVITY,
                          "coupon_shear_axial_n": f8, "coupon_couple_nmm": f8*radius}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=HERE)
    out = parser.parse_args().output
    out.mkdir(parents=True, exist_ok=True)
    rows, limits, metadata = evaluate()
    table(out / "load_cases.csv", rows)
    table(out / "gravity_envelopes.csv", limits)
    (out / "load_inputs.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    print(f"{len(rows)} signed load cases, {len(limits)} all-attitude envelopes")


if __name__ == "__main__":
    main()
