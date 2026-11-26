"""Evaluate quasi-static joint loads from the detailed assembly mass ledger."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from swarmbots.design_analysis.kinematics import ForwardResult, forward
from swarmbots.design_analysis.model import RobotModel

GRAVITY_M_S2 = 9.80665


def mass_centers(report: dict, neutral: ForwardResult) -> dict[str, tuple[float, np.ndarray]]:
    """Recover each frame's mass and centroid in frame-local SI units."""
    frames = neutral.links | neutral.joints
    totals: dict[str, tuple[float, np.ndarray]] = {}
    for part in report["parts"]:
        frame = part["frame"]
        pose = frames[frame]
        weight = part["mass_g"] * 1e-3
        center = pose.rotation.T @ (np.asarray(part["world_center_mm"]) * 1e-3 - pose.position)
        mass, moment = totals.get(frame, (0., np.zeros(3)))
        totals[frame] = mass + weight, moment + weight * center
    return {name: (mass, moment / mass) for name, (mass, moment) in totals.items()}


def gravity_jacobian(robot: RobotModel, state: ForwardResult, masses: dict[str, tuple[float, np.ndarray]]) -> np.ndarray:
    """Map gravity acceleration to joint torque in the same leg/axis order as FK."""
    frames = state.links | state.joints
    centers = {name: frames[name].position + (frames[name].rotation @ local[:, None])[..., 0]
               for name, (_, local) in masses.items()}
    legs = []
    for leg, (yaw, pitch) in enumerate(zip(robot.active[::2], robot.active[1::2], strict=True)):
        jacobian = []
        for index, (joint, driven_frames) in enumerate(((yaw, (yaw.child, pitch.name, pitch.child)), (pitch, (pitch.child,)))):
            origin = state.joints[joint.name].position
            moment = sum((masses[name][0] * (centers[name] - origin) for name in driven_frames if name in masses),
                         start=np.zeros_like(origin))
            jacobian.append(np.cross(state.angular_jacobian[..., leg, :, index], moment))
        legs.append(np.stack(jacobian, axis=-1))
    return np.stack(legs, axis=-3)


def tripod_forces(feet: np.ndarray, center: np.ndarray, weight_n: float) -> tuple[np.ndarray, np.ndarray]:
    """Return downward gravity direction and vertical point reactions for a level support."""
    a, b, c = feet
    down = np.cross(b - a, c - a)
    down /= np.linalg.norm(down)
    if down @ (center - a) > 0:
        down = -down
    # Center = a + u(b-a) + v(c-a) + h*down. The reactions act opposite down.
    u, v, _ = np.linalg.solve(np.column_stack((b - a, c - a, down)), center - a)
    weights = np.array([1. - u - v, u, v])
    if weights.min() < -1e-9:
        raise ValueError("The center of mass projects outside the support triangle")
    return down, weight_n * weights


def neutral_tripods(neutral: ForwardResult, gravity: np.ndarray, mass_kg: float, center_m: np.ndarray) -> list[dict]:
    rows = []
    for raised in range(4):
        support = np.arange(4) != raised
        down, contact = tripod_forces(neutral.connectors.position[support], center_m, mass_kg * GRAVITY_M_S2)
        reactions = np.zeros(4)
        reactions[support] = contact
        foot_force = -reactions[:, None] * down
        torques = np.einsum("lji,lj->li", neutral.linear_jacobian, foot_force)
        torques += np.einsum("lji,j->li", gravity, GRAVITY_M_S2 * down)
        rows.append({"raised_leg": raised + 1, "gravity_direction": down.tolist(), "vertical_reaction_n": reactions.tolist(),
                     "joint_torques_nm": torques.tolist()})
    return rows


def attitude_envelope(robot: RobotModel, masses: dict[str, tuple[float, np.ndarray]], forces_n: dict[str, float]) -> dict:
    # All four legs here use the same Pitch limits. Yaw rotates the influence vectors about its axis,
    # and leaves their norms invariant. Check Pitch on a grid with a chord allowance between samples.
    limits = [joint.limits for joint in robot.active[1::2]]
    if len(set(limits)) != 1:
        raise ValueError("The four Pitch joints must share the same limits")
    lower, upper = limits[0]
    pitch_rad = np.linspace(lower, upper, int(np.ceil(np.rad2deg(upper - lower))) + 1)
    angles = np.zeros((len(pitch_rad), len(robot.active)))
    angles[:, 1::2] = pitch_rad[:, None]
    state = forward(robot, angles)
    foot_lever = np.linalg.norm(state.linear_jacobian, axis=-2)
    mass_lever = np.linalg.norm(gravity_jacobian(robot, state, masses), axis=-2)
    max_chord_ratio = 2 * np.sin(np.max(np.diff(pitch_rad)) / 4)
    rows = {}
    for case, force in forces_n.items():
        torques = foot_lever * force + mass_lever * GRAVITY_M_S2
        peak = torques.max(axis=0)
        bound = peak.copy()
        # Yaw error comes from the portion of the mass and foot that rotates with Pitch. Pitch
        # columns rotate as a rigid group about that joint, so their norms are constant.
        bound[:, 0] += max_chord_ratio * torques[0, :, 1]
        rows[case] = {"foot_force_n": force, "max_sample_torque_nm_by_leg": peak.tolist(),
                      "continuous_upper_nm_by_leg": bound.tolist(),
                      "pitch_deg_at_max_yaw_sample_by_leg": np.rad2deg(pitch_rad[np.argmax(torques[..., 0], axis=0)]).tolist(),
                      "continuous_upper_nm_by_axis": bound.max(axis=0).tolist()}
    return rows


def evaluate(robot: RobotModel, assembly: dict, reference_foot_force_n: float) -> dict:
    neutral = forward(robot, np.zeros(len(robot.active)))
    masses = mass_centers(assembly, neutral)
    mass_kg = sum(kilograms for kilograms, _ in masses.values())
    if not np.isclose(mass_kg * 1000, assembly["mass_g"], rtol=0, atol=1e-6):
        raise ValueError("Component masses differ from the assembled mass")
    weight = mass_kg * GRAVITY_M_S2
    gravity = gravity_jacobian(robot, neutral, masses)
    tripods = neutral_tripods(neutral, gravity, mass_kg, np.asarray(assembly["neutral_com_mm"]) * 1e-3)
    return {"mass_kg": mass_kg, "neutral_tripods": tripods,
            "neutral_tripod_peak_nm_by_axis": np.abs([r["joint_torques_nm"] for r in tripods]).max(axis=(0, 1)).tolist(),
            "independent_foot_force_and_gravity": attitude_envelope(robot, masses, {
                "gravity_only": 0., "full_weight_single_foot": weight, "1p5x_weight_single_foot": 1.5 * weight,
                "2x_weight_single_foot": 2 * weight, "foot_datum_screen": reference_foot_force_n,
            })}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--mass-budget", type=Path, required=True)
    parser.add_argument("--foot-datum-report", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    sources = {name: getattr(args, name).read_bytes() for name in ("urdf", "mass_budget", "foot_datum_report")}
    robot = RobotModel(sources["urdf"])
    budget = json.loads(sources["mass_budget"])
    datum = json.loads(sources["foot_datum_report"])
    force_n = datum["design"]["external_force_assumption_n"]
    report = {"input_sha256": {name: hashlib.sha256(data).hexdigest() for name, data in sources.items()},
              "axis_order": ["yaw", "pitch"], "variants": {name: evaluate(robot, budget[name], force_n)
                                                               for name in ("nylon", "aluminum")}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
