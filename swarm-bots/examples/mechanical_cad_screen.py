"""Screen CF12-6 mounting envelopes against the tetrahedral URDF in millimeters."""

from __future__ import annotations

import argparse
import hashlib
import json
from itertools import combinations, product
from pathlib import Path

import numpy as np

from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel


def yaw_rotation(angle: np.ndarray) -> np.ndarray:
    cosine, sine = np.cos(angle), np.sin(angle)
    result = np.zeros((*angle.shape, 3, 3))
    result[..., 0, 0] = result[..., 1, 1] = cosine
    result[..., 1, 0] = sine
    result[..., 0, 1] = -sine
    result[..., 2, 2] = 1
    return result


def projected_gap(
    first: np.ndarray, first_axes: np.ndarray, first_half: np.ndarray,
    second: np.ndarray, second_axes: np.ndarray, second_half: np.ndarray,
) -> np.ndarray:
    """Largest signed separating-axis gap of two oriented boxes, with broadcast inputs."""
    first_axes, second_axes = np.broadcast_arrays(first_axes, second_axes)
    crossed = np.cross(first_axes[..., :, :, None], second_axes[..., :, None, :],
                       axisa=-3, axisb=-3, axisc=-3).reshape(*first_axes.shape[:-2], 3, 9)
    axes = np.concatenate((first_axes, second_axes, crossed), axis=-1)
    norms = np.linalg.norm(axes, axis=-2)
    projected = abs(np.einsum("...i,...ij->...j", second - first, axes))
    support = np.einsum("...i,...ij->...j", first_half, abs(first_axes.swapaxes(-1, -2) @ axes))
    support += np.einsum("...i,...ij->...j", second_half, abs(second_axes.swapaxes(-1, -2) @ axes))
    return np.where(norms > 1e-8, (projected - support) / np.maximum(norms, 1e-8), -np.inf).max(axis=-1)


def corner_radius(center: np.ndarray, rotation: np.ndarray, half: np.ndarray) -> float:
    corners = np.array(list(product((-1, 1), repeat=3))) * half
    locations = center[..., None, :] + corners @ rotation.swapaxes(-1, -2)
    return float(np.linalg.norm(locations, axis=-1).max())


def read_servo(path: Path) -> tuple[object, np.ndarray, np.ndarray]:
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_Reader

    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError(f"Failed to load STEP: {path}")
    servo = reader.OneShape()
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(servo, box, False, False)
    bounds = np.array(box.Get()).reshape(2, 3)
    return servo, bounds.mean(axis=0), (bounds[1] - bounds[0]) / 2


def export_assembly(path: Path, servo: object, transforms: list[tuple[np.ndarray, np.ndarray]]) -> None:
    from OCP.BRep import BRep_Builder
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
    from OCP.TopoDS import TopoDS_Compound
    from OCP.gp import gp_Trsf

    builder = BRep_Builder()
    assembly = TopoDS_Compound()
    builder.MakeCompound(assembly)
    for rotation, position in transforms:
        trsf = gp_Trsf()
        trsf.SetValues(*np.column_stack((rotation, position)).ravel())
        builder.Add(assembly, BRepBuilderAPI_Transform(servo, trsf, False).Shape())
    writer = STEPControl_Writer()
    writer.Transfer(assembly, STEPControl_AsIs)
    if writer.Write(str(path)) != IFSelect_RetDone:
        raise RuntimeError(f"Failed to write {path}")


def screen(step: Path, urdf: Path, output: Path) -> dict:
    servo, mid, half = read_servo(step)
    # The official CAD origin and Z axis coincide with the output shaft line.
    if not np.allclose([mid, half], [[0, -7.5, -7.8], [10, 17, 15.1]], atol=0.03):
        raise ValueError("Servo STEP origin or envelope differs from the reviewed CF12-6 assembly")
    robot = RobotModel(urdf.read_bytes())
    neutral = forward(robot, np.zeros(8))
    basis = np.stack([neutral.joints[joint.name].rotation for joint in robot.active[::2]])
    yaw_center = np.stack([neutral.joints[joint.name].position for joint in robot.active[::2]]) * 1000
    pitch_center = np.stack([neutral.joints[joint.name].position for joint in robot.active[1::2]]) * 1000

    # Identical transmission spacing and plane offset. Azimuth differs by fixed shoulder mount.
    azimuth = np.array([36.3, -148.2, -159.1, 87.5])
    center_distance = 30.0
    plane_offset = 4.0
    servo_top = mid[2] + half[2]
    fixed_axes = basis @ yaw_rotation(np.deg2rad(azimuth))
    fixed_origin = yaw_center + fixed_axes @ [0, -center_distance, plane_offset - servo_top]
    fixed = fixed_origin + fixed_axes @ mid
    direct = yaw_center + basis @ (mid - np.array([0, 0, servo_top]))
    # CAD source +Z is mapped to joint +Y; long body end points toward the foot.
    pitch_map = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
    step_deg = 5
    sample = yaw_rotation(np.deg2rad(np.arange(0, 360, step_deg)))
    pitch_axes = basis[:, None] @ sample @ pitch_map
    pitch_origin = pitch_center[:, None] - pitch_axes @ [0, 0, mid[2]]
    pitch = pitch_origin + pitch_axes @ mid
    # Box enclosing both proposed 24-tooth pulleys and the belt at the output plane.
    belt_half = np.array([8.8, 23.8, 2.0])
    belt = yaw_center + fixed_axes @ [0, -center_distance / 2, plane_offset]

    pitch_motion_margin = corner_radius(
        pitch - pitch_center[:, None], pitch_axes, half,
    ) * np.deg2rad(step_deg / 2)
    pairs = tuple(combinations(range(4), 2))

    def same_group(points: np.ndarray, axes: np.ndarray, extent: np.ndarray) -> float:
        return float(min(projected_gap(points[i], axes[i], extent, points[j], axes[j], extent) for i, j in pairs))

    def against_pitch(points: np.ndarray, axes: np.ndarray, extent: np.ndarray) -> float:
        return float(min(
            projected_gap(points[i], axes[i], extent, pitch[j], pitch_axes[j], half).min()
            for i, j in product(range(4), repeat=2)
        ))

    pitch_pair_gap = min(
        projected_gap(pitch[i, :, None], pitch_axes[i, :, None], half,
                      pitch[j, None], pitch_axes[j, None], half).min()
        for i, j in pairs
    )
    core_distances = np.linalg.norm(np.maximum(abs(np.einsum("...ji,...j->...i", fixed_axes, fixed)) - half, 0), axis=-1)
    result = {
        "step_sha256": hashlib.sha256(step.read_bytes()).hexdigest(), "urdf_sha256": robot.sha256,
        "servo_step_bounds_mm": [list(mid - half), list(mid + half)],
        "direct_yaw_minimum_case_axis_gap_mm": same_group(direct, basis, half),
        "yaw_azimuth_deg": azimuth.tolist(), "yaw_center_distance_mm": center_distance,
        "belt_plane_offset_mm": plane_offset, "yaw_step_deg": step_deg,
        "belt_envelope_half_extents_mm": belt_half.tolist(),
        "yaw_servo_origin_mm": fixed_origin.tolist(),
        "pitch_servo_origin_neutral_mm": pitch_origin[:, 0].tolist(),
        "yaw_to_yaw_lower_bound_mm": same_group(fixed, fixed_axes, half),
        "yaw_to_pitch_lower_bound_mm": against_pitch(fixed, fixed_axes, half) - pitch_motion_margin,
        "pitch_to_pitch_lower_bound_mm": float(pitch_pair_gap) - 2 * pitch_motion_margin,
        "belt_to_pitch_lower_bound_mm": against_pitch(belt, fixed_axes, belt_half) - pitch_motion_margin,
        "belt_to_belt_lower_bound_mm": same_group(belt, fixed_axes, belt_half),
        "belt_to_other_yaw_lower_bound_mm": float(min(
            projected_gap(belt[i], fixed_axes[i], belt_half, fixed[j], fixed_axes[j], half)
            for i, j in product(range(4), repeat=2) if i != j
        )),
        "pitch_to_core_sphere_lower_bound_mm": float(
            np.linalg.norm(np.maximum(
                abs(np.einsum("...ji,...j->...i", pitch_axes, pitch)) - half, 0,
            ), axis=-1).min() - pitch_motion_margin - 25.75
        ),
        "centered_sphere_radius_clear_of_fixed_yaw_mm": float(core_distances.min()),
        "maximum_yaw_servo_radius_mm": corner_radius(fixed, fixed_axes, half),
        "maximum_pitch_servo_radius_mm": corner_radius(pitch, pitch_axes, half) + pitch_motion_margin,
        "foot_radii_neutral_mm": (np.linalg.norm(neutral.connectors.position, axis=1) * 1000).tolist(),
        "model_coverage": "Eight servo STEP envelopes and four fixed belt envelopes. No fork, legs, housing, "
                          "wiring, battery, pulleys or bearing geometry is claimed by the STEP assembly.",
    }
    output.mkdir(parents=True, exist_ok=True)
    export_assembly(output / "cf12_offset_yaw_neutral.step", servo,
                    list(zip(fixed_axes, fixed_origin, strict=True))
                    + list(zip(pitch_axes[:, 0], pitch_origin[:, 0], strict=True)))
    (output / "clearance.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--servo-step", type=Path, required=True)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    screen(args.servo_step, args.urdf, args.output)


if __name__ == "__main__":
    main()
