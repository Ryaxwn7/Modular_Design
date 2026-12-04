"""Check a coaxial CF12-6 on the original neutral Pitch axis against all nine primitives."""
import json
import math
import numpy as np

from baseline import HERE


def outside_distance(points, reference, frames):
    """Distance in mm to the closed union in the straight-leg neutral pose."""
    nearest = np.maximum(0, np.linalg.norm(points, axis=-1) - reference["body_diameter_mm"]/2)
    radius = reference["leg_cylinder_diameter_mm"]/2
    length = reference["upper_length_mm"] + reference["lower_length_mm"]
    for leg in range(1, 5):
        upper = frames[f"leg_{leg}_upper"]
        delta = points - upper[:3, 3]
        axis = upper[:3, 2]
        axial = delta @ axis
        radial = np.linalg.norm(delta - axial[..., None]*axis, axis=-1)
        end_gap = np.maximum(0, np.maximum(-axial, axial-length))
        distance = np.hypot(np.maximum(radial-radius, 0), end_gap)
        nearest = np.minimum(nearest, distance)
    return nearest


def main():
    reference = json.loads((HERE/"baseline.json").read_text(encoding="utf-8"))
    vertices = np.asarray(reference["servo"]["extreme_points_mm"])
    frames = {name: np.asarray(matrix) for name, matrix in reference["neutral_link_to_base_transforms_mm"].items()}
    for leg in range(1, 5):
        upper, lower = (frames[f"leg_{leg}_{name}"] for name in ("upper", "lower"))
        np.testing.assert_allclose(lower[:3, :3], upper[:3, :3], atol=1e-9)
        np.testing.assert_allclose(lower[:3, 3]-upper[:3, 3], reference["upper_length_mm"]*upper[:3, 2])
    pivot = frames["leg_1_lower"]
    # This is the vendor Z-to-joint-Y transform used in the previous native Pitch mount.
    vendor_to_joint = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
    step = 0.25
    phases = np.arange(0, 360, step)
    angles = np.deg2rad(phases)
    offsets = np.arange(-30, 30+step, step)
    sample_best = math.inf
    result = {}
    for sign in (1, -1):
        flip = np.diag([1, sign, sign])
        for index, angle in enumerate(angles):
            c, s = math.cos(angle), math.sin(angle)
            spin = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            local = vertices @ (flip @ vendor_to_joint @ spin).T
            points = (local @ pivot[:3, :3].T + pivot[:3, 3]
                      + offsets[:, None, None]*pivot[:3, 1])
            distance = outside_distance(points, reference, frames)
            max_distances = distance.max(axis=1)
            best_index = int(max_distances.argmin())
            if max_distances[best_index] < sample_best:
                sample_best = float(max_distances[best_index])
                worst = int(distance[best_index].argmax())
                result = {"output_axis_sign": sign, "mount_phase_deg": float(phases[index]),
                          "axial_offset_mm": float(offsets[best_index]),
                          "witness_base_xyz_mm": points[best_index, worst].tolist()}
    # Distance to a closed set is 1-Lipschitz. A vertex's axial and angular
    # displacements are perpendicular, so this bounds the excursion to a grid point.
    radial = np.linalg.norm(vertices[:, :2], axis=1).max()
    discretization = math.hypot(step/2, 2*radial*math.sin(math.radians(step/4)))
    # Beyond the axial search interval, one witness is still farther out along
    # the Pitch axis. The other three legs stay behind the leg-1 shoulder plane.
    shoulder_axis, pitch_axis = pivot[:3, 2], pivot[:3, 1]
    np.testing.assert_allclose(pivot[:3, 3] @ pitch_axis, 0, atol=1e-8)
    leg_radius = reference["leg_cylinder_diameter_mm"]/2
    leg_length = reference["upper_length_mm"] + reference["lower_length_mm"]
    far_leg_end = []
    for leg in (2, 3, 4):
        upper = frames[f"leg_{leg}_upper"]
        cosine = upper[:3, 2] @ shoulder_axis
        far_leg_end.append(upper[:3, 3] @ shoulder_axis + max(0, leg_length*cosine)
                           + leg_radius*math.sqrt(1-cosine**2))
    toward_far_end = min(vertices[:, 2].max(), -vertices[:, 2].min())
    far_abs_y = offsets.max() + toward_far_end
    far_offset_lower = min(far_abs_y-reference["body_diameter_mm"]/2, far_abs_y-leg_radius,
                           pivot[:3, 3] @ shoulder_axis-radial-max(far_leg_end))
    result.update({
        "vendor_sha256": reference["servo"]["vendor_sha256"],
        "scope": "Leg 1 coaxial Pitch, neutral pose, either output sense, all azimuths and axial translations. Eight actual STEP points; mounts and wiring excluded.",
        "grid_phase_step_deg": step,
        "grid_axial_step_mm": step,
        "best_grid_max_witness_distance_to_union_mm": sample_best,
        "grid_to_continuous_error_bound_mm": discretization,
        "offset_beyond_30mm_protrusion_lower_bound_mm": far_offset_lower,
        "continuous_minimum_protrusion_lower_bound_mm": min(sample_best-discretization, far_offset_lower),
    })
    (HERE/"pitch_fit.json").write_text(json.dumps(result, indent=2)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
