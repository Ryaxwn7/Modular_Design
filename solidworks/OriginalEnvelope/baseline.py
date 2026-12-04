"""Recompute the original per-link envelope and necessary packaging bounds, in mm."""
import hashlib
import itertools
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_VERTEX
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS


HERE = Path(__file__).resolve().parent
SWARM = HERE.parents[1] / "swarm-bots"
REFERENCE = SWARM / "assets/robots/tetrahedral/tetrahedral_4leg_20cm_2cm_700g.urdf"
SERVO = SWARM / "runs/mechanical_design_300g/vendor_inputs/cf12.step"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def vector(element, attribute):
    return np.array(element.get(attribute).split(), dtype=float)


def joint_pose(joint):
    origin = joint.find("origin")
    roll, pitch, yaw = vector(origin, "rpy")
    cr, cp, cy = np.cos([roll, pitch, yaw])
    sr, sp, sy = np.sin([roll, pitch, yaw])
    pose = np.eye(4)
    pose[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                    [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                    [-sp, cp*sr, cp*cr]]
    pose[:3, 3] = 1000 * vector(origin, "xyz")
    return pose


def branch_frames(model, sphere, upper_length, lower_length, radius):
    """Capture each frame, including rotation around the leg axis, in the URDF base."""
    frames = {}
    for leg in range(1, 5):
        prefix = f"leg_{leg}_"
        pose = np.eye(4)
        links = ["base_link", prefix+"upper", prefix+"lower", prefix+"dock_frame"]
        for i, (name, kind, axis) in enumerate([
            ("joint_1", "continuous", [0, 0, 1]),
            ("joint_2", "revolute", [0, 1, 0]),
            ("dock_frame_joint", "fixed", None)
        ]):
            joint = model.find(f"joint[@name='{prefix+name}']")
            assert joint.get("type") == kind
            assert joint.find("parent").get("link") == links[i]
            assert joint.find("child").get("link") == links[i+1]
            if axis is not None:
                np.testing.assert_array_equal(vector(joint.find("axis"), "xyz"), axis)
            pose = pose @ joint_pose(joint)
            frames[links[i+1]] = pose.tolist()
            collision = model.find(f"link[@name='{links[i+1]}']/collision")
            if kind == "fixed":
                assert collision is None
                continue
            height = [upper_length, lower_length][i]
            cylinder = collision.find("geometry/cylinder")
            np.testing.assert_allclose([1000*float(cylinder.get("length")), 1000*float(cylinder.get("radius"))],
                                       [height, radius], rtol=0, atol=1e-7)
            np.testing.assert_allclose(1000*vector(collision.find("origin"), "xyz"), [0, 0, height/2])
            np.testing.assert_array_equal(vector(collision.find("origin"), "rpy"), [0, 0, 0])
            if kind == "continuous":
                np.testing.assert_allclose(pose[:3, 3], sphere*pose[:3, 2], rtol=0, atol=1e-6)
    return frames


def witness(path):
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError(path)
    exp = TopExp_Explorer(reader.OneShape(), TopAbs_VERTEX)
    points = []
    while exp.More():
        points.append(BRep_Tool.Pnt_s(TopoDS.Vertex_s(exp.Current())).Coord())
        exp.Next()
    xyz = np.unique(points, axis=0)
    if not np.allclose(np.ptp(xyz, axis=0), [20, 34, 30.2], atol=.1):
        raise ValueError("Unexpected vendor geometry or units")
    extremes = xyz[np.argmax(xyz @ np.array(list(itertools.product((-1, 1), repeat=3))).T, axis=0)]
    centered = extremes - extremes.mean(axis=0)
    eigenvalues = np.linalg.eigvalsh(centered.T @ centered / len(extremes))
    # A cylinder axis through the centroid minimizes mean squared distance for its direction.
    # For any direction that mean is at least the sum of the two smallest eigenvalues.
    return {"vendor_sha256": sha(path), "extreme_points_mm": extremes.tolist(),
            "any_axis_containing_cylinder_diameter_lower_mm": 2 * math.sqrt(sum(eigenvalues[:2]))}


def main():
    model = ET.parse(REFERENCE).getroot()
    def geom(link):
        return model.find(f"link[@name='{link}']/collision/geometry")[0]
    def offset(joint):
        v = model.find(f"joint[@name='{joint}']/origin").get("xyz")
        return np.array(v.split(), dtype=float) * 1000
    sphere = float(geom("base_link").get("radius")) * 1000
    upper, lower = (geom("leg_1_" + link) for link in ("upper", "lower"))
    r = float(lower.get("radius")) * 1000
    l = float(lower.get("length")) * 1000
    yaw = offset("leg_1_joint_1")[2]
    pitch = yaw + offset("leg_1_joint_2")[2]
    dock = pitch + offset("leg_1_dock_frame_joint")[2]
    result = {
        "source": REFERENCE.relative_to(SWARM).as_posix(), "source_sha256": sha(REFERENCE),
        "links": len(model.findall("link")), "joints": len(model.findall("joint")),
        "collision_primitives": len(model.findall("link/collision")),
        "body_diameter_mm": 2*sphere, "leg_cylinder_diameter_mm": 2*r,
        "upper_length_mm": float(upper.get("length"))*1000, "lower_length_mm": l,
        "neutral_yaw_pitch_dock_radii_mm": [yaw, pitch, dock],
        "nominal_dock_center_diameter_mm": 2*dock,
        "neutral_collision_sphere_diameter_mm": 2*math.hypot(pitch+l, r),
        "swept_collision_sphere_diameter_mm": 2*(pitch+math.hypot(l, r)),
        "neutral_link_to_base_transforms_mm": branch_frames(
            model, sphere, float(upper.get("length"))*1000, l, r),
        "shoulder_tangent_model": {
            "sphere_radius_mm": sphere,
            "cylindrical_bridge_diameter_to_axial_gap_mm": {
                str(d): sphere - math.sqrt(sphere**2 - (d/2)**2) for d in (6, 10, 20)
            },
            "scope": "Ideal radial shoulder. Gap measured at the rim of a coaxial circular cross-section from the sphere to the tangent plane."
        },
        "servo": witness(SERVO),
        "battery_centered_rectangular_package": {
            "tattu650_nominal_diagonal_mm": math.hypot(57,31,12),
            "tattu650_design_diagonal_mm": math.hypot(62,33,14),
            "scope": "Complete pack inside the central sphere; excludes compartment walls and leads."
        }
    }
    (HERE/"baseline.json").write_text(json.dumps(result, indent=2)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
