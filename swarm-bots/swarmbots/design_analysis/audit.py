from __future__ import annotations

import mujoco
import numpy as np

from .model import RobotModel, tensor, xyz_rotation


def inspect(robot: RobotModel) -> dict:
    """Inspect the source and cross-check the compiled bodies, joints and sites."""
    diagnostics = []
    try:
        adapter, compiled = robot.compile()
        mapping = adapter.get_settings()["body_name_mapping"]
    except (RuntimeError, ValueError) as exc:
        adapter, compiled, mapping = None, None, {}
        diagnostics.append(f"MuJoCo compilation failed: {exc}")
    links = {}
    dock_links = {joint.child for joint in robot.docks}
    for name, link in robot.links.items():
        body = None if compiled is None else compiled.body(mapping.get(name, name))
        entry = links[name] = {}
        for role in ("visual", "collision"):
            entry[role] = []
            for node in link.findall(role):
                geometry = node.find("geometry")
                if geometry is None or len(geometry) != 1:
                    diagnostics.append(f"{name}: expected one shape per {role} geometry")
                    continue
                shape = geometry[0]
                dimensions = {
                    key: float(shape.attrib[key]) for key in
                    {"sphere": ("radius",), "cylinder": ("radius", "length")}.get(shape.tag, ())
                }
                if not dimensions or any(not np.isfinite(value) or value <= 0 for value in dimensions.values()):
                    diagnostics.append(f"{name}: invalid or unsupported {role} shape {shape.tag}")
                origin, orientation = xyz_rotation(node.find("origin"))
                entry[role].append({"shape": shape.tag, "dimensions_m": dimensions,
                                    "origin_m": origin.tolist(), "rotation": orientation.tolist()})
            if not entry[role] and name not in dock_links:
                diagnostics.append(f"{name}: missing {role} geometry")
        inertial = link.find("inertial")
        if inertial is None:
            if name not in dock_links or (body is not None and body.mass[0] != 0):
                diagnostics.append(f"{name}: missing mass or unexpected massless-link conversion")
            entry["mass_kg"] = 0.0
            continue
        mass = float(inertial.find("mass").attrib["value"])
        position, rotation = xyz_rotation(inertial.find("origin"))
        inertia = tensor(inertial.find("inertia"))
        eigenvalues = np.linalg.eigvalsh(inertia)
        margin = float(eigenvalues[:2].sum() - eigenvalues[2])
        entry.update(mass_kg=mass, center_of_mass_m=position.tolist(), inertia_kg_m2=inertia.tolist(),
                     principal_inertia_kg_m2=eigenvalues.tolist(), triangle_margin_kg_m2=margin)
        if mass <= 0 or eigenvalues[0] <= 0 or margin < -1e-12:
            diagnostics.append(f"{name}: mass or inertia is not physically realizable")
        if body is None:
            continue
        compiled_rotation = np.empty(9)
        mujoco.mju_quat2Mat(compiled_rotation, body.iquat)
        matrix = compiled_rotation.reshape(3, 3)
        if (not np.isclose(body.mass[0], mass, atol=1e-12, rtol=0)
            or not np.allclose(body.ipos, position, atol=1e-12, rtol=0)
            or not np.allclose(matrix @ np.diag(body.inertia) @ matrix.T,
                               rotation @ inertia @ rotation.T, atol=1e-12, rtol=0)):
            diagnostics.append(f"{name}: compiled mass, center or inertia differs from the URDF")

    joints = []
    joint_elements = {node.attrib["name"]: node for node in robot.xml.findall("joint")}
    for joint in robot.joints:
        limit = joint_elements[joint.name].find("limit")
        joints.append({
            "name": joint.name, "parent": joint.parent, "child": joint.child, "kind": joint.kind,
            "axis": joint.axis.tolist() if joint.kind != "fixed" else None, "limits_rad": joint.limits,
            "origin_m": joint.origin.tolist(), "rotation": joint.rotation.tolist(),
            "urdf_effort_velocity": None if limit is None else {
                key: float(limit.attrib[key]) for key in ("effort", "velocity")
            },
            "urdf_hardware_metadata": {
                item.tag: item.text for item in joint_elements[joint.name].findall("hardware/*")
            },
        })
        if compiled is None:
            continue
        if joint.kind == "fixed":
            site = compiled.site(mapping[joint.child] + "-site")
            if site.bodyid[0] != compiled.body(mapping[joint.child]).id:
                diagnostics.append(f"{joint.name}: compiled site lost its attachment")
            continue
        hinge = compiled.joint(joint.name)
        if (not np.allclose(hinge.axis, joint.axis, atol=1e-12, rtol=0)
            or bool(hinge.limited[0]) != (joint.limits is not None)
            or (joint.limits is not None and not np.allclose(hinge.range, joint.limits, atol=1e-12, rtol=0))):
            diagnostics.append(f"{joint.name}: compiled axis or limit differs from the URDF")

    yaw_origins = np.stack([joint.origin for joint in robot.active[::2]])
    radius = np.linalg.norm(yaw_origins, axis=1, keepdims=True)
    directions = np.divide(yaw_origins, radius, out=np.zeros_like(yaw_origins), where=radius != 0)
    dot_products = (directions @ directions.T)[np.triu_indices(4, 1)]
    if not np.allclose(dot_products, -1 / 3, atol=1e-7, rtol=0):
        diagnostics.append("Yaw mounting directions do not form a regular tetrahedron")
    return {
        "urdf_sha256": robot.sha256, "root_link": robot.root, "links": links, "joints": joints,
        "mass_kg": sum(link["mass_kg"] for link in links.values()),
        "compiled_mass_kg": None if adapter is None else adapter.mass_kg,
        "body_radius_m": None if adapter is None else adapter.body_radius,
        "mounting_direction_dot_products": dot_products.tolist(),
        "compiled_body_names": mapping, "compiled_site_count": None if compiled is None else compiled.nsite,
        "dock_radii_m": None if adapter is None else np.linalg.norm(adapter.dock_positions, axis=1).tolist(),
        "diagnostics": diagnostics,
    }
