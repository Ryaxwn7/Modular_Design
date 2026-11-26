from __future__ import annotations

import hashlib
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np


@dataclass(frozen=True, slots=True)
class URDFJointControl:
    torque_limit: float | None = None
    velocity_limit: float | None = None
    damping: float = 0.1
    frictionloss: float = 0.0
    armature: float = 0.01
    gear_ratio: float = 1.0
    control_mode: str = "torque"

    def __post_init__(self) -> None:
        if self.control_mode != "torque":
            raise ValueError("URDF control currently supports torque mode")
        for name in ("torque_limit", "velocity_limit", "gear_ratio"):
            value = getattr(self, name)
            if value is not None and (not math.isfinite(value) or value <= 0):
                raise ValueError(f"{name} must be finite and positive")
        for name in ("damping", "frictionloss", "armature"):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")


DEFAULT_MOTOR_MASS_FRACTION = 0.8


def _scale_urdf(xml: ET.Element, scale: float) -> None:
    for origin in xml.iter("origin"):
        if "xyz" in origin.attrib:
            xyz = np.fromstring(origin.attrib["xyz"], sep=" ") * scale
            origin.set("xyz", " ".join(map(str, xyz)))
    for geometry in xml.iter("geometry"):
        for shape in geometry:
            for attribute, value in shape.attrib.items():
                dimensions = np.fromstring(value, sep=" ") * scale
                shape.set(attribute, " ".join(map(str, dimensions)))
    for inertia in xml.iter("inertia"):
        for coefficient, value in inertia.attrib.items():
            inertia.set(coefficient, str(float(value) * scale**2))


def _parallel_axis(mass: float, offset: np.ndarray) -> np.ndarray:
    return mass * ((offset @ offset) * np.eye(3) - np.outer(offset, offset))


def _rpy(origin: ET.Element | None) -> np.ndarray:
    return np.zeros(3) if origin is None else np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")


def _rotation_from_rpy(rpy: np.ndarray) -> np.ndarray:
    quat = np.empty(4)
    matrix = np.empty(9)
    mujoco.mju_euler2Quat(quat, rpy, "XYZ")
    mujoco.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


def _resize_legs(xml: ET.Element, leg_names: set[str], radius: float) -> dict[str, np.ndarray]:
    inertia_deltas = {}
    for link in xml.findall("link"):
        name = link.attrib["name"]
        if name not in leg_names:
            continue
        for shape in link.findall("visual/geometry/cylinder"):
            shape.set("radius", str(radius))
        collision = link.find("collision/geometry/cylinder")
        if collision is not None:
            old_radius = float(collision.attrib["radius"])
            collision.set("radius", str(radius))
            axis = _rotation_from_rpy(_rpy(link.find("collision/origin")))[:, 2]
            # Radial inertia changes twice as much about the cylinder axis as across it.
            inertia_deltas[name] = (radius**2 - old_radius**2) / 4 * (np.eye(3) + np.outer(axis, axis))
    return inertia_deltas


def _apply_urdf_inertials(
    spec: mujoco.MjSpec, xml: ET.Element, *, motor_joints: dict[str, str],
    inertia_deltas: dict[str, np.ndarray], mass_kg: float | None, motor_mass_fraction: float,
) -> None:
    inertials = {
        link.attrib["name"]: link.find("inertial")
        for link in xml.findall("link")
        if link.find("inertial") is not None
    }
    structural_scale = 1.0
    motor_mass = 0.0
    if mass_kg is not None:
        source_mass = sum(float(item.find("mass").attrib["value"]) for item in inertials.values())
        structural_scale = mass_kg * (1.0 - motor_mass_fraction) / source_mass
        motor_mass = mass_kg * motor_mass_fraction / len(motor_joints)

    for name, inertial in inertials.items():
        rpy = _rpy(inertial.find("origin"))
        rotated = bool(np.any(rpy))
        if mass_kg is None and not rotated and name not in inertia_deltas:
            continue
        coefficients = inertial.find("inertia").attrib
        ixx, iyy, izz, ixy, ixz, iyz = (
            float(coefficients[key]) for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
        )
        tensor = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        if rotated:
            # The URDF importer diagonalizes the tensor without applying its origin rotation.
            rotation = _rotation_from_rpy(rpy)
            tensor = rotation @ tensor @ rotation.T

        source_mass = float(inertial.find("mass").attrib["value"])
        if name in inertia_deltas:
            tensor += source_mass * inertia_deltas[name]
        body = spec.body(name)
        if mass_kg is not None:
            structure_mass = source_mass * structural_scale
            body.mass = structure_mass
            tensor *= structural_scale
            if name in motor_joints and motor_mass:
                # Treat the motor as a point mass at its hinge until its inertia is measured.
                structure_center = body.ipos.copy()
                motor_center = spec.joint(motor_joints[name]).pos
                body.mass = structure_mass + motor_mass
                center = (structure_mass * structure_center + motor_mass * motor_center) / body.mass
                tensor += _parallel_axis(structure_mass, structure_center - center)
                tensor += _parallel_axis(motor_mass, motor_center - center)
                body.ipos[:] = center

        body.iquat[:] = [1, 0, 0, 0]
        body.fullinertia[:] = tensor[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]


class URDFRobotModel:
    """Import a four-leg URDF with named yaw, pitch and fixed dock frames."""

    def __init__(
        self,
        path: str | Path,
        *,
        yaw: URDFJointControl,
        pitch: URDFJointControl,
        length_scale: float = 1.0,
        leg_diameter_m: float | None = None,
        mass_kg: float | None = None,
        motor_mass_fraction: float = DEFAULT_MOTOR_MASS_FRACTION,
    ) -> None:
        if not math.isfinite(length_scale) or length_scale <= 0:
            raise ValueError("length_scale must be finite and positive")
        if leg_diameter_m is not None and (not math.isfinite(leg_diameter_m) or leg_diameter_m <= 0):
            raise ValueError("leg_diameter_m must be finite and positive")
        if mass_kg is not None and (not math.isfinite(mass_kg) or mass_kg <= 0):
            raise ValueError("mass_kg must be finite and positive")
        if not 0 <= motor_mass_fraction < 1:
            raise ValueError("motor_mass_fraction must be in [0, 1)")
        self.mass_override = None if mass_kg is None else {
            "mass_kg": mass_kg,
            "motor_mass_fraction": motor_mass_fraction,
        }
        self.length_scale = length_scale
        self.leg_diameter_m = leg_diameter_m
        self.path = Path(path).resolve()
        source = self.path.read_bytes()
        self.sha256 = hashlib.sha256(source).hexdigest()
        xml = ET.fromstring(source)
        if xml.tag != "robot" or xml.findall(".//mesh"):
            raise ValueError("The URDF adapter expects a robot with primitive geometry")
        if length_scale != 1.0:
            _scale_urdf(xml, length_scale)
        joints = {node.attrib["name"]: node for node in xml.findall("joint")}
        motor_joints = {node.find("child").attrib["link"]: name for name, node in joints.items()
                        if node.attrib["type"] in ("continuous", "revolute")}
        inertia_deltas = {} if leg_diameter_m is None else _resize_legs(xml, set(motor_joints), leg_diameter_m / 2)
        extensions = xml.find("mujoco")
        if extensions is None:
            extensions = ET.SubElement(xml, "mujoco")
        compiler = extensions.find("compiler")
        if compiler is None:
            compiler = ET.SubElement(extensions, "compiler")
        compiler.attrib.update(fusestatic="false", discardvisual="false", inertiafromgeom="false")
        self.spec = mujoco.MjSpec.from_string(ET.tostring(xml, encoding="unicode"))
        _apply_urdf_inertials(self.spec, xml, motor_joints=motor_joints, inertia_deltas=inertia_deltas,
                              mass_kg=mass_kg, motor_mass_fraction=motor_mass_fraction)
        root, = self.spec.worldbody.bodies
        self.root_link = root.name
        root.name = "-main_body"
        root.add_joint(name="-free", type=mujoco.mjtJoint.mjJNT_FREE)

        self.dock_links = tuple(f"leg_{leg}_dock_frame" for leg in range(1, 5))
        self.dock_bodies = tuple(f"-{connector}-connector" for connector in range(4))
        self.joint_names = tuple(f"leg_{leg}_joint_{joint}" for leg in range(1, 5) for joint in (1, 2))
        if {joint.name for joint in self.spec.joints if joint.name != "-free"} != set(self.joint_names):
            raise ValueError("Expected exactly four numbered yaw/pitch joint pairs")

        for link, name in zip(self.dock_links, self.dock_bodies, strict=True):
            if not any(node.attrib["type"] == "fixed" and node.find("child").attrib["link"] == link
                       for node in joints.values()):
                raise ValueError(f"Expected fixed dock link {link}")
            body = self.spec.body(link)
            body.name = name
            body.add_site(name=f"{name}-site", size=[0.012 * length_scale] * 3, rgba=[0.1, 0.8, 1.0, 0.8])

        self.actuator_names = tuple(f"{name}-motor" for name in self.joint_names)
        self.velocity_limits: list[float] = []
        self.gear_ratios: list[float] = []
        self.hardware: dict[str, dict[str, str | None]] = {}
        for index, (name, motor_name) in enumerate(zip(self.joint_names, self.actuator_names, strict=True)):
            is_pitch = bool(index % 2)
            node = joints[name]
            if node.attrib["type"] != ("revolute" if is_pitch else "continuous"):
                raise ValueError(f"Unexpected URDF joint type for {name}")
            limit = node.find("limit").attrib
            control = pitch if is_pitch else yaw
            torque_limit = min(float(limit["effort"]), control.torque_limit or math.inf)
            velocity_limit = min(float(limit["velocity"]), control.velocity_limit or math.inf)
            if not (math.isfinite(torque_limit) and torque_limit > 0 and math.isfinite(velocity_limit) and velocity_limit > 0):
                raise ValueError(f"Invalid effort or velocity limit for {name}")
            joint = self.spec.joint(name)
            joint.limited = is_pitch
            if is_pitch:
                joint.range = [float(limit["lower"]), float(limit["upper"])]
            joint.damping[0] = control.damping
            joint.frictionloss = control.frictionloss
            joint.armature = control.armature
            joint.actfrclimited = True
            joint.actfrcrange = [-torque_limit, torque_limit]
            motor_limit = torque_limit / control.gear_ratio
            motor = self.spec.add_actuator(
                name=motor_name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                gear=[control.gear_ratio, 0, 0, 0, 0, 0],
            )
            motor.set_to_motor()
            motor.ctrllimited = True
            motor.ctrlrange = [-motor_limit, motor_limit]
            self.velocity_limits.append(velocity_limit)
            self.gear_ratios.append(control.gear_ratio)
            self.hardware[name] = {item.tag: item.text for item in node.findall("hardware/*")}

        # The imported inertials remain explicit when attached to a scene with inertiafromgeom=auto.
        for geom in self.spec.geoms:
            geom.density = 0.0
            if geom.contype or geom.conaffinity:
                geom.group = 3

        model = self.spec.compile()
        self.mass_kg = float(model.body_mass.sum())
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        compiled_joints = tuple(model.joint(i).name for i in range(1, model.njnt))
        if compiled_joints != self.joint_names:
            raise ValueError(f"URDF joint order must follow leg number and yaw/pitch: {compiled_joints}")
        dock_ids = [model.body(name).id for name in self.dock_bodies]
        self.dock_positions = data.xpos[dock_ids].copy()
        self.dock_rotations = data.xmat[dock_ids].reshape(-1, 3, 3).copy()
        collision = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
        self.geom_positions = data.geom_xpos[collision].copy()
        self.geom_rotations = data.geom_xmat[collision].reshape(-1, 3, 3).copy()
        self.geom_sizes = model.geom_size[collision].copy()
        self.geom_types = model.geom_type[collision].copy()
        sphere = self.geom_types == mujoco.mjtGeom.mjGEOM_SPHERE
        cylinder = self.geom_types == mujoco.mjtGeom.mjGEOM_CYLINDER
        if not np.all(sphere | cylinder):
            raise ValueError("URDF collision geometry currently supports spheres and cylinders")
        root_spheres = sphere & (model.geom_bodyid[collision] == model.body(root.name).id)
        if not root_spheres.any():
            raise ValueError("The URDF root needs a spherical collision geometry")
        self.body_radius = float(self.geom_sizes[root_spheres, 0].max())
        geom_radius = np.where(sphere, self.geom_sizes[:, 0], np.linalg.norm(self.geom_sizes[:, :2], axis=1))
        self.collision_extent = float(np.max(np.linalg.norm(self.geom_positions, axis=1) + geom_radius))
        self.connector_distance = float(np.linalg.norm(self.dock_positions, axis=1).max())
        self.extent = max(self.collision_extent, self.connector_distance)

    def build_unit_spec(self) -> mujoco.MjSpec:
        return self.spec.copy()

    def rest_min_z(self, rotation: np.ndarray) -> float:
        vertical = rotation[2]
        axis_z = np.clip(self.geom_rotations[:, :, 2] @ vertical, -1.0, 1.0)
        radii = self.geom_sizes[:, 0]
        cylinder_support = radii * np.sqrt(1.0 - axis_z**2) + self.geom_sizes[:, 1] * np.abs(axis_z)
        support = np.where(self.geom_types == mujoco.mjtGeom.mjGEOM_SPHERE, radii, cylinder_support)
        return float(np.min(self.geom_positions @ vertical - support))

    def get_settings(self) -> dict[str, object]:
        return {
            "urdf_path": str(self.path),
            "urdf_sha256": self.sha256,
            "length_scale": self.length_scale,
            "leg_diameter_m": self.leg_diameter_m,
            "mass_override": self.mass_override,
            "mass_kg": self.mass_kg,
            "root_link": self.root_link,
            "body_name_mapping": {self.root_link: "-main_body", **dict(zip(self.dock_links, self.dock_bodies))},
            "joint_names": self.joint_names,
            "actuator_names": self.actuator_names,
            "hardware": self.hardware,
            "velocity_limits": self.velocity_limits,
            "gear_ratios": self.gear_ratios,
        }
