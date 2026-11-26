from __future__ import annotations

import hashlib
import re
import tomllib
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco
import numpy as np

from swarmbots.mjw_env.swarm.urdf_robot import (
    URDFJointControl,
    URDFRobotModel,
    _parallel_axis,
    _rotation_from_rpy,
    _rpy,
)

DEFAULT_CONFIG = Path("configs/robots/tetrahedral.toml")
TENSOR_KEYS = ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")


def vector(value: str | list[float] | tuple[float, ...] | np.ndarray, size: int) -> np.ndarray:
    coordinates = np.asarray(value.split() if isinstance(value, str) else value, dtype=float)
    if coordinates.shape != (size,) or not np.isfinite(coordinates).all():
        raise ValueError(f"Expected {size} finite values, got {value!r}")
    return coordinates


def xyz_rotation(element: ET.Element | None) -> tuple[np.ndarray, np.ndarray]:
    xyz = np.zeros(3) if element is None else vector(element.get("xyz", "0 0 0"), 3)
    return xyz, _rotation_from_rpy(vector(_rpy(element), 3))


def tensor(inertia: ET.Element) -> np.ndarray:
    ixx, iyy, izz, ixy, ixz, iyz = [float(inertia.attrib[key]) for key in TENSOR_KEYS]
    return np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])


@dataclass(frozen=True)
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    origin: np.ndarray
    rotation: np.ndarray
    axis: np.ndarray
    limits: tuple[float, float] | None


class RobotModel:
    """Validated URDF tree with the naming and topology required by the tetrahedral adapter."""

    def __init__(self, source: bytes) -> None:
        self.source = source
        self.sha256 = hashlib.sha256(source).hexdigest()
        self.xml = ET.fromstring(source)
        if self.xml.tag != "robot":
            raise ValueError("Expected a URDF robot")
        self.links = {link.attrib["name"]: link for link in self.xml.findall("link")}
        joints = {node.attrib["name"]: node for node in self.xml.findall("joint")}
        if len(self.links) != len(self.xml.findall("link")) or len(joints) != len(self.xml.findall("joint")):
            raise ValueError("Duplicate link or joint name")

        children: dict[str, list[Joint]] = {name: [] for name in self.links}
        parents = {}
        for name, node in joints.items():
            kind = node.attrib["type"]
            parent = node.find("parent").attrib["link"]
            child = node.find("child").attrib["link"]
            if parent not in self.links or child not in self.links or child in parents:
                raise ValueError(f"{name}: invalid parent or child")
            if kind not in {"fixed", "continuous", "revolute"}:
                raise ValueError(f"{name}: unsupported joint type {kind}")
            axis_node = node.find("axis")
            axis = vector("1 0 0" if axis_node is None else axis_node.attrib["xyz"], 3)
            norm = np.linalg.norm(axis)
            if kind != "fixed" and norm == 0:
                raise ValueError(f"{name}: zero joint axis")
            limits = None
            if kind == "revolute":
                limit = node.find("limit")
                if limit is None:
                    raise ValueError(f"{name}: missing limits")
                limits = tuple(vector([limit.attrib["lower"], limit.attrib["upper"]], 2))
                if limits[0] >= limits[1]:
                    raise ValueError(f"{name}: invalid limits")
            origin, rotation = xyz_rotation(node.find("origin"))
            children[parent].append(Joint(name, kind, parent, child, origin, rotation, axis / norm if norm else axis, limits))
            parents[child] = parent

        roots = set(self.links) - parents.keys()
        if len(roots) != 1:
            raise ValueError("Expected a single root link")
        self.root = roots.pop()
        ordered = []
        queue = [self.root]
        for parent in queue:
            for joint in children[parent]:
                ordered.append(joint)
                queue.append(joint.child)
        if len(queue) != len(self.links):
            raise ValueError("URDF contains a disconnected cycle")
        self.joints = tuple(ordered)
        by_name = {joint.name: joint for joint in ordered}
        try:
            self.active = tuple(
                by_name[f"leg_{leg}_joint_{number}"] for leg in range(1, 5) for number in (1, 2)
            )
            self.docks = tuple(by_name[f"leg_{leg}_dock_frame_joint"] for leg in range(1, 5))
        except KeyError as exc:
            raise ValueError(f"Missing tetrahedral joint {exc}") from exc
        if len(self.joints) != 12:
            raise ValueError("Expected only the four yaw, pitch and dock chains")
        for yaw, pitch, dock in zip(self.active[::2], self.active[1::2], self.docks, strict=True):
            if ((yaw.kind, pitch.kind, dock.kind) != ("continuous", "revolute", "fixed")
                or (yaw.parent, pitch.parent, dock.parent) != (self.root, yaw.child, pitch.child)):
                raise ValueError("Expected four continuous-yaw, limited-pitch and fixed-dock chains")
        self.joint_indices = {joint.name: index for index, joint in enumerate(self.active)}

    def compile(self) -> tuple[URDFRobotModel, mujoco.MjModel]:
        """Compile the exact URDF bytes with no geometric or mass overrides."""
        with TemporaryDirectory() as directory:
            path = Path(directory) / "robot.urdf"
            path.write_bytes(self.source)
            adapter = URDFRobotModel(path, yaw=URDFJointControl(), pitch=URDFJointControl())
            return adapter, adapter.build_unit_spec().compile()


def read_config(path: Path) -> tuple[Path, dict, dict, dict]:
    """Return resolved template, overrides, declared assumptions and training docking defaults."""
    with path.open("rb") as file:
        config = tomllib.load(file)
    mechanical = config["mechanical_analysis"]
    return (
        (path.parent / mechanical["template"]).resolve(),
        mechanical.get("parameters", {}),
        mechanical.get("assumptions", {}),
        config.get("connector", {}),
    )


def _set_xyz(node: ET.Element, xyz: np.ndarray) -> None:
    node.set("xyz", " ".join(map(str, xyz.tolist())))


def _number(overrides: dict, name: str, default: float, *, allow_zero: bool = False) -> float:
    value = float(overrides.get(name, default))
    if not np.isfinite(value) or value < 0 or (value == 0 and not allow_zero):
        raise ValueError(f"{name} must be finite and {'nonnegative' if allow_zero else 'positive'}")
    return value


def _set_inertia(link: ET.Element, mass: float, center: np.ndarray, inertia: np.ndarray) -> None:
    info = link.find("inertial")
    origin = info.find("origin")
    _set_xyz(origin, center)
    origin.set("rpy", "0 0 0")
    info.find("mass").set("value", str(mass))
    coefficients = inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]
    info.find("inertia").attrib.update(zip(TENSOR_KEYS, map(str, coefficients.tolist()), strict=True))


def parameterize(source: bytes, overrides: dict, *, baseline_motor_mass_kg: float) -> tuple[RobotModel, dict]:
    """Apply SI overrides to the concept template and return the effective parameters."""
    robot = RobotModel(source)
    parameters = {}
    root = robot.links[robot.root]
    old_radius = float(root.find("collision/geometry/sphere").attrib["radius"])
    old_mass = float(root.find("inertial/mass").attrib["value"])
    radius = parameters["body_radius_m"] = _number(overrides, "body_radius_m", old_radius)
    mass = parameters["body_mass_kg"] = _number(overrides, "body_mass_kg", old_mass)
    baseline_motor_mass_kg = _number({}, "baseline_motor_mass_kg", baseline_motor_mass_kg, allow_zero=True)
    motor_mass = parameters["motor_mass_kg"] = _number(
        overrides, "motor_mass_kg", baseline_motor_mass_kg, allow_zero=True,
    )
    if radius != old_radius or mass != old_mass:
        for shape in root.findall("*/geometry/sphere"):
            shape.set("radius", str(radius))
        _set_inertia(root, mass, np.zeros(3), np.eye(3) * (0.4 * mass * radius**2))

    joint_nodes = {node.attrib["name"]: node for node in robot.xml.findall("joint")}
    for yaw, pitch, dock in zip(robot.active[::2], robot.active[1::2], robot.docks, strict=True):
        offset = np.linalg.norm(yaw.origin)
        if radius != old_radius:
            new_offset = offset + radius - old_radius
            if offset == 0 or new_offset <= 0:
                raise ValueError(f"{yaw.name}: cannot resize the radial mounting offset")
            _set_xyz(joint_nodes[yaw.name].find("origin"), yaw.origin * (new_offset / offset))
        for label, joint in (("yaw", yaw), ("pitch", pitch)):
            name = f"{label}_axis"
            axis = vector(overrides.get(name, joint.axis), 3)
            norm = np.linalg.norm(axis)
            if norm == 0:
                raise ValueError(f"{name} cannot be zero")
            parameters[name] = (axis / norm).tolist()
            if name in overrides:
                joint_nodes[joint.name].find("axis").set("xyz", " ".join(map(str, parameters[name])))
        parameters["yaw_limits_rad"] = None
        pitch_limits = vector(overrides.get("pitch_limits_rad", pitch.limits), 2)
        if pitch_limits[0] >= pitch_limits[1]:
            raise ValueError("pitch_limits_rad must be increasing")
        parameters["pitch_limits_rad"] = pitch_limits.tolist()
        if "pitch_limits_rad" in overrides:
            joint_nodes[pitch.name].find("limit").attrib.update(
                lower=str(pitch_limits[0]), upper=str(pitch_limits[1]),
            )
        for label, joint, distal in (("upper", yaw, pitch), ("lower", pitch, dock)):
            link = robot.links[joint.child]
            cylinder = link.find("collision/geometry/cylinder")
            previous_length = float(cylinder.attrib["length"])
            previous_radius = float(cylinder.attrib["radius"])
            previous_mass = float(link.find("inertial/mass").attrib["value"]) - baseline_motor_mass_kg
            length_key, radius_key, mass_key = f"{label}_length_m", f"{label}_radius_m", f"{label}_structure_mass_kg"
            length = parameters[length_key] = _number(overrides, length_key, previous_length)
            leg_radius = parameters[radius_key] = _number(overrides, radius_key, previous_radius)
            structure_mass = parameters[mass_key] = _number(overrides, mass_key, previous_mass)
            if (length, leg_radius, structure_mass, motor_mass) != (
                previous_length, previous_radius, previous_mass, baseline_motor_mass_kg,
            ):
                for geometry in (*link.findall("visual"), *link.findall("collision")):
                    geometry.find("geometry/cylinder").attrib.update(length=str(length), radius=str(leg_radius))
                    _set_xyz(geometry.find("origin"), np.array([0, 0, length / 2]))
                total = structure_mass + motor_mass
                structure_center = np.array([0, 0, length / 2])
                center = structure_center * (structure_mass / total)
                transverse = structure_mass * (3 * leg_radius**2 + length**2) / 12
                inertia = np.diag([transverse, transverse, structure_mass * leg_radius**2 / 2])
                inertia += _parallel_axis(structure_mass, structure_center - center)
                inertia += _parallel_axis(motor_mass, center)
                _set_inertia(link, total, center, inertia)

            previous_gap = distal.origin[2] - previous_length
            gap = 0.0
            if label == "lower":
                gap = parameters["dock_offset_m"] = _number(
                    overrides, "dock_offset_m", previous_gap, allow_zero=True,
                )
            if length != previous_length or (label == "lower" and gap != previous_gap):
                position = distal.origin.copy()
                position[2] += (length - previous_length) + (gap - previous_gap if label == "lower" else 0)
                _set_xyz(joint_nodes[distal.name].find("origin"), position)

    supported = (parameters.keys() - {"yaw_limits_rad"}) | {"target_mass_kg"}
    if unknown := overrides.keys() - supported:
        raise ValueError(f"Unsupported mechanical parameters: {', '.join(sorted(unknown))}")
    if "target_mass_kg" in overrides:
        inertials = robot.xml.findall("link/inertial")
        total_mass = sum(float(info.find("mass").attrib["value"]) for info in inertials)
        if not np.isfinite(total_mass) or total_mass <= 0:
            raise ValueError("Cannot normalize the model without positive finite total mass")
        target = _number(overrides, "target_mass_kg", total_mass)
        factor = target / total_mass
        # Uniform mass scaling preserves the centers and the source mass distribution.
        for info in inertials:
            mass_tag = info.find("mass")
            mass_tag.set("value", str(float(mass_tag.attrib["value"]) * factor))
            inertia = info.find("inertia")
            for key in TENSOR_KEYS:
                inertia.set(key, str(float(inertia.attrib[key]) * factor))
        for key in ("body_mass_kg", "upper_structure_mass_kg", "lower_structure_mass_kg", "motor_mass_kg"):
            parameters[key] *= factor
        parameters["target_mass_kg"] = target
        name = re.sub(r"_\d+(?:\.\d+)?g$", "", robot.xml.attrib["name"])
        robot.xml.set("name", f"{name}_{target * 1000:g}g")

    if not overrides:
        return robot, parameters
    return RobotModel(ET.tostring(robot.xml, encoding="utf-8", xml_declaration=True)), parameters
