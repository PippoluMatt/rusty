#!/usr/bin/env python3
"""Convert a URDF or Xacro into a MuJoCo model with separate controls and sensors.

Adapted from Edgerunner's src/edgerunner_mujoco/scripts/generate_mjcf.py.
Only the optional --flat-ground flag creates a scene, and only if absent.
"""

from __future__ import annotations

import argparse
import math
import os
import re
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from xml.sax.saxutils import quoteattr


# Spawn height leaves the lowest wheel point just clear of the floor so the
# first contact is a real collision rather than an initial deep interpenetration.
SPAWN_CLEARANCE = 0.001

# root_link exists only to carry the 6-DOF world joint; the URDF has no inertia
# for it and base_link geometry stays on base_link. MuJoCo rejects a massless
# free body, so it gets a negligible placeholder inertia.
ROOT_PLACEHOLDER_MASS = 1e-3
ROOT_PLACEHOLDER_INERTIA = 1e-6

# Joint limits are soft constraints. Stock MuJoCo settings let a 50 Nm motor
# drive the knee 0.13 rad past its URDF stop; these settings cut that to
# 0.001 rad while staying stable at the 2 ms timestep.
LIMIT_SOLVER = ' solreflimit="0.002 1" solimplimit="0.95 0.99 0.001"'


def identifier(name: str) -> str:
    if not re.fullmatch(r"[a-zA-Z0-9_.:/+-]+", name):
        raise ValueError(f"unsupported name {name!r}")
    return name


def packages_for(source, extra):
    """Locate the source package and prefer explicitly supplied package trees."""
    packages = {}
    nearest = next((p for p in source.parents if (p / "package.xml").is_file()), None)
    for path in ([nearest] if nearest else []) + extra:
        path = path.resolve()
        name = ET.parse(path / "package.xml").findtext("name", "").strip()
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", name):
            raise ValueError(f"invalid package name in {path}/package.xml")
        packages[name] = path
    return packages


def read_urdf(source, packages, arguments):
    if source.suffix.lower() != ".xacro":
        if arguments:
            raise ValueError("--arg is for Xacro input only")
        return ET.parse(source).getroot()
    try:
        import xacro
    except ImportError:
        raise SystemExit("Source ROS 2 and run with a Python interpreter that imports xacro.")
    mappings = {}
    for arg in arguments:
        key, sep, value = arg.partition(":=")
        if not key or not sep:
            raise ValueError(f"expected --arg NAME:=VALUE, got {arg!r}")
        mappings[key] = value

    # Resolve $(find ...) from the source checkout even with a stale ROS install.
    with tempfile.TemporaryDirectory(prefix="xacro_ament_") as tmp:
        share = Path(tmp) / "share"
        markers = share / "ament_index/resource_index/packages"
        markers.mkdir(parents=True)
        for name, directory in packages.items():
            (markers / name).touch()
            (share / name).symlink_to(directory, target_is_directory=True)
        old = os.environ.get("AMENT_PREFIX_PATH")
        os.environ["AMENT_PREFIX_PATH"] = tmp + (os.pathsep + old if old else "")
        try:
            doc = xacro.process_file(str(source), mappings=mappings)
            return ET.fromstring(doc.toxml())
        finally:
            if old is None:
                del os.environ["AMENT_PREFIX_PATH"]
            else:
                os.environ["AMENT_PREFIX_PATH"] = old


def mesh_path(uri, source, packages):
    if uri.startswith("package://"):
        package, _, relative = uri[len("package://"):].partition("/")
        if package not in packages:
            raise ValueError(f"pass --package for {package} to resolve {uri}")
        path = packages[package] / relative
    else:
        path = source.parent / uri.removeprefix("file://")
    if not path.is_file():
        raise ValueError(f"missing mesh {path} (from {uri})")
    return path.resolve()


def floats(text: str | None, default: str = "0 0 0") -> list[float]:
    return [float(v) for v in (text or default).split()]


def num(value: float) -> str:
    """Compact decimal form that keeps the source precision of the xacro."""
    text = f"{value:.12g}"
    return "0" if text in ("-0", "-0.0") else text


def vec(values: list[float]) -> str:
    return " ".join(num(v) for v in values)


def rpy_to_quat(rpy: list[float]) -> list[float]:
    """URDF fixed-axis RPY (Z*Y*X) to MuJoCo wxyz quaternion."""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


def obj_vertices(path: Path) -> list[tuple[float, float, float]]:
    points = []
    with path.open("r", encoding="utf-8", errors="ignore") as handle:
        for line in handle:
            if line.startswith("v "):
                _, x, y, z = line.split()[:4]
                points.append((float(x), float(y), float(z)))
    return points


def wheel_cylinder(mesh_path: Path, scale: float) -> tuple[float, float, list[float], list[float]]:
    """Derive a cylinder from the wheel mesh: radius, half length, offset, quat.

    The thin axis of the bounding box is the wheel's rotation axis. MuJoCo
    cylinders are z-aligned, so the quaternion rotates z onto that axis.
    """
    points = obj_vertices(mesh_path)
    if not points:
        raise SystemExit(f"no vertices in {mesh_path}")
    lo = [min(p[i] for p in points) * scale for i in range(3)]
    hi = [max(p[i] for p in points) * scale for i in range(3)]
    extents = [hi[i] - lo[i] for i in range(3)]
    thin = min(range(3), key=lambda i: extents[i])
    radius = max(extents[i] for i in range(3) if i != thin) / 2
    half_length = extents[thin] / 2
    center = [(hi[i] + lo[i]) / 2 for i in range(3)]
    if thin == 1:  # spin about y: rotate the cylinder's z axis by -90 deg about x
        quat = [math.cos(-math.pi / 4), math.sin(-math.pi / 4), 0.0, 0.0]
    elif thin == 0:  # spin about x: rotate z onto x
        quat = [math.cos(math.pi / 4), 0.0, math.sin(math.pi / 4), 0.0]
    else:
        quat = [1.0, 0.0, 0.0, 0.0]
    return radius, half_length, center, quat


class Robot:
    def __init__(self, urdf: ET.Element) -> None:
        if urdf.tag != "robot" or not urdf.findall("link"):
            raise ValueError("use the top-level robot description containing links")
        self.name = identifier(urdf.attrib["name"])
        if "/" in self.name or self.name in {"actuators", "sensors", ".", ".."}:
            raise ValueError(f"invalid model filename for robot {self.name!r}")
        self.links = {identifier(link.attrib["name"]): link for link in urdf.findall("link")}
        if len(self.links) != len(urdf.findall("link")):
            raise ValueError("duplicate link name")
        self.children = {name: [] for name in self.links}
        parents = {}
        names = set()
        for joint in urdf.findall("joint"):
            name = identifier(joint.attrib["name"])
            parent = joint.find("parent").attrib["link"]
            child = joint.find("child").attrib["link"]
            if name in names or child in parents or parent not in self.links or child not in self.links:
                raise ValueError(f"invalid or duplicate joint or link at {name}")
            if joint.get("type") not in {"continuous", "revolute", "fixed", "prismatic"} or joint.find("mimic") is not None:
                raise ValueError(f"{name} needs a custom joint mapping (type or mimic)")
            self.children[parent].append(joint)
            parents[child] = parent
            names.add(name)
        roots = self.links.keys() - parents.keys()
        if len(roots) != 1:
            raise ValueError(f"expected one URDF root, got {sorted(roots)}")
        self.root = roots.pop()
        self.joints = []

        def walk(link_name):
            for joint in self.children[link_name]:
                self.joints.append(joint_metadata(joint))
                walk(joint.find("child").attrib["link"])

        walk(self.root)
        if len(self.joints) != len(parents):
            raise ValueError("disconnected or cyclic URDF")
        self.moving = [j for j in self.joints if j["type"] != "fixed"]


def rpy_matrix(rpy: list[float]) -> list[list[float]]:
    """URDF fixed-axis RPY to a 3x3 rotation matrix (Z*Y*X order)."""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_vec(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def origin(node):
    pose = node.find("origin")
    return (floats(pose.get("xyz")), floats(pose.get("rpy"))) if pose is not None else ([0.0]*3, [0.0]*3)


def joint_metadata(joint):
    name, kind = joint.attrib["name"], joint.attrib["type"]
    xyz, rpy = origin(joint)
    meta = dict(name=name, type=kind, parent=joint.find("parent").attrib["link"],
                child=joint.find("child").attrib["link"], xyz=xyz, rpy=rpy)
    if kind == "fixed":
        return meta
    limit = joint.find("limit")
    keys = ["effort", "velocity"]
    if kind != "continuous":
        keys.extend(["lower", "upper"])
    for key in keys:
        if limit is None or key not in limit.attrib:
            raise ValueError(f"missing {key} limit on {name}")
        meta[key] = float(limit.attrib[key])
        if not math.isfinite(meta[key]) or (key in ("effort", "velocity") and meta[key] <= 0):
            raise ValueError(f"invalid {key} limit on {name}")
    if kind != "continuous" and meta["lower"] >= meta["upper"]:
        raise ValueError(f"invalid position range on {name}")
    axis = joint.find("axis")
    meta["axis"] = floats(axis.get("xyz") if axis is not None else None, "1 0 0")
    dynamics = joint.find("dynamics")
    meta["dynamics"] = ""
    if dynamics is not None:
        for key, target in [("damping", "damping"), ("friction", "frictionloss")]:
            if key in dynamics.attrib:
                meta["dynamics"] += f' {target}="{num(float(dynamics.attrib[key]))}"'
    return meta


def inertial(link):
    node = link.find("inertial")
    pos, rpy = origin(node)
    mass = float(node.find("mass").attrib["value"])
    inertia = node.find("inertia")
    full = [float(inertia.attrib[k]) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
    if any(rpy):
        xx, yy, zz, xy, xz, yz = full
        tensor = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]
        rotation = rpy_matrix(rpy)
        result = mat_mul(mat_mul(rotation, tensor), list(zip(*rotation)))
        full = [result[i][j] for i, j in [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)]]
    return pos, mass, full


def geometry(robot, source, packages, wheels):
    """Keep distinct collisions and visuals. Share one geom for matching pairs."""
    assets, geoms, cylinders = {}, {}, {}
    for name, link in robot.links.items():
        geoms[name] = []
        collisions = link.findall("collision")
        visuals = link.findall("visual")
        if name in wheels and len(collisions) != 1:
            raise ValueError(f"{name} needs a single collision OBJ for --wheel")
        seen = set()
        for item in collisions + visuals:
            xyz, rpy = origin(item)
            shape = item.find("geometry")
            if shape is None or len(shape) != 1:
                raise ValueError(f"expected one shape per geometry on {name}")
            shape = shape[0]
            key = (tuple(xyz), tuple(rpy), shape.tag, tuple(sorted(shape.attrib.items())))
            visual = item.tag == "visual"
            if visual and key in seen:
                continue
            seen.add(key)
            if name in wheels and not visual and shape.tag != "mesh":
                raise ValueError(f"{name} already uses a primitive, omit --wheel for it")
            i = len(geoms[name])
            label = name if not i else f"{name}_{i}"
            pose = f' pos="{vec(xyz)}"' if any(xyz) else ""
            if any(rpy):
                pose += f' quat="{vec(rpy_to_quat(rpy))}"'
            if shape.tag == "mesh":
                path = mesh_path(shape.attrib["filename"], source, packages)
                scale = floats(shape.get("scale"), "1 1 1")
                if len(scale) != 3 or min(scale) <= 0:
                    raise ValueError(f"expected three positive mesh scales for {name}")
                if name in wheels and not visual:
                    if path.suffix.lower() != ".obj" or any(rpy) or len(set(scale)) != 1:
                        raise ValueError(f"{name} needs an axis-aligned, uniformly scaled OBJ for --wheel")
                    radius, half, center, quat = wheel_cylinder(path, scale[0])
                    center = [a + b for a, b in zip(xyz, center)]
                    cylinders[name] = (radius, half, center, quat)
                    attrs = (f'type="cylinder" size="{num(radius)} {num(half)}" '
                             f'pos="{vec(center)}" quat="{vec(quat)}"')
                    pose = ""
                else:
                    if label in assets:
                        raise ValueError(f"duplicate mesh asset name {label}")
                    assets[label] = (path, scale)
                    attrs = f'type="mesh" mesh="{label}"'
            elif shape.tag == "box":
                attrs = f'type="box" size="{vec([v/2 for v in floats(shape.attrib["size"])])}"'
            elif shape.tag == "sphere":
                attrs = f'type="sphere" size="{num(float(shape.attrib["radius"]))}"'
            elif shape.tag == "cylinder":
                size = [float(shape.attrib["radius"]), float(shape.attrib["length"]) / 2]
                attrs = f'type="cylinder" size="{vec(size)}"'
            else:
                raise ValueError(f"unsupported geometry {shape.tag} on {name}")
            if visual:
                attrs += ' contype="0" conaffinity="0" group="2" mass="0"'
            elif visuals and not any(
                origin(v) == (xyz, rpy) and v.find("geometry/" + shape.tag) is not None
                and v.find("geometry/" + shape.tag).attrib == shape.attrib for v in visuals
            ):
                attrs += ' group="3" rgba="0.5 0.5 0.5 0"'
            geoms[name].append(f'<geom name="{label}_geom" {attrs}{pose}/>')
    return assets, geoms, cylinders


def wheel_height(robot, cylinders):
    """Set the lowest fitted wheel surface 1 mm above z=0 at zero joint angles."""
    if not cylinders:
        raise ValueError("specify --height in metres for a free base without fitted wheels")
    frames = {robot.root: (rpy_matrix([0, 0, 0]), [0, 0, 0])}
    for joint in robot.joints:
        rot, pos = frames[joint["parent"]]
        offset = mat_vec(rot, joint["xyz"])
        frames[joint["child"]] = (mat_mul(rot, rpy_matrix(joint["rpy"])),
                                  [a + b for a, b in zip(pos, offset)])
    lowest = math.inf
    for name, (radius, half, center, quat) in cylinders.items():
        rot, pos = frames[name]
        # The fitted cylinder's local z axis is one of the mesh axes.
        thin = 1 if quat[1] else (0 if quat[2] else 2)
        vertical = abs(rot[2][thin])
        extent = half * vertical + radius * math.sqrt(max(0, 1 - vertical**2))
        lowest = min(lowest, pos[2] + mat_vec(rot, center)[2] - extent)
    return SPAWN_CLEARANCE - lowest


def build_model(robot, assets, geoms, models, imu, free, height):
    lines = [f'<mujoco model="{robot.name}">']
    add = lines.append
    meshdir = ""
    if assets:
        directory = Path(os.path.commonpath([path.parent for path, _ in assets.values()]))
        meshdir = f' meshdir={quoteattr(os.path.relpath(directory, models))}'
    add(f'  <compiler angle="radian"{meshdir}/>')
    add('  <option timestep="0.002" integrator="implicitfast"/>')
    add("")
    if assets:
        add("  <asset>")
        for name, (path, scale) in assets.items():
            scale_attr = f' scale="{vec(scale)}"' if scale != [1, 1, 1] else ""
            filename = quoteattr(str(path.relative_to(directory)))
            add(f'    <mesh name="{name}" file={filename}{scale_attr}/>')
        add("  </asset>")
        add("")
    add("  <worldbody>")
    if free:
        if "root_link" in robot.links or any(j["name"] == "root_joint" for j in robot.joints):
            raise ValueError("free wrapper conflicts with URDF root_link or root_joint")
        add(f'    <body name="root_link" pos="0 0 {num(height)}">')
        add('      <freejoint name="root_joint"/>')
        add(
            f'      <inertial pos="0 0 0" mass="{num(ROOT_PLACEHOLDER_MASS)}" '
            f'diaginertia="{vec([ROOT_PLACEHOLDER_INERTIA] * 3)}"/>'
        )

    def emit(link_name, indent, incoming):
        link = robot.links[link_name]
        if incoming is None:
            pos_attr = f' pos="0 0 {num(height)}"' if not free and height else ""
            add(f'{indent}<body name="{link_name}"{pos_attr}>')
        else:
            quat = rpy_to_quat(incoming["rpy"])
            orientation = "" if quat == [1.0, 0.0, 0.0, 0.0] else f' quat="{vec(quat)}"'
            add(f'{indent}<body name="{link_name}" pos="{vec(incoming["xyz"])}"{orientation}>')
        moving = incoming is not None and incoming["type"] != "fixed"
        if moving:
            joint_type = "slide" if incoming["type"] == "prismatic" else "hinge"
            limit = ""
            if "lower" in incoming:
                limit = f' range="{num(incoming["lower"])} {num(incoming["upper"])}"{LIMIT_SOLVER}'
            add(f'{indent}  <joint name="{incoming["name"]}" type="{joint_type}" '
                f'axis="{vec(incoming["axis"])}"{limit}{incoming["dynamics"]}/>')
        if link.find("inertial") is not None:
            pos, mass, full = inertial(link)
            add(f'{indent}  <inertial pos="{vec(pos)}" mass="{num(mass)}" fullinertia="{vec(full)}"/>')
        elif moving or (incoming is None and free):
            raise ValueError(f"missing inertial data on moving link {link_name}")
        else:
            # Do not let MuJoCo infer extra mass from a fixed frame's geometry.
            add(f'{indent}  <inertial pos="0 0 0" mass="0" diaginertia="0 0 0"/>')
        for geom in geoms[link_name]:
            add(f'{indent}  {geom}')
        if link_name == imu:
            add(f'{indent}  <site name="{imu}_imu" pos="0 0 0" size="0.005"/>')
        for child_joint in robot.joints:
            if child_joint["parent"] == link_name:
                emit(child_joint["child"], indent + "  ", child_joint)
        add(f"{indent}</body>")

    emit(robot.root, "      " if free else "    ", None)
    if free:
        add("    </body>")
    add("  </worldbody>")
    add("")
    add('  <include file="actuators.xml"/>')
    add('  <include file="sensors.xml"/>')
    add("</mujoco>")
    add("")
    return "\n".join(lines)


def build_actuators(robot):
    sliding = any(j["type"] == "prismatic" for j in robot.moving)
    lines = [
        "<mujoco>",
        "  <!-- One direct motor per joint. ctrl is torque (Nm) or force (N);" if sliding else
        "  <!-- One torque motor per joint. ctrl is the commanded joint torque (Nm);",
        "       ctrlrange and forcerange both clamp it to the URDF effort limit. -->",
        "  <actuator>",
    ]
    for meta in robot.moving:
        effort = num(meta["effort"])
        lines.append(
            f'    <motor name="{meta["name"]}" joint="{meta["name"]}" '
            f'ctrlrange="-{effort} {effort}" forcelimited="true" '
            f'forcerange="-{effort} {effort}"/>'
        )
    lines.append("  </actuator>")
    lines.append("")
    lines.append("  <!-- MuJoCo actuators have no velocity limit, so the URDF value ships as")
    lines.append("       metadata: clamp the command yourself when |qd| reaches this value. -->")
    lines.append("  <custom>")
    for meta in robot.moving:
        lines.append(f'    <numeric name="{meta["name"]}_velocity_limit" data="{num(meta["velocity"])}"/>')
    lines.append("  </custom>")
    lines.append("</mujoco>")
    lines.append("")
    return "\n".join(lines)


def build_sensors(robot, imu):
    lines = [
        "<mujoco>",
        "  <sensor>",
        f'    <!-- IMU on {imu}: orientation (wxyz), angular velocity, and',
        '         proper acceleration (includes gravity reaction) in the site frame. -->',
        f'    <framequat name="{imu}_orientation" objtype="site" objname="{imu}_imu"/>',
        f'    <gyro name="{imu}_angular_velocity" site="{imu}_imu"/>',
        f'    <accelerometer name="{imu}_linear_acceleration" site="{imu}_imu"/>',
    ]
    for joint in robot.moving:
        name = joint["name"]
        quantity = "force" if joint["type"] == "prismatic" else "torque"
        lines.append(f'    <jointpos name="{name}_position" joint="{name}"/>')
        lines.append(f'    <jointvel name="{name}_velocity" joint="{name}"/>')
        lines.append(f'    <actuatorfrc name="{name}_{quantity}" actuator="{name}"/>')
    lines.append("  </sensor>")
    lines.append("</mujoco>")
    lines.append("")
    return "\n".join(lines)


def convert(args):
    source = args.source.resolve()
    packages = packages_for(source, args.package)
    robot = Robot(read_urdf(source, packages, args.arg))
    imu = args.imu_link or ("base_link" if "base_link" in robot.links else robot.root)
    unknown = (set(args.wheel) | {imu}) - robot.links.keys()
    if unknown:
        raise ValueError(f"unknown wheel or IMU links {sorted(unknown)}")
    models = args.output.resolve() / "models"
    scene = models.parent / "scenes/flat_ground.xml"
    model_file = models / f"{robot.name}.xml"
    targets = [model_file, models / "actuators.xml", models / "sensors.xml"]
    for path in targets:
        if path.is_symlink() or path.resolve() == source or (path.exists() and not args.replace_models):
            raise ValueError(f"refusing to overwrite {path} (use a new output or --replace-models for generated files)")
    assets, geoms, cylinders = geometry(robot, source, packages, args.wheel)
    free = args.base == "free"
    height = args.height
    if height is None:
        height = wheel_height(robot, cylinders) if free else 0
    outputs = [build_model(robot, assets, geoms, models, imu, free, height),
               build_actuators(robot), build_sensors(robot, imu)]
    if args.flat_ground and not scene.exists():
        template = Path(__file__).resolve().parents[1] / "assets/flat_ground.xml"
        outputs.append(template.read_text(encoding="utf-8").replace("edgerunner", robot.name))
        targets.append(scene)
    elif args.flat_ground:
        print(f"kept existing scene {scene}")
    for content in outputs:
        ET.fromstring(content)
    for path, content in zip(targets, outputs):
        path.parent.mkdir(parents=True, exist_ok=True)
        mode = "w" if args.replace_models and path != scene else "x"
        with path.open(mode, encoding="utf-8") as handle:
            handle.write(content)
        print(f"wrote {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("source", type=Path, help="top-level .xacro or expanded URDF")
    parser.add_argument("--output", required=True, type=Path, help="parent of models/ and scenes/")
    parser.add_argument("--package", type=Path, action="append", default=[],
                        help="additional ROS source directory containing package.xml (repeatable)")
    parser.add_argument("--arg", action="append", default=[], help="Xacro NAME:=VALUE (repeatable)")
    parser.add_argument("--base", choices=["free", "fixed"], required=True)
    parser.add_argument("--height", type=float, help="root z in metres (free base defaults to fitted wheel clearance)")
    parser.add_argument("--wheel", action="append", default=[], help="fit an OBJ wheel link as a cylinder (repeatable)")
    parser.add_argument("--imu-link", help="IMU frame (default base_link or URDF root)")
    parser.add_argument("--flat-ground", action="store_true", help="create scenes/flat_ground.xml if absent")
    parser.add_argument("--replace-models", action="store_true", help="regenerate the three model files in place")
    args = parser.parse_args()
    try:
        convert(args)
    except (OSError, ValueError, KeyError, ET.ParseError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
