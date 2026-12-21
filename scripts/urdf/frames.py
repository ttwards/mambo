# SPDX-License-Identifier: Apache-2.0
"""Index zero-pose joint frames relative to base_link, in SI units."""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass


@dataclass(frozen=True)
class Joint:
    name: str
    position: tuple
    axis: tuple
    moving_chain: tuple
    independent_rotation: bool


def vector(element, key, default=(0.0, 0.0, 0.0)):
    if element is None or key not in element.attrib:
        return default
    values = tuple(map(float, element.get(key).split()))
    if len(values) != 3 or not all(map(math.isfinite, values)):
        raise ValueError(f"invalid {key}: {element.get(key)}")
    return values


def rotate(matrix, v):
    return tuple(math.sumprod(row, v) for row in matrix)


def rotation(origin):
    roll, pitch, yaw = vector(origin, "rpy")
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def read_joints(path):
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as exc:
        raise ValueError(f"{path}: {exc}") from exc
    links = {link.get("name") for link in root.findall("link")}
    if (
        root.tag != "robot"
        or not all(links)
        or "base_link" not in links
        or len(links) != len(root.findall("link"))
    ):
        raise ValueError("expected unique robot links including base_link")

    children = {}
    parents = set()
    for joint in root.findall("joint"):
        parent, child = joint.find("parent"), joint.find("child")
        if parent is None or child is None:
            raise ValueError(f"missing link on joint {joint.get('name')}")
        a, b = parent.get("link"), child.get("link")
        if a not in links or b not in links or b in parents or b == "base_link":
            raise ValueError(f"invalid parent/child links {a} -> {b}")
        parents.add(b)
        children.setdefault(a, []).append((b, joint))

    result = {}
    stack = [("base_link", (0, 0, 0), rotation(None), ())]
    while stack:
        link, pos, rot, chain = stack.pop()
        for child, joint in children.get(link, []):
            name = joint.get("name")
            if not name or name in result:
                raise ValueError(f"missing or duplicate joint name {name}")
            origin = joint.find("origin")
            delta = rotate(rot, vector(origin, "xyz"))
            p = tuple(a + b for a, b in zip(pos, delta))
            r = tuple(zip(*(rotate(rot, col) for col in zip(*rotation(origin)))))
            axis = rotate(r, vector(joint.find("axis"), "xyz", (1, 0, 0)))
            norm = math.hypot(*axis)
            if not math.isfinite(norm) or not norm:
                raise ValueError(f"invalid axis on {name}")
            kind = joint.get("type")
            moving = chain if kind == "fixed" else chain + (name,)
            independent = (
                kind in ("continuous", "revolute") and joint.find("mimic") is None
            )
            result[name] = Joint(
                name, p, tuple(x / norm for x in axis), moving, independent
            )
            stack.append((child, p, r, moving))
    if len(result) + 1 != len(links):
        raise ValueError("URDF must be a connected tree rooted at base_link")
    return result
