# SPDX-License-Identifier: Apache-2.0
"""A centered wheel measures the planar velocity at its steering pivot."""

from math import dist, hypot
from typing import NamedTuple


class Wheel(NamedTuple):
    joints: tuple
    position: tuple


def generate(ctx, node):
    steer = ctx.resolve(node.props["steer-motor"].val)
    drive = ctx.resolve(node.props["wheel-motor"].val)
    if not (steer.independent_rotation and drive.independent_rotation):
        raise ValueError("expected two independent rotational joints")
    if steer.moving_chain != (steer.name,) or drive.moving_chain != (
        steer.name,
        drive.name,
    ):
        raise ValueError(f"invalid steering chain {steer.name} -> {drive.name}")
    if hypot(*steer.axis[:2]) > 1e-7 or abs(drive.axis[2]) > 1e-7:
        raise ValueError("expected vertical steering axis and horizontal drive axis")
    if dist(steer.position[:2], drive.position[:2]) > 1e-7:
        raise ValueError("drive center off steering axis needs a dynamic model")
    return Wheel((steer.name, drive.name), steer.position[:2])
