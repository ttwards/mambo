# SPDX-License-Identifier: Apache-2.0
"""Resolve the pivot, rolling axes and wheel centre at zero steer."""

from math import hypot
from typing import NamedTuple, Optional


class Wheel(NamedTuple):
    joints: tuple
    position: Optional[tuple]
    rolling_basis: tuple
    wheel_offset: tuple = (0.0, 0.0)


# The legacy wheel API measures a clockwise steering angle from forward.
DTS_WHEEL = Wheel((), None, ((1, 0), (0, -1)))


def generate(ctx, node):
    if ctx.frames is None:
        return DTS_WHEEL
    steer = ctx.resolve(node.props["steer-motor"].val, optional=True)
    drive = ctx.resolve(node.props["wheel-motor"].val, optional=True)
    if steer is None and drive is None:
        return DTS_WHEEL
    if steer is None or drive is None:
        raise ValueError("both steering and drive motors need urdf-joint")
    for joint in (steer, drive):
        if (
            joint.joint_type not in ("continuous", "revolute")
            or joint.mimic is not None
        ):
            raise ValueError(f"expected independent rotation for {joint.name}")

    frames = ctx.frames
    pair = (steer.name, drive.name)
    if (
        frames.moving_chain(steer) != (steer.name,)
        or frames.moving_chain(drive) != pair
    ):
        raise ValueError(f"invalid steering chain {steer.name} -> {drive.name}")
    if not (
        hypot(*frames.axis(steer)[:2]) <= 1e-7 and abs(frames.axis(drive)[2]) <= 1e-7
    ):
        raise ValueError("expected vertical steering axis and horizontal drive axis")
    position = tuple(frames.position(steer)[:2])
    # axle cross +Z gives the rolling direction at zero steer. The second
    # column rotates it by a positive quarter turn about the steering axis.
    ax, ay, _ = frames.axis(drive)
    z = frames.axis(steer)[2]
    # Project the root-frame displacement onto rolling and left directions.
    # These two components remain constant as the fork turns about either Z axis.
    dx, dy = frames.position(drive)[:2] - position
    offset = (dx * ay - dy * ax, dx * ax + dy * ay)
    if hypot(dx, dy) <= 1e-7:
        offset = (0.0, 0.0)
    return Wheel(pair, position, ((ay, z * ax), (-ax, z * ay)), offset)


def emit(ctx, node, wheel):
    if wheel.position is not None:
        yield "position", wheel.position
        if any(wheel.wheel_offset):
            yield "wheel_offset", wheel.wheel_offset
