# SPDX-License-Identifier: Apache-2.0
"""Planar chassis geometry in DTS wheel order, X forward and Y left."""

from typing import NamedTuple


class Chassis(NamedTuple):
    positions: list
    fk: list
    rolling_fk: list
    offset_geometry: tuple = ()


def dts_position(spec):
    def signed(cell):
        return cell - (1 << 32) if cell >= 1 << 31 else cell

    right, forward = (spec.data[k] for k in ("offset_x", "offset_y"))
    if right == forward == 0x80000000:
        raise ValueError(f"{spec.controller.path}: URDF_WHEEL requires a bound URDF")
    return signed(forward) / 10000, -signed(right) / 10000


def planar_fk(positions):
    # Subtract the centroid to decouple translation from yaw. This is the
    # equal-weight pseudoinverse of the stacked [1,0,-y], [0,1,x] blocks.
    n = len(positions)
    cx, cy = (sum(axis) / n for axis in zip(*positions))
    centered = [(x - cx, y - cy) for x, y in positions]
    inertia = sum(dx * dx + dy * dy for dx, dy in centered)
    if inertia < 1e-18:
        raise ValueError("degenerate wheel geometry")
    vx, vy, yaw = [], [], []
    for dx, dy in centered:
        a, b = -dy / inertia, dx / inertia
        yaw.extend((a, b))
        vx.extend((1 / n + cy * a, cy * b))
        vy.extend((-cx * a, 1 / n - cx * b))
    return [vx, vy, yaw]


def generate(ctx, node):
    specs = node.props["wheels"].val
    if not specs or any(not s or not s.controller for s in specs):
        raise ValueError("empty wheel reference")
    wheels = [ctx.resolve(s.controller, optional=True) for s in specs]
    bound = [w is not None and w.position is not None for w in wheels]
    if any(bound):
        used = set()
        for spec, wheel, ready in zip(specs, wheels, bound):
            if not ready:
                raise ValueError(f"missing URDF bindings for {spec.controller.path}")
            if used.intersection(wheel.joints):
                raise ValueError(f"repeated joint at {spec.controller.path}")
            used.update(wheel.joints)
        positions = [w.position for w in wheels]
    else:
        positions = [dts_position(s) for s in specs]
        if None in wheels:
            # Wheels without a rolling model retain the legacy command path.
            return Chassis(positions, [], [])
        if len({s.controller.path for s in specs}) != len(specs):
            raise ValueError("repeated wheel reference")

    if any(w.wheel_offset != (0.0, 0.0) for w in wheels):
        if len(wheels) < 2:
            raise ValueError("degenerate wheel geometry")
        # Each row is (rolling, left, zero heading X/Y, steering axis sign).
        # The effective wheel positions now depend on live steering angles.
        geometry = []
        for wheel in wheels:
            (tx, ux), (ty, uy) = wheel.rolling_basis
            sign = 1 if tx * uy - ty * ux > 0 else -1
            geometry.append((*wheel.wheel_offset, tx, ty, sign))
        return Chassis(positions, [], [], tuple(geometry))

    fk = planar_fk(positions)
    rolling = [[], [], []]
    for i, wheel in enumerate(wheels):
        for row, out in zip(fk, rolling):
            x, y = row[2 * i : 2 * i + 2]
            out.extend(x * a + y * b for a, b in zip(*wheel.rolling_basis))
    return Chassis(positions, fk, rolling)


def emit(ctx, node, model):
    # The existing inverse solver uses right, forward (in metres).
    yield "offset_x", [-y for x, y in model.positions]
    yield "offset_y", [x for x, y in model.positions]
    if model.offset_geometry:
        yield "offset_geometry", model.offset_geometry
    if model.fk:
        yield "fk", model.fk
        yield "rolling_fk", model.rolling_fk
