# SPDX-License-Identifier: Apache-2.0
"""Equal-weight FK for planar velocity pairs in the chassis wheels order."""

import math


def inverse(points):
    # Centering the points makes the three columns of the stacked
    # [[1, 0, -y], [0, 1, x]] blocks orthogonal. Shift back to base_link.
    n = len(points)
    if n < 2:
        raise ValueError("need at least two wheels")
    cx = sum(x for x, y in points) / n
    cy = sum(y for x, y in points) / n
    spread = sum((x - cx) ** 2 + (y - cy) ** 2 for x, y in points)
    if not math.isfinite(spread) or spread < 1e-10:
        raise ValueError("degenerate wheel geometry")
    yaw = [v for x, y in points for v in ((cy - y) / spread, (x - cx) / spread)]
    vx = [(i % 2 == 0) / n + cy * k for i, k in enumerate(yaw)]
    vy = [(i % 2 == 1) / n - cx * k for i, k in enumerate(yaw)]
    return vx, vy, yaw


def generate(ctx, node):
    points = []
    used = set()
    for spec in node.props["wheels"].val:
        if not spec or not spec.controller:
            raise ValueError("empty wheel reference")
        wheel = ctx.resolve(spec.controller)
        if used.intersection(wheel.joints):
            raise ValueError(f"repeated joint at {spec.controller.path}")
        used.update(wheel.joints)
        points.append(wheel.position)
    return inverse(points)


def emit(ctx, node, model):
    rows = ["{" + ", ".join(f"{v:.9e}f" for v in row) + "}" for row in model]
    return f"#define MAMBO_CHASSIS_FK_{node.dep_ordinal} {{" + ", ".join(rows) + "}"
