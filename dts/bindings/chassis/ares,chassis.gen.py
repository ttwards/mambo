# SPDX-License-Identifier: Apache-2.0
"""Combine wheel constraints in DTS order for a planar chassis."""

import numpy as np


def generate(ctx, node):
    blocks = []
    unbound = []
    used = set()
    for spec in node.props["wheels"].val:
        if not spec or not spec.controller:
            raise ValueError("empty wheel reference")
        wheel = ctx.resolve(spec.controller)
        if wheel is None:
            unbound.append(spec.controller.path)
            continue
        if used.intersection(wheel.joints):
            raise ValueError(f"repeated joint at {spec.controller.path}")
        used.update(wheel.joints)
        blocks.append(wheel.jacobian)
    if not blocks:
        return None
    if unbound:
        raise ValueError(f"missing URDF bindings for {', '.join(unbound)}")
    jacobian = np.vstack(blocks)
    if np.linalg.matrix_rank(jacobian) < 3:
        raise ValueError("degenerate wheel geometry")
    return np.linalg.pinv(jacobian)


def emit(ctx, node, matrix):
    yield "fk", matrix
