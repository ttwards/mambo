# SPDX-License-Identifier: Apache-2.0


def generate(ctx, node):
    prop = node.props.get("urdf-joint")
    if ctx.frames is None or prop is None:
        return None
    joints = ctx.frames.joints
    if prop.val not in joints:
        raise ValueError(f"unknown urdf-joint {prop.val!r}")
    return joints[prop.val]


def emit(ctx, node, joint):
    yield "position", ctx.frames.position(joint)
    yield "axis", ctx.frames.axis(joint)
