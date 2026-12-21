# SPDX-License-Identifier: Apache-2.0


def generate(ctx, node):
    prop = node.props.get("urdf-joint")
    joints = ctx.frames.joints
    if not prop or prop.val not in joints:
        raise ValueError(f"missing or unknown urdf-joint {prop.val if prop else ''!r}")
    return joints[prop.val]
