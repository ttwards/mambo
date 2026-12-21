# SPDX-License-Identifier: Apache-2.0


def generate(ctx, node):
    prop = node.props.get("urdf-joint")
    if not prop or prop.val not in ctx.joints:
        raise ValueError(f"missing or unknown urdf-joint {prop.val if prop else ''!r}")
    return ctx.joints[prop.val]
