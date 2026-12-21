# SPDX-License-Identifier: Apache-2.0
"""Select the constant fields used by this application."""


def emit(ctx):
    for node in ctx.edt.compat2okay.get("ares,chassis", ()):
        yield node, "fk", ctx.resolve(node)

    motor = ctx.edt.label2node["dfl"]
    yield motor, "axis", ctx.frames.axis(ctx.resolve(motor))
