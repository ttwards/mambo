# SPDX-License-Identifier: Apache-2.0

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "urdf"))

import generate
from frames import Frames


def node(path, binding, **props):
    return SimpleNamespace(
        path="/" + path,
        status="okay",
        binding_path=str(generate.BINDINGS / binding),
        binding=SimpleNamespace(included_binding_paths=[]),
        matching_compat=binding,
        props={
            key.replace("_", "-"): SimpleNamespace(val=v) for key, v in props.items()
        },
    )


class Resolution(unittest.TestCase):
    def setUp(self):
        self.ctx = generate.GeneratorContext(None, None)
        self.a = node("a", "a.yaml")
        self.a.dep_ordinal = 3
        self.b = node("b", "b.yaml")

    def test_shared_dependency_only_runs_once(self):
        calls = []

        def compute(ctx, n):
            calls.append(n.path)
            if n is self.a:
                return ctx.resolve(self.b)
            return object()

        with patch.object(generate, "provider", return_value={"generate": compute}):
            self.assertIs(self.ctx.resolve(self.a), self.ctx.resolve(self.b))
        self.assertEqual(calls, ["/a", "/b"])

    def test_cycle_reports_path_and_does_not_poison_cache(self):
        def compute(ctx, n):
            return ctx.resolve(self.b if n is self.a else self.a)

        with patch.object(generate, "provider", return_value={"generate": compute}):
            with self.assertRaisesRegex(ValueError, "/a -> /b -> /a"):
                self.ctx.resolve(self.a)
        self.assertFalse(self.ctx.cache)
        with patch.object(
            generate, "provider", return_value={"generate": lambda *_: 42}
        ):
            self.assertEqual(self.ctx.resolve(self.a), 42)

    def test_disabled_outputs_and_dependencies_fail(self):
        self.a.status = "disabled"
        with self.assertRaisesRegex(ValueError, "/a: disabled"):
            self.ctx.render(lambda ctx: [(self.a, "data", 1)])
        with self.assertRaisesRegex(ValueError, "/a: disabled"):
            self.ctx.resolve(self.a)

    def test_field_validation(self):
        def fields(*args):
            return self.ctx.render(lambda ctx: [(self.a, k, v) for k, v in args])

        self.assertIn(
            "#define MAMBO_URDF_3_scale 1.000000000e+00f", fields(("scale", 1))
        )
        for bad in [(("bad field", 0),), (("x", 1), ("x", 2)), (("x", float("nan")),)]:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                fields(*bad)


class Chassis(unittest.TestCase):
    def setUp(self):
        xml = ROOT / "tests/native_sim/urdf/robot.urdf"
        self.ctx = generate.GeneratorContext(SimpleNamespace(), Frames(xml))

    def wheel(self, name):
        def motor(role):
            joint = f"{name}_{role}"
            m = node(joint, "motor/dji,motor.yaml", urdf_joint=joint)
            m.binding.included_binding_paths.append(
                generate.BINDINGS / "motor/mambo-urdf-motor.yaml"
            )
            return m

        return node(
            name,
            "steerwheel/ares,steerwheel.yaml",
            steer_motor=motor("steer"),
            wheel_motor=motor("drive"),
        )

    def chassis(self, name, ordinal, wheels):
        refs = [SimpleNamespace(controller=w) for w in wheels]
        root = node(name, "chassis/ares,chassis.yaml", wheels=refs)
        root.dep_ordinal = ordinal
        return root

    def test_two_chassis_share_models_and_preserve_order(self):
        fl, fr = self.wheel("fl"), self.wheel("fr")
        a = self.chassis("a", 17, [fl, fr])
        b = self.chassis("b", 5, [fr, fl])
        text = self.ctx.render(lambda ctx: ((n, "fk", ctx.resolve(n)) for n in (a, b)))
        self.assertEqual(text.count("#define MAMBO_URDF_"), 2)
        self.assertIn("MAMBO_URDF_17_fk ", text)
        self.assertIn("MAMBO_URDF_5_fk ", text)
        self.assertAlmostEqual(self.ctx.resolve(a)[2][0], -2.5)
        self.assertAlmostEqual(self.ctx.resolve(b)[2][0], 2.5)
        self.assertAlmostEqual(self.ctx.resolve(a)[1][0], 0.625)

    def test_app_can_export_a_motor_without_resolving_an_unrelated_chassis(self):
        other = self.chassis("not-selected", 8, [])
        self.ctx.edt.compat2okay = {"ares,chassis": [other]}
        motor = self.wheel("fl").props["wheel-motor"].val
        motor.dep_ordinal = 4

        def emit(ctx):
            yield motor, "origin", ctx.frames.position(ctx.resolve(motor))

        text = self.ctx.render(emit)
        self.assertIn("MAMBO_URDF_4_origin {2.500000000e-01f", text)
        self.assertNotIn(other.path, self.ctx.cache)
        self.assertNotIn("fk", text)

    def test_fixed_transform_and_unsupported_offset(self):
        frames = self.ctx.frames
        joints = frames.robot.joint_map
        position = frames.position(joints["fl_steer"])
        self.assertAlmostEqual(position[0], 0.25)
        self.assertAlmostEqual(position[1], 0.2)
        drive = joints["fl_drive"]
        self.assertAlmostEqual(frames.axis(drive)[0], -1)
        frames.poses[drive.child][0, 3] = 0.3
        with self.assertRaisesRegex(ValueError, "off steering axis"):
            self.ctx.resolve(self.wheel("fl"))

    def test_missing_joint_and_degenerate_geometry(self):
        wheel = self.wheel("fl")
        wheel.props["wheel-motor"].val.props["urdf-joint"].val = "missing"
        with self.assertRaisesRegex(ValueError, "/fl_drive: missing or unknown"):
            self.ctx.resolve(wheel)
        chassis = self.chassis("singular", 1, [self.wheel("rr")])
        with self.assertRaisesRegex(ValueError, "degenerate"):
            self.ctx.resolve(chassis)

    def test_wrong_chain_duplicate_and_missing_provider(self):
        fl = self.wheel("fl")
        fl.props["wheel-motor"].val.props["urdf-joint"].val = "fr_drive"
        with self.assertRaisesRegex(ValueError, "/fl: invalid steering chain"):
            self.ctx.resolve(fl)
        fr = self.wheel("fr")
        with self.assertRaisesRegex(ValueError, "repeated joint"):
            self.ctx.resolve(self.chassis("bad", 1, [fr, fr]))
        other = node("other", "steerwheel/ares,mecanum.yaml")
        with self.assertRaisesRegex(ValueError, "/other: no generator"):
            self.ctx.resolve(self.chassis("mixed", 2, [fr, other]))
