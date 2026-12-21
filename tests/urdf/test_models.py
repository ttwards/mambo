# SPDX-License-Identifier: Apache-2.0

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "urdf"))

import generate
import numpy as np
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
        self.ctx = generate.GeneratorContext(SimpleNamespace(nodes=[]), None)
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

    def test_disabled_nodes_are_skipped_but_disabled_dependencies_fail(self):
        self.a.status = "disabled"
        self.ctx.edt.nodes = [self.a]
        with patch.object(generate, "provider") as load:
            self.assertNotIn("#define", self.ctx.render())
            load.assert_not_called()
        with self.assertRaisesRegex(ValueError, "/a: disabled"):
            self.ctx.resolve(self.a)

    def test_provider_without_emit_only_supplies_dependencies(self):
        self.ctx.edt.nodes = [self.b, self.a]
        rules = {
            "/a": {
                "generate": lambda ctx, node: ctx.resolve(self.b),
                "emit": lambda ctx, node, model: [("value", model)],
            },
            "/b": {"generate": lambda ctx, node: 42},
        }
        with patch.object(
            generate, "provider", side_effect=lambda node: rules[node.path]
        ):
            text = self.ctx.render()
        self.assertEqual(text.count("#define MAMBO_URDF_"), 1)
        self.assertIn("#define MAMBO_HAS_URDF_3_value 1", text)
        self.assertIn("MAMBO_URDF_3_value 4.200000000e+01f", text)

    def test_field_validation(self):
        self.ctx.edt.nodes = [self.a]

        def fields(*args):
            rule = {
                "generate": lambda ctx, node: 1,
                "emit": lambda ctx, node, model: args,
            }
            with patch.object(generate, "provider", return_value=rule):
                return self.ctx.render()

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
        refs = [
            SimpleNamespace(controller=w, data={"offset_x": 0, "offset_y": 0})
            for w in wheels
        ]
        root = node(name, "chassis/ares,chassis.yaml", wheels=refs)
        root.dep_ordinal = ordinal
        return root

    def test_two_chassis_share_models_and_preserve_order(self):
        fl, fr = self.wheel("fl"), self.wheel("fr")
        a = self.chassis("a", 17, [fl, fr])
        b = self.chassis("b", 5, [fr, fl])
        self.ctx.edt.nodes = [a, b]
        text = self.ctx.render()
        self.assertEqual(text.count("#define MAMBO_URDF_"), 8)
        self.assertIn("MAMBO_URDF_17_rolling_fk ", text)
        self.assertIn("MAMBO_URDF_17_fk ", text)
        self.assertIn("MAMBO_URDF_5_fk ", text)
        self.assertAlmostEqual(self.ctx.resolve(a).fk[2][0], -2.5)
        self.assertAlmostEqual(self.ctx.resolve(b).fk[2][0], 2.5)
        self.assertAlmostEqual(self.ctx.resolve(a).fk[1][0], 0.625)

    def test_device_exports_are_independent_of_discovery_order(self):
        fl, fr = self.wheel("fl"), self.wheel("fr")
        motor = fl.props["wheel-motor"].val
        motor.dep_ordinal = 4
        fl.dep_ordinal = 7
        chassis = self.chassis("base", 8, [fl, fr])
        self.ctx.edt.nodes = [chassis, fl, motor]
        fields = self.ctx.render().splitlines()
        self.assertTrue(
            any("MAMBO_URDF_4_position {2.500000000e-01f" in f for f in fields)
        )
        self.assertTrue(any("MAMBO_URDF_4_axis " in f for f in fields))
        self.assertTrue(any("MAMBO_URDF_7_position " in f for f in fields))
        self.assertTrue(any("MAMBO_URDF_8_fk " in f for f in fields))
        self.ctx.edt.nodes.reverse()
        second = generate.GeneratorContext(self.ctx.edt, self.ctx.frames)
        self.assertCountEqual(fields, second.render().splitlines())

    def test_dts_only_matches_numpy_on_asymmetric_layout(self):
        ctx = generate.GeneratorContext(SimpleNamespace(), None)
        wheels = [self.wheel(name) for name in ("rr", "fl", "fr")]
        base = self.chassis("base", 1, wheels)
        refs = base.props["wheels"].val
        points = [(0.0, 0.0), (0.32, 0.19), (-0.13, -0.26)]
        for ref, (x, y) in zip(refs, points):
            ref.data = {
                "offset_x": round(-y * 10000) & 0xFFFFFFFF,
                "offset_y": round(x * 10000) & 0xFFFFFFFF,
            }
        model = ctx.resolve(base)
        self.assertEqual(model.positions, points)
        jac = np.vstack([[[1, 0, -y], [0, 1, x]] for x, y in points])
        expected = np.linalg.pinv(jac)
        np.testing.assert_allclose(model.fk, expected, atol=1e-12)
        np.testing.assert_allclose(
            model.rolling_fk, expected * np.tile([1, -1], 3), atol=1e-12
        )

    def test_dts_requires_real_offsets_and_distinct_references(self):
        ctx = generate.GeneratorContext(SimpleNamespace(), None)
        fl, fr = self.wheel("fl"), self.wheel("fr")
        base = self.chassis("base", 1, [fl, fr])
        with self.assertRaisesRegex(ValueError, "degenerate"):
            ctx.resolve(base)
        base.props["wheels"].val[0].data = dict.fromkeys(
            ("offset_x", "offset_y"), 0x80000000
        )
        with self.assertRaisesRegex(ValueError, "URDF_WHEEL"):
            ctx.resolve(base)
        with self.assertRaisesRegex(ValueError, "repeated wheel"):
            ctx.resolve(self.chassis("duplicate", 2, [fl, fl]))

    def test_urdf_overrides_legacy_offsets_for_both_solvers(self):
        base = self.chassis("base", 1, [self.wheel("fl"), self.wheel("fr")])
        self.ctx.edt.nodes = [base]
        fields = {key: value for _, key, value in self.ctx.exports()}
        np.testing.assert_allclose(fields["offset_x"], [-0.2, 0.2])
        np.testing.assert_allclose(fields["offset_y"], [0.25, 0.25])
        np.testing.assert_allclose(fields["fk"][2], [-2.5, 0, 2.5, 0], atol=1e-12)

    def test_unbound_wheels_use_dts_and_partial_bindings_fail(self):
        wheel = self.wheel("fl")
        motors = [p.val for p in wheel.props.values()]
        for motor in motors:
            del motor.props["urdf-joint"]
        other = self.wheel("rl")
        for prop in other.props.values():
            del prop.val.props["urdf-joint"]
        chassis = self.chassis("unbound", 1, [wheel, other])
        chassis.props["wheels"].val[0].data["offset_x"] = 1500
        self.ctx.edt.nodes = [chassis, wheel, *motors]
        self.assertIn("MAMBO_URDF_1_rolling_fk", self.ctx.render())
        with self.assertRaisesRegex(ValueError, "missing URDF bindings"):
            self.ctx.resolve(self.chassis("partial", 2, [wheel, self.wheel("fr")]))
        partial = self.wheel("rr")
        del partial.props["steer-motor"].val.props["urdf-joint"]
        with self.assertRaisesRegex(ValueError, "both steering and drive"):
            self.ctx.resolve(partial)

    def test_fixed_transform_and_centered_fast_path(self):
        frames = self.ctx.frames
        joints = frames.robot.joint_map
        position = frames.position(joints["fl_steer"])
        self.assertAlmostEqual(position[0], 0.25)
        self.assertAlmostEqual(position[1], 0.2)
        drive = joints["fl_drive"]
        self.assertAlmostEqual(frames.axis(drive)[0], -1)
        frames.poses[drive.child][:3, 3] += [1e-9, 0, -0.05]
        fl = self.wheel("fl")
        chassis = self.chassis("base", 1, [fl, self.wheel("rr")])
        self.assertEqual(self.ctx.resolve(fl).wheel_offset, (0, 0))
        self.ctx.edt.nodes = [chassis]
        text = self.ctx.render()
        self.assertNotIn("offset_geometry", text)
        self.assertIn("MAMBO_URDF_1_rolling_fk ", text)

    def test_offset_after_fixed_mount_and_rotated_axle(self):
        frames = Frames(ROOT / "tests/native_sim/urdf_offset/robot.urdf")
        ctx = generate.GeneratorContext(SimpleNamespace(), frames)
        wheels = [self.wheel(name) for name in ("rr", "fl", "fr", "rl")]
        chassis = self.chassis("base", 17, wheels)
        fl = wheels[1]
        fl.dep_ordinal = 3
        ctx.edt.nodes = [fl, chassis]
        model = ctx.resolve(chassis)
        np.testing.assert_allclose(model.positions[1], [0.25, 0.2])
        np.testing.assert_allclose(ctx.resolve(fl).wheel_offset, [0.04, 0.03])
        np.testing.assert_allclose(
            model.offset_geometry,
            [
                [-0.02, 0, 1, 0, -1],
                [0.04, 0.03, 0, 1, 1],
                [0, -0.05, 1, 0, -1],
                [0, 0, 1, 0, 1],
            ],
            atol=1e-10,
        )
        text = ctx.render()
        self.assertIn("MAMBO_URDF_3_wheel_offset ", text)
        self.assertIn("MAMBO_URDF_17_offset_geometry ", text)
        self.assertNotIn("_fk ", text)

    def test_missing_joint_and_degenerate_geometry(self):
        wheel = self.wheel("fl")
        wheel.props["wheel-motor"].val.props["urdf-joint"].val = "missing"
        with self.assertRaisesRegex(ValueError, "/fl_drive: unknown urdf-joint"):
            self.ctx.resolve(wheel)
        chassis = self.chassis("singular", 1, [self.wheel("rr")])
        with self.assertRaisesRegex(ValueError, "degenerate"):
            self.ctx.resolve(chassis)

    def test_unmodeled_devices_do_not_require_generators(self):
        motor = node("mock", "test/motor.yaml")
        wheel = node(
            "wheel",
            "steerwheel/ares,steerwheel.yaml",
            steer_motor=motor,
            wheel_motor=motor,
        )
        other = node("other", "test/wheel.yaml")
        self.assertFalse(self.ctx.resolve(self.chassis("base", 3, [wheel, other])).fk)
        with self.assertRaisesRegex(ValueError, "/other: no generator"):
            self.ctx.resolve(other)

    def test_wrong_chain_duplicate_and_missing_provider(self):
        fl = self.wheel("fl")
        fl.props["wheel-motor"].val.props["urdf-joint"].val = "fr_drive"
        with self.assertRaisesRegex(ValueError, "/fl: invalid steering chain"):
            self.ctx.resolve(fl)
        fr = self.wheel("fr")
        with self.assertRaisesRegex(ValueError, "repeated joint"):
            self.ctx.resolve(self.chassis("bad", 1, [fr, fr]))
        other = node("other", "steerwheel/ares,mecanum.yaml")
        with self.assertRaisesRegex(ValueError, "missing URDF bindings for /other"):
            self.ctx.resolve(self.chassis("mixed", 2, [fr, other]))
