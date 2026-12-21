"""Single-arm protocol, recipe, layout selection and one-handed sensing contracts."""

import unittest

import numpy as np

from amp.benchmarks import robodojo
from amp.experiments.insert_tubes import FRANKA_HARNESS, FRANKA_RGB_HARNESS, FRANKA_RGB_NOTOUCH_HARNESS
from amp.harnesses import registry
from amp.robot_server.task_notes import recipe
from amp.robots.robodojo.embodiment import selected_factory
from amp.robots.robodojo.frames import action_to_robodojo, frame_from_obs, hold_action


class SinglePandaTests(unittest.TestCase):
    def test_contract_and_recipe(self):
        spec = selected_factory({"AMP_ROBODOJO_EMBODIMENT": "franka_sharpa"})(
            tactile=True
        )
        self.assertEqual((spec.dof, spec.action_dim, len(spec.tactile)), (7, 29, 5))
        self.assertEqual([e.name for e in spec.end_effectors], ["left_hand"])
        self.assertEqual([c.name for c in spec.cameras], ["cam_head", "cam_left_wrist"])
        docs = registry.reference_text(registry.load(FRANKA_HARNESS))
        self.assertIn("default selects all five pads", docs)
        self.assertNotIn("right_hand.thumb", docs)
        self.assertNotIn("X5 wrist", docs)
        score = recipe(FRANKA_HARNESS, "insert_tube_single")
        for tier in (25, 50, 75, 100):
            self.assertIn(f"| {tier} |", score)

    def test_rgb_only_variant_differs_from_full_perception_only_in_depth_and_calibration(self):
        import json

        full, rgb = registry.ROOT / FRANKA_HARNESS, registry.ROOT / FRANKA_RGB_HARNESS
        env = json.loads((rgb / "manifest.json").read_text())["server"]["env"]
        self.assertEqual((env.get("drop_depth"), env.get("hide_calibration")), ("true", "true"))
        self.assertNotIn("drop_depth", json.loads((full / "manifest.json").read_text())["server"]["env"])
        routes = [{k: v for k, v in json.loads((d / "routes.json").read_text()).items() if k != "name"}
                  for d in (rgb, full)]
        self.assertEqual(routes[0], routes[1])
        docs = registry.reference_text(registry.load(FRANKA_RGB_HARNESS))
        self.assertIn("**No depth.**", docs)
        self.assertIn("pad_frames", docs)
        self.assertNotIn("grippers", docs)
        self.assertIn("| 100 |", recipe(FRANKA_RGB_HARNESS, "insert_tube_single"))

    def test_no_touch_variant_differs_from_the_touch_one_only_in_tactile(self):
        import json

        touch, bare = registry.ROOT / FRANKA_RGB_HARNESS, registry.ROOT / FRANKA_RGB_NOTOUCH_HARNESS
        env = [json.loads((d / "manifest.json").read_text())["server"]["env"] for d in (touch, bare)]
        self.assertEqual(env[0].pop("tactile"), "true")
        self.assertEqual(env[0], env[1])
        routes = [{k: v for k, v in json.loads((d / "routes.json").read_text()).items() if k != "name"}
                  for d in (touch, bare)]
        self.assertEqual(routes[0], routes[1])
        docs = registry.reference_text(registry.load(FRANKA_RGB_NOTOUCH_HARNESS))
        self.assertIn("pad_frames", docs)
        self.assertIn("**No depth.**", docs)
        self.assertNotIn("TacMap", docs)
        self.assertNotIn("ep.tactile", docs)
        self.assertIn("| 100 |", recipe(FRANKA_RGB_NOTOUCH_HARNESS, "insert_tube_single"))

    def test_left_hand_orientation_at_home(self):
        from amp.geometry.kinematics.fk import fk_chain_batch

        spec = selected_factory({"AMP_ROBODOJO_EMBODIMENT": "franka_sharpa"})(
            tactile=True
        )
        (arm,) = spec.arms
        (ee,) = spec.end_effectors
        self.assertEqual(
            (arm.name, ee.hand.side, ee.hand.thumb_axis_sign), ("left", "left", -1)
        )
        self.assertTrue(all(p.link.startswith("left_") for p in spec.tactile))
        base = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        palm = (
            base
            @ fk_chain_batch(arm.q_home)[0, -1, :3, :3]
            @ np.reshape(ee.T_flange_ee, (4, 4))[:3, :3]
        )
        self.assertGreater(-palm[2, 0], 0.90)
        self.assertGreater(-palm[0, 1], 0.81)
        self.assertGreater(palm[1, 2], 0.74)
        self.assertLess(max(abs(arm.q_home[i]) for i in (4, 6)), np.pi / 2)

    def test_seed_zero_only(self):
        name = "insert_tube_single"
        self.assertEqual(robodojo.unit_spec(name, 0)["robot_config"], "franka_sharpa")
        for ep in (1, 2):
            with self.assertRaises(robodojo.CorpusError):
                robodojo.unit_spec(name, ep)
        units = robodojo.expand("robodojo-seed0", episodes=1, tasks=(name,))
        self.assertEqual([(u.task, u.episode) for u in units], [(name, 0)])

    def test_measured_hand_roundtrip(self):
        q = np.linspace(-0.1, 0.1, 29)
        cmd = action_to_robodojo(q)
        cam = dict(
            color=np.zeros((2, 3, 3), np.uint8),
            depth=np.ones((2, 3)),
            intrinsic_matrix=np.eye(3),
            extrinsic_matrix=np.eye(4),
        )
        obs = dict(
            state={**cmd, "ee_pose": [0, 0, 1, 1, 0, 0, 0]}, vision={"cam_head": cam}
        )
        frame = frame_from_obs(obs, sharpa=True)
        self.assertEqual(hold_action(frame), cmd)
        self.assertEqual(hold_action(obs), cmd)
        self.assertEqual(frame.hands["left_hand"].tolist(), q[7:].tolist())
