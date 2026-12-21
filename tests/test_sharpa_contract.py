"""Offline contracts for the Sharpa W01 declaration and /sim/step proprioception."""

from dataclasses import FrozenInstanceError, replace
import json
from pathlib import Path
import os
import subprocess
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from amp.contracts.embodiment import ActionSegment, EmbodimentSpec
from amp.link.obs import pack_observation, unpack_observation
from amp.link.wire import pack_frame, unpack_frame
from amp.robots.robodojo.embodiment import robodojo_dual_x5
from amp.robots.robodojo.sharpa_w01 import robodojo_dual_x5_sharpa


class HandContractTests(unittest.TestCase):
    def setUp(self):
        self.spec = robodojo_dual_x5_sharpa()
        self.ee = self.spec.end_effectors[0]
        self.hand = self.ee.hand

    def test_hand_validation(self):
        hand = self.hand
        with self.assertRaises(FrozenInstanceError):
            hand.side = "right"
        for field in ("lower", "upper", "soft_lower", "soft_upper", "vel_limit"):
            for values in (getattr(hand, field)[:-1], (float("inf"),) * 22):
                with self.subTest(field=field, values=values), self.assertRaisesRegex(ValueError, field):
                    replace(hand, **{field: values})
        for changes, error in (
            ({"side": "both"}, "side"), ({"kind": "parallel_jaw"}, "kind"),
            ({"model": "linear"}, "model"), ({"joints": (hand.joints[0],) * 22}, "unique"),
            ({"lower": hand.upper}, "lower"), ({"vel_limit": (0.,) * 22}, "positive"),
            ({"soft_lower": (hand.lower[0] - 0.01,) + hand.soft_lower[1:]}, "soft_lower"),
            ({"soft_upper": (hand.upper[0] + 0.01,) + hand.soft_upper[1:]}, "soft_upper"),
            ({"soft_lower": hand.soft_upper}, "soft_lower"),
            ({"soft_lower": hand.soft_upper, "soft_upper": hand.soft_lower}, "soft_upper"),
            ({"thumb_axis_sign": 0}, "thumb_axis_sign"),
            ({"default_preset": "absent"}, "default_preset"),
            ({"presets": {"open": (0.,)}}, "preset open"),
            ({"presets": {"open": (float("nan"),) * 22}}, "preset open"),
            ({"presets": {"open": tuple(v + 0.01 for v in hand.upper)}}, "outside"),
            ({"presets": {"open": tuple(v - 0.01 for v in hand.lower)}}, "outside"),
            ({"presets": {"open": hand.lower}}, "outside soft"),
            ({"presets": {"open": hand.upper}}, "outside soft"),
            ({"fingers": {**hand.fingers, "index": hand.fingers["ring"]}}, "fingers"),
            ({"fingers": {**hand.fingers, "thumb": ()}}, "fingers"),
            ({"fingers": {**hand.fingers, "index": ("unknown",) + hand.fingers["index"][1:]}}, "fingers"),
            ({"tips": {}}, "tips"), ({"tips": {**hand.tips, "thumb": ("tip",)}}, "tips"),
        ):
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, error):
                replace(hand, **changes)
        replace(hand, presets={"open": hand.soft_lower, "upper": hand.soft_upper})

    def test_legacy_hand_limits_default_to_hard_stops(self):
        data = self.spec.to_dict()
        for ee in data["end_effectors"]:
            for field in ("soft_lower", "soft_upper", "thumb_axis_sign"):
                del ee["hand"][field]
        for ee in EmbodimentSpec.from_dict(data).end_effectors:
            self.assertEqual(ee.hand.soft_lower, ee.hand.lower)
            self.assertEqual(ee.hand.soft_upper, ee.hand.upper)
            replace(ee.hand, presets={"open": ee.hand.lower, "upper": ee.hand.upper})

    def test_usd_and_firmware_limits(self):
        # P0 §4 in rad (rounded to six decimals), then the independent firmware intervals.
        thumb = [(-.174500, 1.919900, -.087266, 1.832596), (-.349100, .349100, -.314159, .314159),
                 (-.523600, 1.396300, -.436332, 1.308997), (-.349100, .349100, -.314159, .314159),
                 (0., np.deg2rad(100), 0., 1.658063)]
        fingers = [(np.deg2rad(-10), 1.570800, np.deg2rad(-10), 1.466077),
                   (-.349100, .349100, -.314159, .314159), (0., 1.745300, 0., 1.658063),
                   (0., 1.396300, 0., 1.308997)]
        expected = np.array(thumb + fingers * 3 + [(0., .261800, 0., .261799)] + fingers)
        # Both USD stages compose float32 angular velocities in degrees/s.
        four = [921.14, 921.14, 665.6805, 840.2969]
        velocity_deg = [678.426, 678.426, 921.14, 921.14, 665.6804] + four * 3 + [2009.6014] + four
        for ee in self.spec.end_effectors:
            hand = ee.hand
            np.testing.assert_allclose(np.column_stack((hand.lower, hand.upper)), expected[:, :2],
                                       rtol=0, atol=5e-7)
            np.testing.assert_array_equal(np.column_stack((hand.soft_lower, hand.soft_upper)), expected[:, 2:])
            np.testing.assert_allclose(hand.vel_limit, np.deg2rad(np.float32(velocity_deg).astype(float)),
                                       rtol=0, atol=5e-10)

    def test_mounts_and_palm_axes(self):
        base = robodojo_dual_x5()
        self.assertEqual(self.spec.camera("cam_head"), base.camera("cam_head"))
        link6_flange = np.array([[0, 0, 1, .086570], [0, 1, 0, -.000002],
                                 [-1, 0, 0, -.00024363], [0, 0, 0, 1]])
        flange_palm = np.eye(4)
        flange_palm[2, 3] = .0295
        for ee in self.spec.end_effectors:
            self.assertEqual(ee.ee_link, f"{ee.arm}_hand_C_MC")
            np.testing.assert_allclose(np.reshape(ee.T_flange_ee, (4, 4)), link6_flange @ flange_palm)
            R = np.reshape(ee.T_ee_tcp, (4, 4))[:3, :3]
            np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-8)
            self.assertAlmostEqual(np.linalg.det(R), 1.0, places=8)
            # The TCP approach axis is the palm normal; the closing axis runs along the palm's z
            # (the way the thumb and index pads oppose), pointing away from the thumb side.
            self.assertGreater(R[0, 0], .99)
            self.assertGreater(abs(R[2, 1]), .98)
            self.assertEqual((ee.approach_axis, ee.closing_axis), ("x", "y"))
            self.assertEqual(ee.hand.thumb_axis_sign, {"right": 1, "left": -1}[ee.arm])
            wrist = f"cam_{ee.arm}_wrist"
            self.assertEqual(self.spec.camera(wrist), replace(base.camera(wrist), mount=f"{ee.arm}_link6"))

    def test_exclusive_tools_and_action_targets(self):
        gripper = robodojo_dual_x5().end_effectors[0].gripper
        with self.assertRaisesRegex(ValueError, "mutually exclusive"):
            replace(self.ee, gripper=gripper)
        for spec, segment in (
            (self.spec, ActionSegment("hand_joint_pos_abs", "left", 22)),
            (self.spec, ActionSegment("hand_joint_pos_abs", "left_hand", 21)),
            (robodojo_dual_x5(), ActionSegment("hand_joint_pos_abs", "left_hand", 22)),
            (self.spec, ActionSegment("gripper01", "left_hand", 1)),
        ):
            with self.subTest(segment=segment), self.assertRaisesRegex(ValueError, segment.kind):
                replace(spec, action=(segment,))

    def test_layout_and_json_round_trip(self):
        for tactile in (False, True):
            spec = robodojo_dual_x5_sharpa("f" * 64, tactile=tactile)
            self.assertEqual(spec.name, "robodojo_dual_x5_sharpa")
            self.assertEqual((spec.dof, spec.action_dim), (12, 56))
            self.assertEqual(spec.action, (
                ActionSegment("joint_pos_abs", "left", 6), ActionSegment("hand_joint_pos_abs", "left_hand", 22),
                ActionSegment("joint_pos_abs", "right", 6), ActionSegment("hand_joint_pos_abs", "right_hand", 22)))
            self.assertEqual(spec.arms, robodojo_dual_x5("f" * 64).arms)
            self.assertEqual(EmbodimentSpec.from_dict(json.loads(json.dumps(spec.to_dict()))), spec)
            for ee in spec.end_effectors:
                hand = ee.hand
                self.assertEqual((hand.side, hand.kind, hand.model), (ee.arm, "dexterous", "sharpa_w01"))
                self.assertIsNone(ee.gripper)
                self.assertEqual(tuple(hand.fingers), ("thumb", "index", "middle", "ring", "pinky"))
                self.assertEqual(tuple(j for group in hand.fingers.values() for j in group), hand.joints)
                self.assertEqual(hand.default_preset, "open")
                self.assertEqual(set(hand.presets), {"open", "power", "pinch2", "pinch3", "tripod", "point"})
            self.assertEqual(len(spec.tactile), 10 if tactile else 0)
        for ee in robodojo_dual_x5().to_dict()["end_effectors"]:
            self.assertNotIn("hand", ee)

    def test_tactile_declaration(self):
        spec = robodojo_dual_x5_sharpa(tactile=True)
        expected = {f"{ee.name}.{f}": (ee.name, elastomer)
                    for ee in spec.end_effectors for f, (_, elastomer) in ee.hand.tips.items()}
        self.assertEqual({p.name: (p.end_effector, p.link) for p in spec.tactile}, expected)
        for p in spec.tactile:
            self.assertEqual((p.sample_hz, p.samples_per_step), (250., 10))
            self.assertEqual({k: (v["shape"], v["dtype"], v["unit"], v.get("temporal", False))
                              for k, v in p.channels.items()}, {
                "tacmap": ((240, 240), "uint8", "code", False),
                "depth": ((240, 240), "float32", "mm", False),
                "pose": ((7,), "float32", "m,m,m,1,1,1,1", False),
                "force": ((3,), "float32", "N", True), "contact_pos": ((3,), "float32", "m", True),
                "in_contact": ((), "float32", "0/1", True)})

    def pack(self, **kwargs):
        ee = {e.name: ((0, 0, 0), (1, 0, 0, 0)) for e in self.spec.end_effectors}
        return pack_observation(episode=1, step=3, control_dt=.04, max_steps=None,
                                instruction="", task="", q=np.arange(12), ee=ee, cameras={}, **kwargs)

    def test_hand_observation_wire_round_trip(self):
        poses = {e.name: e.hand.presets[p] for e, p in zip(self.spec.end_effectors, ("point", "power"))}
        for hands in (poses, {"right_hand": poses["right_hand"]}, {}):
            h, b = unpack_frame(pack_frame(*self.pack(hands=hands, spec=self.spec)))
            self.assertEqual("hands" in h["proprio"], bool(hands))
            obs = unpack_observation(h, b, spec=self.spec)
            self.assertEqual(obs.hands.keys(), hands.keys())
            for name in hands:
                np.testing.assert_array_equal(obs.hands[name], hands[name])
            np.testing.assert_array_equal(obs.q, np.arange(12))
        h, b, _ = self.pack()
        self.assertNotIn("hands", h["proprio"])
        self.assertEqual(unpack_observation(h, b).hands, {})

    def test_hand_observation_validates_both_directions(self):
        for hands, spec, error in (
            ({"left_hand": [0.] * 21}, self.spec, "22"),
            ({"left_hand": [[0.] * 22]}, self.spec, "22"),
            ({"left_hand": [float("nan")] * 22}, self.spec, "finite"),
            ({"left": [0.] * 22}, self.spec, "declared hand"),
            ({"left_hand": [0.] * 22}, robodojo_dual_x5(), "declared hand"),
            ({"left_hand": [0.] * 22}, None, "embodiment spec"),
        ):
            with self.subTest(hands=hands, spec=getattr(spec, "name", None)):
                with self.assertRaisesRegex(ValueError, error):
                    self.pack(hands=hands, spec=spec)
                h, b, _ = self.pack()
                h["proprio"]["hands"] = hands
                with self.assertRaisesRegex(ValueError, error):
                    unpack_observation(h, b, spec=spec)


class WithFlangeUrdfTests(unittest.TestCase):
    def check_urdf(self, side):
        root = Path(__file__).resolve().parents[1]
        name = f"{side}_sharpa_wave"
        asset = Path("external/sharpa-urdf-usd-xml/wave_01") / name / f"{name}_with_flange.urdf"
        path = root / asset
        if not path.exists() and os.environ.get("AMP_SHARPA_EXTERNAL"):
            path = Path(os.environ["AMP_SHARPA_EXTERNAL"]) / asset.relative_to("external")
        if not path.exists() and (root / ".git").is_file():
            # Linked worktrees share the primary checkout's read-only external assets.
            common = subprocess.check_output(["git", "rev-parse", "--path-format=absolute",
                                              "--git-common-dir"], cwd=root, text=True).strip()
            path = Path(common).parent / asset
        if not path.exists():
            self.skipTest(f"optional W01 URDF absent: {path}")
        robot = ET.parse(path).getroot()
        joints = [j for j in robot.findall("joint") if j.get("type") != "fixed"]
        spec = robodojo_dual_x5_sharpa()
        ee = next(e for e in spec.end_effectors if e.arm == side)
        hand = ee.hand
        self.assertEqual(hand.joints, tuple(j.attrib["name"] for j in joints))
        links = {lk.attrib["name"] for lk in robot.findall("link")}
        parents = {j.find("child").attrib["link"]: j.find("parent").attrib["link"]
                   for j in robot.findall("joint")}
        for finger, group in hand.fingers.items():
            self.assertEqual(group, tuple(j.attrib["name"] for j in joints
                                          if j.attrib["name"].startswith(f"{side}_{finger}_")))
            self.assertEqual(ee.ee_link, joints[hand.joints.index(group[0])].find("parent").attrib["link"])
            tip, elastomer = hand.tips[finger]
            self.assertEqual((tip, elastomer), (f"{side}_{finger}_fingertip", f"{side}_{finger}_elastomer"))
            self.assertTrue({tip, elastomer} <= links)
            self.assertEqual(parents[tip], elastomer)

    def test_left_urdf(self):
        self.check_urdf("left")

    def test_right_urdf(self):
        self.check_urdf("right")
