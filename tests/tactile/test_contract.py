"""Embodiment compatibility, typed blobs and isolation of malformed tactile inputs."""
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
import unittest

import numpy as np

from amp.contracts.embodiment import EmbodimentSpec, TactileSpec
from amp.contracts.tactile import TactileFrame
from amp.link.obs import unpack_observation
from amp.link import wire
from amp.robots.robodojo.embodiment import robodojo_dual_x5
from .helpers import frames, packed, observation


class ContractTests(unittest.TestCase):
    def test_baseline_dictionary_and_sha_are_byte_identical(self):
        # Snapshot of the original Apple ml-amp d887c5f dual X5 wire contract.
        snapshot = json.loads(Path(__file__).with_name("dual_x5.json").read_text())
        baseline = EmbodimentSpec.from_dict(snapshot["spec"])
        current = robodojo_dual_x5()
        self.assertEqual(current.to_dict(), baseline.to_dict())
        self.assertEqual(current.sha256(), snapshot["sha"])
        self.assertNotIn('tactile', current.to_dict())
        self.assertEqual(EmbodimentSpec.from_dict(current.to_dict()).sha256(), snapshot["sha"])

    def test_tactile_declaration_round_trip_and_validation(self):
        spec = robodojo_dual_x5(tactile=True)
        self.assertEqual(len(spec.tactile), 4)
        self.assertEqual(spec.to_dict(), EmbodimentSpec.from_dict(spec.to_dict()).to_dict())
        self.assertEqual(spec.tactile[-1].name, 'right_hand.link8')
        self.assertEqual(spec.tactile[0].channels['pressure']['unit'], 'N/cell')
        for hand in spec.end_effectors:
            # Padded fingers stop at 0.932 on nothing (Tool.holds: reading <= held_below means held).
            self.assertEqual((hand.gripper.closed_empty, hand.gripper.held_below), (0.932, 0.915))
            self.assertGreater(0.9283, hand.gripper.held_below)  # settling transient seen in store_tools
        for hand in robodojo_dual_x5().end_effectors:
            self.assertEqual((hand.gripper.closed_empty, hand.gripper.held_below), (1.0, 0.999))
        for kwargs in ({'sample_hz': float('nan')}, {'grid': (0, 12)}, {'max_contacts': 0}, {'name': 'left/link7'}):
            with self.assertRaises(ValueError):
                replace(spec.tactile[0], **kwargs)
        with self.assertRaises(ValueError):
            replace(spec, tactile=(replace(spec.tactile[0], end_effector='missing'),))

    def test_binary_round_trip_and_small_header(self):
        h, b, e = packed(frames())
        self.assertIn('rgb/cam', b)
        self.assertIn('depth/cam', b)
        self.assertIn('tactile/left_hand.link7/wrench_pad', b)
        self.assertEqual(set(h['tactile']['left_hand.link7']), {'available', 'reason', 'T_tcp_pad'})
        obs = observation(frames())
        self.assertIsInstance(obs.tactile['left_hand.link7'], TactileFrame)
        f = obs.tactile['right_hand.link8']
        np.testing.assert_allclose(f.T_tcp_pad[:3, 3], [0, 0, .02], atol=1e-7)
        np.testing.assert_allclose(f.arrays['t_rel_s'], np.arange(-9, 1) * .004, atol=1e-8)
        self.assertEqual(f.arrays['wrench_pad'].shape, (10, 6))
        self.assertEqual(f.arrays['contact_truncated'].shape, ())
        self.assertEqual(f.valid['pressure'].shape, ())
        self.assertTrue(f.valid['wrench_pad'].all())
        self.assertTrue(np.isnan(f.arrays['contact_points']).all())
        self.assertIsNotNone(obs.cameras['cam'].depth)

    def test_bad_channel_preserves_camera_and_other_pads(self):
        h, b, e = packed(frames())
        for bad in (np.ones((1,), np.float32), np.full((10, 6), np.inf, np.float32)):
            corrupt = {**b, 'tactile/left_hand.link7/wrench_pad': bad}
            hh, bb = wire.unpack_frame(wire.pack_frame(h, corrupt, e))
            obs = unpack_observation(hh, bb)
            self.assertFalse(obs.tactile['left_hand.link7'].available)
            self.assertIn('invalid_tactile_data', obs.tactile['left_hand.link7'].reason)
            self.assertTrue(obs.tactile['right_hand.link7'].available)
            self.assertTrue(obs.cameras['cam'].image)

    def test_missing_callback_is_not_a_zero_force(self):
        obs = observation(frames(received=False))
        for f in obs.tactile.values():
            self.assertFalse(f.available)
            self.assertIn('contact_report_not_received', f.reason)
            self.assertFalse(f.valid['wrench_pad'].any())
            self.assertTrue(np.isnan(f.arrays['wrench_pad']).all())

    def test_empty_first_frame_and_missing_channel(self):
        obs = observation({'left_hand.link7': TactileFrame(reason='no_physics_samples')})
        self.assertFalse(obs.tactile['left_hand.link7'].available)
        fs = frames()
        del fs['left_hand.link7'].arrays['pressure']
        del fs['left_hand.link7'].valid['pressure']
        f = observation(fs).tactile['left_hand.link7']
        self.assertTrue(np.isnan(f.arrays['pressure']).all())
        self.assertFalse(f.valid['pressure'])
        self.assertIn('missing_channel: pressure', f.reason)

    def test_declared_grid_controls_validation_without_per_frame_schema(self):
        from amp.contracts.tactile import spatial_shapes
        from amp.robot_server.tactile import TactileState

        spec = TactileSpec('left_hand.link7', 'left_hand', 'left_link7', grid=(4, 3), markers=(2, 2), max_contacts=5)
        f = frames()['left_hand.link7']
        for name, shape in spatial_shapes(spec).items():
            f.arrays[name] = np.zeros(shape, np.float32)
        h, b, e = packed({'left_hand.link7': f})
        h, b = wire.unpack_frame(wire.pack_frame(h, b, e))
        obs = unpack_observation(h, b, tactile_specs=(spec,))
        self.assertTrue(obs.tactile[spec.name].available)
        state = TactileState()
        state.ingest(obs.tactile, frame_seq=1, step=1, sim_time=.04)
        self.assertEqual(state.arrays()['pressure'].shape, (1, 4, 3))
