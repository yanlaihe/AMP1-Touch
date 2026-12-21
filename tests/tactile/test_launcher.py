"""Harness server settings reach the simulator independently of any experiment."""
from pathlib import Path
import unittest
from unittest.mock import patch
from amp.eval.robodojo_official import RoboDojoSlot
from amp.robots.robodojo.backend import RoboDojoBackend
from amp.robots.robodojo.client import eval_env
from amp.harnesses.registry import Registry


class LauncherTests(unittest.TestCase):
    def test_base_and_touch_env_and_embodiment(self):
        slot = RoboDojoSlot.__new__(RoboDojoSlot)
        slot.gpu_index, slot.slot_id, slot.server_port = 0, 'test', 25430
        slot.dir, slot.task_set = Path('/tmp/amp-unit'), 'robodojo'
        for suffix, expected in (('', '0'), ('_touch_raw', '1')):
            hs = Registry().load('amp1_basic' + suffix).server
            enabled = str(hs.env.get('tactile', '')).lower() in ('1', 'true', 'yes', 'on')
            spec = slot.spec(hs.info_mode, hs.cameras, enabled)
            self.assertEqual(spec.env['AMP_TACTILE'], expected)
            env = RoboDojoBackend().env(spec)
            self.assertEqual(env['AMP_TACTILE'], expected)
