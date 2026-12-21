"""Harness isolation and opt-in configuration."""
import json
from pathlib import Path
import shutil
import tempfile
import unittest
from amp.contracts.server import ServerConfig
from amp.harnesses import overlays
from amp.harnesses.registry import Registry
from amp.robot_server.config import from_config
ROOT = Path(__file__).resolve().parents[2]
BASE = 'amp1_basic_rgb_only_nocal_rdrecipe_rdnotes'

class TactileHarnessTests(unittest.TestCase):
    def test_materialized_pair_and_regeneration(self):
        from amp.gateway.policy import load_policy
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ('amp1_basic', '_sdk_amp1_basic'):
                shutil.copytree(ROOT / 'src/amp/harnesses' / name, root / name,
                                ignore=shutil.ignore_patterns('__pycache__'))
            registry = Registry(root)
            base = registry.load(BASE)
            touch = registry.load(BASE + '_touch_raw')
            for doc in (registry.reference_text(base), (root / BASE / 'perception.md').read_text()):
                self.assertNotRegex(doc.lower(), 'tactile|fingertip touch|touch_raw')
            self.assertNotIn('tactile', base.server.env)
            self.assertEqual(touch.server.env['tactile'], 'true')
            self.assertIn(overlays.load('touch_raw')['reference'], registry.reference_text(touch))
            self.assertTrue(base.version.startswith('8.'))
            self.assertTrue(touch.version.startswith('8.'))
            for spec in (base, touch):
                policy = load_policy(root / spec.name / 'routes.json')
                self.assertEqual(policy.key('GET', 'api/agent/tactile'), 'api/agent/tactile')
                self.assertIsNone(policy.key('POST', 'api/agent/tactile'))
                self.assertNotIn('api/agent/tactile', policy.executes)
            manifest = root / BASE / 'manifest.json'
            old = json.loads(manifest.read_text())
            old['version'] = '7.old'
            manifest.write_text(json.dumps(old))
            (root / BASE / 'perception.md').write_text('stale tactile text')
            overlays.materialize(BASE, root)
            self.assertNotIn('tactile', (root / BASE / 'perception.md').read_text())

    def test_config_defaults_types_and_strict(self):
        from amp.agents.models import strict_harness_problem
        self.assertFalse(from_config(ServerConfig(port=0, state_dir='/tmp')).tactile)
        for value in (True, 'true'):
            self.assertTrue(from_config(ServerConfig(port=0, state_dir='/tmp', extra={'tactile': value})).tactile)
        registry = Registry()
        for suffix in ('', '_touch_raw'):
            spec = registry.load('amp1_basic_noperc_rgb_only_nocal' + suffix)
            problem = strict_harness_problem(spec, json.loads(registry.path(spec, spec.route_policy).read_text()))
            if suffix:
                self.assertIn('tactile', problem)
            else:
                self.assertIsNone(problem)
