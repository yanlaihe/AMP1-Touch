"""AMP local slot backend; its parent launcher never imports Isaac."""
from dataclasses import dataclass, field
from pathlib import Path
import os
import sys
from amp.robots.base import pythonpath, ISAAC_ABSENT
from amp.robots.robolab.records import ingest_results, result_artifacts
from .config import ControlConfig
from .description import load_description
from .embodiment import embodiment

@dataclass(frozen=True)
class UniVTACBackend:
    univtac_root: str
    python: str
    seeds_file: str
    seed: int | None = None
    task_config: str = 'demo'
    control: ControlConfig = field(default_factory=ControlConfig)
    name: str = field(default='univtac', init=False)
    task_sets = ('univtac',)

    @property
    def declared(self):
        return embodiment(*load_description(self.univtac_root), config=self.control)

    def command(self, slot, server_url):
        if not slot.results_dir: raise ValueError('UniVTAC needs a results directory')
        cmd = [sys.executable, '-m', 'amp.robots.univtac', '--server', server_url,
            '--output-dir', slot.results_dir, '--univtac-root', self.univtac_root,
            '--univtac-python', self.python, '--seeds-file', self.seeds_file,
            '--task-config', self.task_config, '--budget', str(self.control.budget),
            '--physics-steps', str(self.control.physics_steps), '--wall-s', str(self.control.wall_s),
            '--action-type', self.control.action_type, '--image-every', str(self.control.image_every)]
        if self.seed is not None: cmd += ['--seed', str(self.seed)]
        return cmd

    def python_for(self, task_set): return self.python
    def cwd(self, slot): return None
    def warmup(self): return None
    def wipe_on_exit(self, slot): return ()
    def env_unset(self, slot): return ISAAC_ABSENT
    def env(self, slot):
        return {**slot.env, 'PYTHONPATH': pythonpath(), 'PYTHONDONTWRITEBYTECODE': '1',
                'PYTHONUNBUFFERED': '1'}
    def ingest(self, episode, tracer): ingest_results('robot/univtac', episode, tracer)
    def artifacts(self, episode): return result_artifacts(episode)
