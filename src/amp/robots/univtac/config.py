"""Control budget and timing; no simulator imports."""
from dataclasses import dataclass, asdict
import json
import math
from pathlib import Path

DEFAULTS = json.loads(Path(__file__).with_name('defaults.json').read_text())

@dataclass(frozen=True)
class ControlConfig:
    budget: int = DEFAULTS['budget']
    physics_steps: int = DEFAULTS['physics_steps']
    physics_dt: float = DEFAULTS['physics_dt']
    wall_s: float = DEFAULTS['wall_s']
    action_type: str = DEFAULTS['action_type']
    # Image arrays are archived every n-th physics step; low-dimensional arrays always are.
    image_every: int = DEFAULTS['image_every']

    def __post_init__(self):
        if any(type(n) is not int or n < 1 for n in (self.budget, self.physics_steps, self.image_every)):
            raise ValueError('budget, physics_steps and image_every must be positive integers')
        if not math.isfinite(self.wall_s) or self.wall_s <= 0 or not math.isclose(self.physics_dt, 1/120):
            raise ValueError('positive finite wall_s and native 120 Hz physics required')
        if self.action_type not in ('qpos', 'ee'):
            raise ValueError('action_type must be qpos or ee')

    @property
    def control_dt(self):
        return self.physics_steps * self.physics_dt

    def manifest(self):
        return {**asdict(self), 'control_dt': self.control_dt,
                'time_basis': 'post_reset_physics',
                'mapping': 'repeat_qpos' if self.action_type == 'qpos' else 'one_ee_motion',
                'ee_duration': 'measured_variable' if self.action_type == 'ee' else None}
