"""Same control JSONL / camera directories as the RoboDojo recorder, plus lossless physics NPZ."""
import json
import time
from pathlib import Path
import numpy as np
from PIL import Image
from amp.link.wire import jsonable
from amp.robots.univtac.tactile import array

# Arrays with more elements than this are images, thinned by ControlConfig.image_every.
IMAGE_MIN_SIZE = 4096


def write_json(path, value):
    Path(path).write_text(json.dumps(jsonable(value), indent=2, allow_nan=False) + '\n')


class EpisodeRecorder:
    def __init__(self, task, out, config, *, task_name, seed):
        self.task, self.out, self.config = task, Path(out), config
        self.out.mkdir(parents=True, exist_ok=True)
        self.controls = (self.out / 'control-steps.jsonl').open('x')
        self.physics = (self.out / 'physics-frames.jsonl').open('x')
        self.started = time.monotonic()
        self.control = self.physics_step = 0
        self.last_recorded = -1
        self.last_action = self.native_action = self.action_type = None
        self.on_physics = None
        self.first_success_step = self.first_success_time_s = None
        self.official_step_lim = int(task.cfg.step_lim)
        self.original_step = task._step
        self.override = task.__dict__.get('_step')
        task._step = self.recorded_step
        self.closed = False
        write_json(self.out / 'episode.json', {'benchmark': 'univtac', 'task': task_name, 'seed': seed,
            'official_reset': True, 'pre_move_in_reset': True, 'recording_phase': 'after_official_reset',
            'official_step_lim': self.official_step_lim, 'timing': config.manifest()})

    @property
    def sim_time(self):
        return self.physics_step * self.config.physics_dt

    def recorded_step(self, *args, **kwargs):
        before = self.task._physics_step_count
        value = self.original_step(*args, **kwargs)
        count = self.task._physics_step_count - before
        if count != 1:
            raise RuntimeError(f'expected one physics step, got {count}; decimation must be 1')
        self.physics_step += 1
        obs = self.task._get_observations()
        folder = self.out / 'physics'; folder.mkdir(exist_ok=True)
        path = folder / f'{self.physics_step:08d}.npz'
        images = self.physics_step % self.config.image_every == 0
        arrays = {f'{group}/{name}/{channel}': a for group, key in (
            ('tactile', 'tactile'), ('camera', 'observation')) for name, channels in obs[key].items()
            for channel, v in channels.items() for a in (array(v),) if images or a.size <= IMAGE_MIN_SIZE}
        np.savez_compressed(path, **arrays)
        self.physics.write(json.dumps({'physics_step': self.physics_step, 'control_step': self.control,
            'time_s': self.sim_time, 'arrays': str(path.relative_to(self.out)), 'images': images}) + '\n')
        self.physics.flush()
        if self.on_physics:
            self.on_physics()
        return value

    def observe(self, obs, action=None, native_action=None, action_type=None):
        success = bool(self.task.check_success())
        early = bool(self.task.check_early_stop())
        if success and self.first_success_step is None:
            self.first_success_step, self.first_success_time_s = self.control, self.sim_time
        if self.last_recorded == self.control:
            return success, early
        folder = self.out / 'cameras'; folder.mkdir(exist_ok=True)
        cameras = {}
        for name, cam in obs['observation'].items():
            path = folder / f'{self.control:05d}-{name}.png'
            Image.fromarray(array(cam['rgb'])[..., :3].astype(np.uint8)).save(path)
            cameras[name] = str(path.relative_to(self.out))
        objects = {name: array(actor.get_pose().tolist())
                   for name, actor in self.task._actor_manager.actors.items()}
        row = {'control_step': self.control, 'time_s': self.sim_time, 'physics_last': self.physics_step,
            'official_success': success, 'check_early_stop': early, 'metadata': self.task.metadata,
            'gt_objects': objects, 'gripper_qpos_m': array(self.task._robot_manager.get_gripper_qpos_all()),
            'state': {k: array(v) for k, v in obs['embodiment'].items()},
            'action': self.last_action if action is None else action,
            'native_action': self.native_action if native_action is None else native_action,
            'action_type': self.action_type if action_type is None else action_type, 'cameras': cameras,
            'first_success_step': self.first_success_step, 'first_success_time_s': self.first_success_time_s}
        self.controls.write(json.dumps(jsonable(row), allow_nan=False) + '\n'); self.controls.flush()
        self.last_recorded = self.control
        return success, early

    def finish(self, reason):
        result = {'official_success': self.first_success_step is not None,
            'first_success_step': self.first_success_step, 'first_success_time_s': self.first_success_time_s,
            'steps': self.control, 'sim_time_s': self.sim_time, 'physics_steps': self.physics_step,
            'wall_s': time.monotonic() - self.started, 'end_reason': reason,
            'official_step_lim': self.official_step_lim, 'budget': self.config.budget}
        write_json(self.out / 'result.json', result)
        return result

    def close(self):
        if self.closed: return
        self.closed = True
        if self.override is None: del self.task._step
        else: self.task._step = self.override
        self.controls.close(); self.physics.close()
