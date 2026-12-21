"""Official Policy interface; in-memory hooks only, installed after official reset/pre_move."""
import time
import numpy as np
from scipy.spatial.transform import Rotation
from amp.contracts.embodiment import CameraSpec
from amp.link.client import LinkClient
from amp.robots.univtac.config import ControlConfig
from amp.robots.univtac.description import load_description
from amp.robots.univtac.embodiment import embodiment
from amp.robots.univtac.frames import pack
from amp.robots.univtac.tactile import array
from amp.experiments.univtac.recorder import EpisodeRecorder

GRIP_OPEN = .039  # Franka finger qpos at full opening (robot_cfg gripper_max_qpos)
GRIP_CLOSED = .999  # gripper01 at or above this is a force-limited close; below is an explicit width



class WallLimit(TimeoutError):
    pass


class DeadlineLink(LinkClient):
    """Bound long polls by the same wall deadline as native physics."""
    def _post(self, path, *args, **kwargs):
        if path != '/sim/end':
            remaining = self.deadline - self.clock()
            if remaining <= 0: raise WallLimit('AMP wall limit')
            kwargs['timeout_s'] = min(kwargs.get('timeout_s') or self.timeout_s, remaining)
        try:
            return super()._post(path, *args, **kwargs)
        except Exception:
            if path != '/sim/end' and self.clock() >= self.deadline:
                raise WallLimit('AMP wall limit') from None
            raise


class Policy:
    def __init__(self, args, *, link=None, clock=time.monotonic, tensor=None):
        self.args, self.link, self.clock, self.tensor = args, link, clock, tensor
        if args.get('sim_check') and link is None:
            from amp.experiments.univtac.sim_check import HoldLink
            self.link = HoldLink()
        self.config = ControlConfig(**args.get('control', {}))
        self.recorder = self.task = self.grip_hold = None
        self.done = False

    def reset(self):
        if self.recorder: self.close()
        self.task = self.recorder = self.grip_hold = None
        self.done = False

    def encode_obs(self, observation):
        return pack(self.task, observation, self.spec, episode=self.args.get('episode', 0),
            step=self.recorder.control, budget=self.config.budget, sim_time=self.recorder.sim_time,
            physics_step=self.recorder.physics_step)

    def _attach(self, task, obs):
        if task.cfg.decimation != 1 or not np.isclose(task.cfg.sim.dt, self.config.physics_dt):
            raise ValueError('UniVTAC requires native 120 Hz / decimation=1')
        self.task = task
        desc, velocities = load_description(self.args['univtac_root'], urdf=self.args.get('urdf'))
        cameras = [CameraSpec(c.name, c.width, c.height, mount='panda_hand' if c.name == 'wrist' else 'root',
            role='wrist' if c.name == 'wrist' else 'scene', depth='depth' in obs['observation'][c.name])
            for c in task.cfg.cameras if c.name in obs['observation']]
        self.spec = embodiment(desc, velocities, config=self.config, cameras=cameras)
        self.description = desc
        self.recorder = EpisodeRecorder(task, self.args['archive'], self.config,
            task_name=self.args['task_name'], seed=self.args['seed'])
        self.deadline = self.clock() + self.config.wall_s
        self.recorder.on_physics = self._check_wall
        # The official pre_move grasps adaptively; keep that width instead of squeezing to zero.
        qpos = float(np.mean(array(task._robot_manager.get_gripper_qpos_all())))
        self.grip_hold = qpos if qpos < GRIP_OPEN * .9 else None
        # Official loop and take_action both check this; retain its original value only in records.
        task.cfg.step_lim = 2**63 - 1
        if self.link is None:
            self.link = DeadlineLink(self.args['server'], client='univtac', client_id=self.args['client_id'],
                embodiment=self.spec, robot=(desc, {}), on_wait=self._check_wall, max_retries=0,
                timeout_s=min(30., self.config.wall_s))
            self.link.clock, self.link.deadline = self.clock, self.deadline
        else:
            self.link.embodiment, self.link.robot = self.spec, (desc, {})
        if isinstance(self.link, LinkClient):
            self.link._request_id = self.args.get('request_id', 0)
        self.link.hello()
        self.link.begin_episode(self.args.get('episode', 0), task=self.args['task_name'],
            instruction=task.instruction, max_steps=self.config.budget, control_dt=self.config.control_dt,
            job_id=self.args.get('job_id'))
        return self.recorder.observe(obs)

    def _check_wall(self):
        if self.clock() >= self.deadline:
            raise WallLimit('AMP wall limit')

    def _native(self, action):
        action = np.asarray(action, dtype=np.float32)
        if action.shape != (8,) or not np.isfinite(action).all() or not 0 <= action[-1] <= 1:
            raise ValueError('AMP action must be seven joints and gripper01')
        # Closed is a force-limited hold: once both gels press to the official adaptive-grasp
        # depth the width is latched (see _latch_grip); open or partial commands stay linear.
        if action[-1] < GRIP_CLOSED: self.grip_hold = None
        grip = self.grip_hold if self.grip_hold is not None else GRIP_OPEN * (1 - action[-1])
        if self.config.action_type == 'qpos': return np.r_[action[:7], grip].astype(np.float32)
        from amp.geometry.embodiment import Embodiment
        model = Embodiment(self.spec, self.description, {})
        T = model.arms['arm'].fk_flange(action[:7])
        return np.r_[T[:3, 3], Rotation.from_matrix(T[:3, :3]).as_quat()[[3, 0, 1, 2]], grip].astype(np.float32)

    def _latch_grip(self, task):
        """Official adaptive-grasp stop: every gel pressed to cfg.adaptive_grasp_depth_threshold (mm)."""
        threshold = getattr(task.cfg, 'adaptive_grasp_depth_threshold', None)
        if threshold is None: return False
        depth = array(task._tactile_manager.get_press_depth())
        if not (depth.size and np.all(depth >= float(threshold))): return False
        self.grip_hold = float(np.mean(array(task._robot_manager.get_gripper_qpos_all())))
        return True

    def eval(self, task, observation):
        if self.done: return
        try:
            if self.task is None:
                success, early = self._attach(task, observation)
                if success or early:
                    return self._finish('success' if success else 'early_stop')
            self._check_wall()
            if self.recorder.control >= self.config.budget: return self._finish('budget_exhausted')
            action = self.link.step(*self.encode_obs(observation))
            self._check_wall()
            if self.link.finish is not None: return self._finish('model_report')
            native = self._native(action)
            if self.tensor:
                native_tensor = self.tensor(native)
            else:
                import torch
                native_tensor = torch.as_tensor(native, device=task.device, dtype=torch.float32)
            self.recorder.control += 1
            self.recorder.last_action, self.recorder.native_action = action, native
            self.recorder.action_type = self.config.action_type
            count = self.config.physics_steps if self.config.action_type == 'qpos' else 1
            for _ in range(count):
                self._check_wall()
                task.take_action(native_tensor, action_type=self.config.action_type)
                if action[-1] >= GRIP_CLOSED and self.grip_hold is None and self._latch_grip(task):
                    native = self._native(action)
                    native_tensor = self.tensor(native) if self.tensor else torch.as_tensor(
                        native, device=task.device, dtype=torch.float32)
                    self.recorder.native_action = native
                # Official stop-on-success is checked after every native take_action.
                if task.eval_success or bool(task.check_early_stop()): break
            success, early = self.recorder.observe(task._get_observations(), action, native, self.config.action_type)
            if success or task.eval_success: return self._finish('success')
            if early: return self._finish('early_stop')
            if self.recorder.control >= self.config.budget: return self._finish('budget_exhausted')
        except WallLimit:
            if self.recorder.control > self.recorder.last_recorded:
                # A partial control still has a flushed truth row.
                self.recorder.observe(task._get_observations())
            return self._finish('wall_timeout')
        except BaseException:
            if self.recorder and not self.done:
                self.recorder.finish('infrastructure_error')
                self.recorder.close()
            raise

    def _finish(self, reason):
        self.done = True
        result = self.recorder.finish(reason)
        # End the unmodified outer loop without manufacturing success/early_stop predicates.
        self.task.cfg.step_lim = self.task.take_action_cnt
        self.task.eval_success = result['official_success']
        try:
            self.link.end_episode(self.args.get('episode', 0), reason=reason, result={
                'success': result['official_success'], 'score': float(result['official_success']),
                'steps': result['steps']})
        finally:
            self.recorder.close()
            result['link_request_id'] = getattr(self.link, '_request_id', 0)
            if self.args.get('sim_check'):
                result['sdk_reads'] = self.link.reads
            from amp.experiments.univtac.recorder import write_json
            write_json(self.recorder.out / 'result.json', result)
        return result

    def close(self):
        if self.recorder:
            self.recorder.close()
            self.task.cfg.step_lim = self.recorder.official_step_lim
        close = getattr(self.link, 'close', None)
        if close:
            close()
