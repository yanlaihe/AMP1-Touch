"""Allowlisted model observations: actor truth and task metadata never enter the link."""
import numpy as np
from scipy.spatial.transform import Rotation
from amp.link.obs import pack_observation
from amp.link.pointcloud import CameraModel
from .tactile import array, frames


def pose_matrix(pose):
    pose = array(pose).reshape(7)
    T = np.eye(4)
    T[:3, 3] = pose[:3]
    T[:3, :3] = Rotation.from_quat(pose[[4, 5, 6, 3]]).as_matrix()
    return T


def proprio(task, obs):
    manager = task._robot_manager
    joints = array(obs['embodiment']['joint']).reshape(-1)
    ids = getattr(manager, 'joint_name_to_id', None)
    from .embodiment import JOINTS
    q = joints[[ids[n] for n in JOINTS]] if ids else joints[:7]
    hand = pose_matrix(obs['embodiment']['ee'])
    # The link carries the hand/EE pose; the server applies the declared .131 m TCP offset.
    quat = Rotation.from_matrix(hand[:3, :3]).as_quat()[[3, 0, 1, 2]]
    return q, float(np.clip(1 - manager.get_gripper_qpos() / .039, 0, 1)), hand[:3, 3], quat


def pack(task, obs, spec, *, episode, step, budget, sim_time, physics_step):
    robot = task._robot_manager.robot.data
    base = pose_matrix(np.r_[array(robot.root_link_pos_w).reshape(-1)[:3],
                             array(robot.root_link_quat_w).reshape(-1)[:4]])
    cameras = {}
    for c in spec.cameras:
        raw = obs['observation'][c.name]
        data = task._camera_manager.cameras[c.name].data
        world = pose_matrix(np.r_[array(data.pos_w).reshape(-1)[:3],
                                  array(data.quat_w_ros).reshape(-1)[:4]])
        model = CameraModel(c.name, c.width, c.height, array(data.intrinsic_matrices)[0], np.linalg.inv(base) @ world)
        cameras[c.name] = (model, array(raw['rgb'])[..., :3],
                          array(raw['depth']) if 'depth' in raw else None)
    q, grip, pos, quat = proprio(task, obs)
    header, blobs, encodings = pack_observation(episode=episode, step=step, control_dt=spec.control_dt,
        max_steps=budget, instruction=task.instruction, task=task.__class__.__module__.split('.')[-1],
        q=q, ee={'hand': (pos, quat)}, grippers={'hand': grip}, cameras=cameras,
        tactile=frames(obs.get('tactile', {}), spec.tactile, physics_step=physics_step), gt=None)
    header['sim_time'] = sim_time
    return header, blobs, encodings
