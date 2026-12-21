"""Physical sensor fixtures, independent of Isaac and archived calibration scripts."""
from dataclasses import replace
import numpy as np
from amp.tactile.config import FingertipConfig
from amp.tactile.model import compute_step
from amp.tactile.sampling import frames_from_samples
from amp.robots.robodojo.tactile import PADS
from amp.link.obs import pack_observation, unpack_observation
from amp.link.pointcloud import CameraModel
from amp.link import wire


def frames(last=10, received=True):
    config = replace(FingertipConfig(), pads=PADS, wrist_pads=PADS[:2])
    samples = []
    for step in range(last - 9, last + 1):
        left, right = np.eye(4, dtype=np.float32), np.eye(4, dtype=np.float32)
        right[0, 3] = 1.
        poses = {p: (left if p.startswith('left') else right).copy() for p in PADS}
        for T in poses.values():
            T[2, 3] += .02
        samples.append(compute_step({'step': step, 'time_s': step * .004, 'dt': .004,
            'contacts': [], 'contact_report_received': received, 'pad_frames': poses,
            'tcp_frames': {'left_hand': left, 'right_hand': right}, 'tcp_frame': left}, config))
    return frames_from_samples(samples, PADS, last * .004)


def packed(sensor=None, step=1):
    cam = CameraModel('cam', 8, 6, np.eye(3), np.eye(4))
    return pack_observation(episode=1, step=step, control_dt=.04, max_steps=100,
        instruction='Official three-tube instruction', task='insert_tubes', q=np.zeros(7, np.float32),
        gripper=0., ee_pos=np.zeros(3, np.float32), ee_quat=np.array([1, 0, 0, 0], np.float32),
        cameras={'cam': (cam, np.zeros((6, 8, 3), np.uint8), np.ones((6, 8), np.float32))},
        tactile=sensor)


def observation(sensor=None, step=1):
    h, b, e = packed(sensor, step)
    h, b = wire.unpack_frame(wire.pack_frame(h, b, e))
    return unpack_observation(h, b)
