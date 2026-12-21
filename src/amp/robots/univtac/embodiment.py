"""Single Franka arm; kinematics from TacEx, camera identities from the resolved task."""
import numpy as np
from amp.contracts.embodiment import (ArmSpec, CameraSpec, TactileSpec, Kinematics, GripperSpec,
    EndEffectorSpec, EmbodimentSpec, ActionSegment, DriveSpec, WorkspaceSpec)
from amp.link.robot import description_sha256
from .config import ControlConfig
from .tactile import PADS, channel_layout

NAME = 'univtac_franka_gsmini'
JOINTS = tuple(f'panda_joint{i}' for i in range(1, 8))
HOME = (0., 0., 0., -2.46, 0., 2.5, .741)


def embodiment(description, velocities, *, config=None, cameras=None, tactile=True):
    config = config or ControlConfig()
    by_name = {j.name: j for j in description.joints}
    arm = ArmSpec('arm', JOINTS, tuple(by_name[n].limits[0] for n in JOINTS),
        tuple(by_name[n].limits[1] for n in JOINTS), tuple(velocities[n] for n in JOINTS), HOME,
        'panda_link0', 'panda_hand', Kinematics('chain', description_sha256(description, {})))
    eye = tuple(np.eye(4).ravel())
    tcp = np.eye(4); tcp[2, 3] = .131
    hand = EndEffectorSpec('hand', 'arm', 'panda_hand', eye, tuple(tcp.ravel()),
        GripperSpec(stroke_m=.078, max_width_m=.078,
            finger_joints=('panda_finger_joint1', 'panda_finger_joint2'),
            finger_open=(.039, .039), finger_closed=(0., 0.)), closing_axis='y', approach_axis='z')
    if cameras is None:
        cameras = (CameraSpec('head', 480, 270), CameraSpec('wrist', 480, 270, mount='panda_hand', role='wrist'))
    pads = tuple(TactileSpec(name, 'hand', f'gelsight_mini_case_{side}', grid=(240, 320), markers=(9, 7),
        sample_hz=120., samples_per_step=config.physics_steps, channels=channel_layout())
        for name, side in zip(PADS, ('left', 'right'))) if tactile else ()
    return EmbodimentSpec(NAME, (arm,), (hand,), tuple(cameras),
        (ActionSegment('joint_pos_abs', 'arm', 7), ActionSegment('gripper01', 'hand', 1)),
        config.control_dt, drive=DriveSpec(), workspace=WorkspaceSpec(), tactile=pads)
