"""Read the TacEx Franka URDF without importing Isaac/TacEx."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from amp.contracts.embodiment import RobotDescription, JointSpec, LinkSpec

URDF = 'third_party/TacEx/source/tacex_assets/tacex_assets/data/Robots/Franka/GelSight_Mini/Gripper/panda_arm_hand/panda_arm_hand.urdf'


def load_description(root=None, *, urdf=None):
    path = Path(urdf) if urdf else Path(root) / URDF
    tree = ET.parse(path).getroot()
    joints, velocities = [], {}
    for j in tree.findall('joint'):
        origin = j.find('origin')
        T = np.eye(4)
        if origin is not None:
            T[:3, 3] = [float(x) for x in origin.get('xyz', '0 0 0').split()]
            T[:3, :3] = Rotation.from_euler('xyz', [float(x) for x in origin.get('rpy', '0 0 0').split()]).as_matrix()
        limit, axis = j.find('limit'), j.find('axis')
        limits = (0., 0.) if limit is None else (float(limit.get('lower', 0)), float(limit.get('upper', 0)))
        velocities[j.get('name')] = 0. if limit is None else float(limit.get('velocity', 0))
        joints.append(JointSpec(j.get('name'), j.get('type'), j.find('parent').get('link'),
            j.find('child').get('link'), tuple(T.ravel()),
            tuple(float(x) for x in axis.get('xyz').split()) if axis is not None else (0, 0, 1), limits))
    links = tuple(LinkSpec(l.get('name')) for l in tree.findall('link'))
    roots = {l.name for l in links} - {j.child for j in joints}
    if len(roots) != 1:
        raise ValueError('TacEx URDF must be one tree')
    return RobotDescription(roots.pop(), links, tuple(joints)), velocities
