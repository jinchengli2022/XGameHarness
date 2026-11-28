"""Body-chain transforms shared by all arm planners."""
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from bright2.core.frames import pose_from_xyzrpy, rigid

def frame_chain(xml, frame):
    """Resolve the frozen body chain; do not confuse neutral with base_link."""
    joints = {j.find('child').get('link'): j for j in ET.fromstring(xml).findall('joint')}
    chain = []; link = frame
    while link != 'base_link':
        if link not in joints or len(chain) > len(joints):
            raise ValueError('missing/cyclic base_link to arm chain')
        joint = joints[link]; chain.append(joint); link = joint.find('parent').get('link')
    return list(reversed(chain))


def base_to_frame(xml, frame, state):
    result = np.eye(4)
    for joint in frame_chain(xml, frame):
        origin = joint.find('origin')
        xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()] if origin is not None else [0.] * 3
        rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()] if origin is not None else [0.] * 3
        result = result @ pose_from_xyzrpy(xyz + rpy)
        kind = joint.get('type'); motion = np.eye(4)
        if kind != 'fixed':
            axis = np.array([float(v) for v in joint.find('axis').get('xyz').split()])
            value = state[joint.get('name')]
            if not np.isfinite(value) or not np.isclose(np.linalg.norm(axis), 1):
                raise ValueError('invalid body joint')
            if kind == 'prismatic': motion[:3, 3] = axis * value
            elif kind in ('revolute', 'continuous'): motion[:3, :3] = Rotation.from_rotvec(axis * value).as_matrix()
            else: raise ValueError('unsupported body joint')
        result = result @ motion
    return rigid(result)


def base_to_arm(xml, side, state):
    return base_to_frame(xml, side + "_arm_base_link", state)
