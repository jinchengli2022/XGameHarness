import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np

from bright2.core.calibration import build_urdf_calibration, validate_fixed_body, validate_urdf_model
from bright2.core.frames import pose_from_xyzrpy
from bright2.core.motion.geometry import base_to_frame
from bright2.adapters.ex001.context import RosBackend
from bright2.contracts import CapabilityError
from tests.unit.test_robot_motion import urdf
from tools.calibration.update_urdf import update

HEAD = 'camera_head_front_color_optical_frame'


def model():
    root = ET.fromstring('<robot name="calibration"/>')
    for side in ('left', 'right'):
        root.extend(ET.fromstring(urdf(side)))
    for name, parent, child, kind, xyz, rpy, axis in [
        ('lift_joint', 'base_link', 'lift', 'prismatic', '0 0 0', '0 0 0', '0 0 1'),
        ('head_yaw_joint', 'lift', 'head', 'revolute', '.1 0 .5', '0 0 0', '0 0 1'),
        ('optical', 'head', HEAD, 'fixed', '.1 .02 .05', '-1.5707963267948966 0 -1.5707963267948966', '1 0 0'),
        ('left_mount', 'lift', 'left_arm_base_link', 'fixed', '0 .3 .2', '0 0 .1', '1 0 0'),
        ('right_mount', 'lift', 'right_arm_base_link', 'fixed', '0 -.3 .2', '0 0 -.1', '1 0 0')]:
        root.append(ET.fromstring(f'<joint name="{name}" type="{kind}"><parent link="{parent}"/>'
            f'<child link="{child}"/><origin xyz="{xyz}" rpy="{rpy}"/><axis xyz="{axis}"/></joint>'))
    return ET.tostring(root, encoding='unicode')


class UrdfCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.xml = model()
        self.state = {'lift_joint': .53, 'head_yaw_joint': .31}
        self.camera = {'frame_id': HEAD, 'K': [[500, 0, 320], [0, 500, 240], [0, 0, 1]],
                       'D': [0.] * 5, 'width': 640, 'height': 480, 'distortion_model': 'plumb_bob'}
        self.solution = build_urdf_calibration(self.xml, self.state, self.camera, [.214, 0., -.006], 'a'*64)

    def test_optical_neutral_direction_and_tcp_are_distinct(self):
        base_head = (pose_from_xyzrpy([0, 0, .53, 0, 0, 0])
                     @ pose_from_xyzrpy([.1, 0, .5, 0, 0, .31])
                     @ pose_from_xyzrpy([.1, .02, .05, -np.pi/2, 0, -np.pi/2]))
        np.testing.assert_allclose(self.solution['T_base_head'], base_head, atol=1e-12)
        point = np.array([.4, -.08, .6, 1.])
        for side, sign in [('left', 1), ('right', -1)]:
            neutral = (pose_from_xyzrpy([0, 0, .53, 0, 0, 0])
                       @ pose_from_xyzrpy([0, sign*.3, .2, 0, 0, sign*.1])
                       @ pose_from_xyzrpy([.6, 0, 0, 0, 0, 0]))
            mapping = self.solution['pairs'][side]['robot_mapping_candidate']
            head_neutral = np.array(mapping['T_head_neutral_candidate'])
            np.testing.assert_allclose(base_head @ head_neutral, neutral, atol=1e-12)
            np.testing.assert_allclose(neutral @ np.linalg.inv(head_neutral) @ point, base_head @ point)
            np.testing.assert_allclose(np.array(mapping['T_link6_tcp_assumed'])[:3, 3], [.214, 0, -.006])

    def test_non_home_body_allowed_arm_movement_does_not_change_snapshot(self):
        other = dict(self.state, left_arm_joint1=1.2, right_arm_joint6=-.8)
        validate_fixed_body(self.solution, other)
        solution = build_urdf_calibration(self.xml, other, self.camera, [.214, 0., -.006], 'a'*64)
        self.assertEqual(solution['pairs'], self.solution['pairs'])
        backend = RosBackend.__new__(RosBackend); backend.solution = solution
        backend.check_calibrated_body(other)
        for name, value in [('lift_joint', .54), ('head_yaw_joint', .33), ('lift_joint', float('nan'))]:
            with self.assertRaises(CapabilityError):
                backend.check_calibrated_body(dict(other, **{name: value}))
        with self.assertRaises(ValueError):
            validate_fixed_body(solution, {})

    def test_description_missing_chain_and_camera_frame_fail_closed(self):
        validate_urdf_model(self.solution, self.xml)
        with self.assertRaisesRegex(ValueError, 'URDF changed'):
            validate_urdf_model(self.solution, self.xml + '\n')
        with self.assertRaises(ValueError):
            base_to_frame(self.xml, 'missing', self.state)
        for camera in [dict(self.camera, frame_id='head'), dict(self.camera, K=np.zeros((3, 3)).tolist())]:
            with self.assertRaises(ValueError):
                build_urdf_calibration(self.xml, self.state, camera, [.214, 0, 0], 'a'*64)
        with self.assertRaises(ValueError):
            build_urdf_calibration(self.xml, dict(self.state, lift_joint=float('nan')), self.camera, [.2,0,0], 'a'*64)

    def test_update_failure_preserves_previous_and_success_backs_up(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp); (root/'src/bright2').mkdir(parents=True); (root/'calibration').mkdir()
            target = root/'calibration/urdf-fixed.json'; target.write_text('old')
            with patch('tools.calibration.update_urdf.ROOT', root), patch('tools.calibration.update_urdf.run', side_effect=RuntimeError('offline')):
                with self.assertRaises(RuntimeError): update()
            self.assertEqual(target.read_text(), 'old')
            solution = dict(self.solution, hardware_commands_sent=False)
            calls = []
            def run(*args):
                calls.append(args)
                if args[:2] == ('docker', 'cp') and args[-1].endswith('/result'):
                    folder = Path(args[-1]); folder.mkdir()
                    (folder/'solution.json').write_text(json.dumps(solution))
            with patch('tools.calibration.update_urdf.ROOT', root), patch('tools.calibration.update_urdf.run', side_effect=run):
                update()
            self.assertEqual(json.loads(target.read_text()), solution)
            self.assertEqual(next((root/'.build').rglob('previous-solution.json')).read_text(), 'old')
            self.assertFalse(any('switch_controllers' in str(c) or '--execute' in str(c) for c in calls))


if __name__ == '__main__': unittest.main()
