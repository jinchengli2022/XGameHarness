"""Offline full supervised loop with simulated native planner/controller and real gates.

No ROS, SSH, services, external perception or physical success claims.
"""
import contextlib
import copy
import io
import json
from pathlib import Path
import tempfile
import time
import types
import unittest
from unittest.mock import Mock, patch
import numpy as np
from scipy.interpolate import BPoly

from bright2.adapters.ex001.context import RosBackend
from bright2.core.frames import pose_from_xyzrpy
from bright2.core.motion.constants import ARM_NAMES, HOME_BODY
from bright2.core.motion.trajectory import arrays
from bright2.execution.dispatcher import Engine
from bright2.contracts import CapabilityError
from tests.contract.test_agent_session import request
from tests.unit.test_robot_motion import Point, Trajectory


class LinearKin:
    zero = np.eye(4); lower = np.full(6, -2.); upper = np.full(6, 2.); velocity = np.ones(6)
    def __init__(self, side): self.names = [side+'_arm_joint'+str(i) for i in range(1,7)]
    def fk(self, values): return pose_from_xyzrpy(list(values))
    def tcp_jacobian(self, q, tcp): return np.column_stack((np.eye(3), np.zeros((3,3))))


class RobotFixture(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        self.b = b = RosBackend.__new__(RosBackend)
        b.work = Path(self.temp.name); b.object_observations = {}
        b.calibration_id = 'a'*64; b.model_id = 'b'*64; b.limits_id = 'c'*64; b.base_arm = np.eye(4); b.check_calibration = Mock()
        b.models = {s: (LinearKin(s), np.eye(4)) for s in ('left','right')}
        b.load_may_be_held = False; b.observation = None; b.enabled = False; b.closed = False
        self.q = dict.fromkeys(ARM_NAMES, 0.); self.q.update(HOME_BODY)
        b.solution = {'status': 'urdf_fixed_camera', 'source': 'robot_description',
                      'fixed_body': {n: {'position': value, 'type': 'prismatic' if n == 'lift_joint' else 'revolute'}
                                     for n, value in HOME_BODY.items()}}
        self.q.update(zip(ARM_NAMES[:3], [0., -.2, .2]))
        b.names = set(self.q); b.current = lambda: dict(self.q)
        self.grip = 1.526; self.native_plans = 0; self.motions = 0; self.frames = 0
        b.robot = types.SimpleNamespace(spin=Mock(), check_body=lambda: dict(self.q),
            check_idle=Mock(), check_mode=Mock(), active=False, guard=True, fixed_step=None,
            motion_observer=None, plan=self.native_plan, execute=self.move, stop_home=Mock(return_value=[]),
            stopping=False, close=Mock())
        b.gripper = types.SimpleNamespace(state=lambda: {'position_rad': self.grip}, verify=Mock(),
            execute=self.gripper_move, pending=False, cleanup=Mock(return_value={}), last_completed_key=None)
        b.selected_arm = 'left'; b.grippers = {'left': b.gripper}
        b.enable = lambda start, **kwargs: setattr(b, 'enabled', True)
        b.refresh_state = Mock(return_value={}); b.capture = self.capture
        self.engine = Engine(b, allow_motion=True)
        msg = types.ModuleType('trajectory_msgs.msg'); msg.JointTrajectory = Trajectory; msg.JointTrajectoryPoint = Point
        convert = types.ModuleType('rosidl_runtime_py.convert'); convert.message_to_ordereddict = lambda t: {'test': True}
        patcher = patch.dict('sys.modules', {'trajectory_msgs': types.ModuleType('trajectory_msgs'),
            'trajectory_msgs.msg': msg, 'rosidl_runtime_py': types.ModuleType('rosidl_runtime_py'),
            'rosidl_runtime_py.convert': convert})
        patcher.start(); self.addCleanup(patcher.stop)
        output = contextlib.redirect_stdout(io.StringIO()); output.__enter__(); self.addCleanup(output.__exit__, None, None, None)
        self.observe('cup', 'dice_cup', [-.15,0,0]); self.observe('die', 'white_die', [.15,0,.008])

    def observe(self, token, obj, xyz):
        self.b.object_observations[token] = {'object': obj, 'initial': dict(self.q), 'expires': time.monotonic()+15,
            'data': {'observation_id': token, 'calibration_id': self.b.calibration_id, 'depth_verified': True,
                     'object_frames': {'left_neutral': {'matrix': pose_from_xyzrpy(xyz+[0,0,0]).tolist()}}}}

    def native_plan(self, group, state, goal):
        self.native_plans += 1
        trajectory = Trajectory(); trajectory.joint_names = list(goal)
        for index, values in enumerate(([state[n] for n in goal], list(goal.values()))):
            point = Point(); point.positions = values; point.velocities = [0.]*6; point.accelerations = [0.]*6
            point.time_from_start.sec = index; trajectory.points.append(point)
        return trajectory

    def move(self, trajectory, start, goal, *, verify_final_joints=True):
        self.motions += 1; t,q,v,a = arrays(trajectory)
        curve = BPoly.from_derivatives(t, np.stack((q,v,a),axis=1))
        for values in curve(np.linspace(t[0],t[-1],30)):
            self.q.update(zip(ARM_NAMES, values))
            if self.b.robot.motion_observer: self.b.robot.motion_observer(self.q)
        self.q.update(goal)

    def gripper_move(self, key, event, *, open_feedback_only=False):
        self.motions += 1; self.grip = .5 if key == 'c' else 1.526
        self.b.gripper.last_completed_key = key
        status = 'open_command_completed' if open_feedback_only else 'open_reached'
        event.update(status='close_not_fully_reached' if key == 'c' else status, final={'position_rad':self.grip})

    def capture(self):
        self.frames += 1
        data = {'observation_id':'image-'+str(self.frames), 'image_artifact':'observations/image-'+str(self.frames)+'/head.jpg',
                'joints':dict(self.q)}
        if not hasattr(self.b, 'captured_images'): self.b.captured_images = {}
        self.b.captured_images[data['observation_id']] = {'captured_at':time.monotonic(), 'data':data}
        return data

    def call(self, name, inputs=None, execute=False):
        return self.engine.dispatch(request(name, inputs, execute=execute))
