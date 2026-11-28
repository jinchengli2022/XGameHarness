"""Generic primitives compose without task IDs, object types or SOP state."""
import numpy as np
from tests.contract.robot_fixture import RobotFixture
from bright2.core.motion.cartesian import line_check
from bright2.core.frames import pose_from_xyzrpy

class AtomicCompositionTests(RobotFixture):
    def test_close_then_lift_without_task_or_die_and_without_auto_release(self):
        opened=self.call('gripper.command',{'arm':'left','command':'open'},True)
        self.assertEqual(opened['status'],'succeeded',opened)
        closed=self.call('gripper.command',{'arm':'left','command':'close'},True)
        self.assertEqual(closed['status'],'unknown',closed)
        self.assertTrue(self.b.load_may_be_held)
        self.assertFalse(hasattr(self.b,'case1'))
        start=dict(self.q)
        planned=self.call('motion.plan_linear',{'arm':'left','frame':'base_link','delta_m':[0,0,.06],
            'calibration_id':self.b.calibration_id})
        self.assertEqual(planned['status'],'planned',planned)
        token=planned['data']['plan_id']
        moved=self.call('motion.execute',{'plan_id':token},True)
        self.assertEqual(moved['status'],'succeeded',moved)
        self.assertAlmostEqual(self.q['left_arm_joint3']-start['left_arm_joint3'],.06)
        self.assertEqual(self.grip,.5)
        self.assertTrue(self.b.load_may_be_held)
        self.assertEqual(self.call('motion.execute',{'plan_id':token},True)['error']['code'],'PLAN_INVALID')
        self.assertEqual(self.call('session.close')['error']['code'],'OBJECT_SUPPORT_REQUIRED')

    def test_held_linear_readonly_and_gripper_drift_are_still_rejected(self):
        self.call('gripper.command',{'arm':'left','command':'close'},True)
        planned=self.call('motion.plan_linear',{'arm':'left','frame':'base_link','delta_m':[0,0,.06],
            'calibration_id':self.b.calibration_id})
        self.engine.allow_motion=False
        self.assertEqual(self.call('motion.execute',{'plan_id':planned['data']['plan_id']},True)['error']['code'],'READ_ONLY_SESSION')
        self.engine.allow_motion=True;self.grip+=.1
        self.assertEqual(self.call('motion.execute',{'plan_id':planned['data']['plan_id']},True)['error']['code'],'GRIPPER_CHANGED')

    def test_line_monitor_rejects_detour_and_rotated_pose(self):
        start=np.eye(4);target=start.copy();target[2,3]=.06
        for pose in (pose_from_xyzrpy([.01,0,.03,0,0,0]),pose_from_xyzrpy([0,0,.03,.1,0,0])):
            with self.assertRaises(ValueError):line_check(pose,start,target)
