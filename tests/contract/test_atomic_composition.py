"""Generic primitives compose without task IDs, object types or SOP state."""
import json
import numpy as np
from tests.contract.robot_fixture import RobotFixture
from bright2.core.motion.cartesian import LineMeasurements, solve_pose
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

    def test_held_linear_requires_write_access_and_records_gripper_drift(self):
        self.call('gripper.command',{'arm':'left','command':'close'},True)
        planned=self.call('motion.plan_linear',{'arm':'left','frame':'base_link','delta_m':[0,0,.06],
            'calibration_id':self.b.calibration_id})
        self.engine.allow_motion=False
        self.assertEqual(self.call('motion.execute',{'plan_id':planned['data']['plan_id']},True)['error']['code'],'READ_ONLY_SESSION')
        self.engine.allow_motion=True;self.grip+=.1
        moved = self.call('motion.execute', {'plan_id': planned['data']['plan_id']}, True)
        self.assertEqual(moved['status'], 'succeeded', moved)
        event = json.loads((self.b.work / moved['data']['artifact']).read_text())
        self.assertAlmostEqual(event['pre_execution_drift']['gripper_delta_rad'], .1)
        self.assertAlmostEqual(event['max_gripper_drift_rad'], .1)

    def test_cartesian_ik_records_residual_at_local_search_limit(self):
        kin, tcp = self.b.models['right']
        seed = np.zeros(6)
        target = pose_from_xyzrpy([.01, 0, 0, 0, 0, .25 + np.deg2rad(.8)])
        result = solve_pose(kin, tcp, target, seed)
        self.assertAlmostEqual(result[0], .01, places=6)
        self.assertAlmostEqual(result[5], .25, places=5)
        target[0, 3] = .251
        errors = []
        result = solve_pose(kin, tcp, target, seed, position_errors=errors)
        self.assertGreater(errors[0], .0003)
        self.assertAlmostEqual(errors[0], np.linalg.norm((kin.fk(result) @ tcp)[:3, 3] - target[:3, 3]))

    def test_controller_success_with_lift_overshoot_records_final_error(self):
        plan = self.call('motion.plan_linear', {'arm': 'left', 'frame': 'base_link',
                         'delta_m': [0., 0., .007], 'calibration_id': self.b.calibration_id})
        self.assertEqual(plan['status'], 'planned', plan)

        def lift(trajectory, start, goal, *, verify_final_joints):
            self.assertFalse(verify_final_joints)
            self.move(trajectory, start, goal)
            self.q['left_arm_joint3'] += .00348
            self.b.robot.motion_observer(self.q)

        self.b.robot.execute = lift
        moved = self.call('motion.execute', {'plan_id': plan['data']['plan_id']}, True)
        self.assertEqual(moved['status'], 'succeeded', moved)
        feedback = moved['data']['feedback']
        self.assertEqual(feedback['completion_source'], 'trajectory_controller')
        self.assertAlmostEqual(feedback['line_measurements']['max_past_end_m'], .00348, places=5)
        self.assertAlmostEqual(feedback['tcp_error_m'], .00348, places=5)

    def test_line_monitor_records_deviations(self):
        start = np.eye(4)
        target = pose_from_xyzrpy([0, 0, .007, 0, 0, 0])
        line = LineMeasurements(start, target)
        line.observe(pose_from_xyzrpy([.00064, 0, .01048, .1, 0, 0]))
        line.observe(start)
        self.assertAlmostEqual(line.report['max_past_end_m'], .00348)
        self.assertAlmostEqual(line.report['max_lateral_error_m'], .00064)
        self.assertAlmostEqual(line.report['max_backtrack_m'], .01048)
        self.assertAlmostEqual(line.report['max_orientation_error_deg'], np.degrees(.1))
