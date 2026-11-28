from pathlib import Path
import numpy as np
from bright2.core.kinematics import ArmKinematics
from bright2.core.motion.radial_cup import radial_geometry
from unittest.mock import patch
from bright2.capabilities.registry import validate_call
from bright2.core.motion.direct import target_pose
from bright2.core.frames import pose_from_xyzrpy, xyzrpy_from_pose
from bright2.core.motion.orientation import cup_target
from tests.contract.robot_fixture import RobotFixture


class CupPlanTests(RobotFixture):
    def test_plan_exports_grasp_and_upright_reference_without_motion(self):
        base=pose_from_xyzrpy([.3,.2,.8,.2,-.1,.3]); self.b.xml='offline'
        kin=self.b.models['left'][0]
        kin.zero=pose_from_xyzrpy([.1,-.04,.05,.3,-.2,.1])
        kin.lower=np.full(6,-4.);kin.upper=np.full(6,4.)
        for axis in ([0,0,-1],[0,0,1],[-1,0,0],[-1,0,-1]):
            opening=np.array(axis,dtype=float); opening/=np.linalg.norm(opening)
            neutral_base=np.linalg.inv(base@kin.zero)
            args=dict(arm='left',frame='left_neutral',position_m=[.3,.1,.2],
                      opening_direction=(neutral_base[:3,:3]@opening).tolist(),calibration_id=self.b.calibration_id)
            # Keep the simulated native path short; the physical duration limit
            # remains unchanged even for the upside-down grasp.
            xyz=(base@kin.zero@np.r_[args['position_m'],1])[:3]
            target,_=cup_target(base,xyz,np.eye(4),opening)
            seed=xyzrpy_from_pose(np.linalg.inv(base)@target);seed[0]-=.02
            self.q.update(zip(kin.names,seed))
            with patch('bright2.core.motion.geometry.base_to_arm',return_value=base):
                result=self.call('motion.plan_cup',args)
            self.assertEqual(result['status'],'planned',result)
            summary=result['data']['summary']; direct=summary['move_target_input']
            validate_call('motion.move_target',direct,True)
            grasp=target_pose(base@kin.zero,direct['position_m'],direct['quaternion_xyzw'])
            np.testing.assert_allclose(grasp,summary['target_tcp_base'],atol=1e-12)
            ref=summary['upright_reference']
            self.assertTrue(ref['orientation_only']);self.assertFalse(ref['path_planned'])
            self.assertNotIn('position_m',ref)
            upright=target_pose(base@kin.zero,direct['position_m'],ref['quaternion_xyzw'])
            np.testing.assert_allclose(upright[:3,2],[0,0,1],atol=1e-12)
            np.testing.assert_allclose((upright@np.linalg.inv(grasp))[:3,:3]@opening,[0,0,-1],atol=1e-12)
            self.assertEqual(summary['ik']['heading_frame'],'base_link')
            self.assertEqual(summary['orientation_policy'],'cup')
            self.assertEqual(direct['position_m'],args['position_m'])
            self.assertEqual(self.motions,0)
        self.assertEqual(self.native_plans,4)

    def test_stage_one_plans_through_center_and_exports_the_deeper_tcp(self):
        self.b.xml = "offline"
        kin = self.b.models['left'][0]
        kin.lower = np.full(6, -4.)
        kin.upper = np.full(6, 4.)
        tcp = pose_from_xyzrpy([.08, .012, -.01, .05, -.04, .02])
        self.b.models['left'] = kin, tcp
        base = pose_from_xyzrpy([.2, -.1, .75, .3, -.4, .5])
        center = np.array([.4, .15, .24])
        opening = np.array([.1, .4, -.8])
        line, normal, f = radial_geometry(center, opening, np.array([1., 0., 0.]))
        expected = center - .01*f
        preferred = np.eye(4)
        preferred[:3,:3] = np.column_stack((f, np.cross(-normal, f), -normal)) @ tcp[:3,:3]
        preferred[:3,3] = expected - .02*f
        self.q.update(zip(kin.names, xyzrpy_from_pose(preferred @ np.linalg.inv(tcp))))
        args = dict(arm='left', frame='left_neutral', position_m=center.tolist(),
                    opening_direction=opening.tolist(), grasp_policy='radial_insert',
                    calibration_id=self.b.calibration_id)
        with patch('bright2.core.motion.geometry.base_to_arm', return_value=base), \
             patch('bright2.core.motion.radial_cup.checked_compute', side_effect=lambda robot, fn: fn()):
            reply = self.call('motion.plan_cup', args)
        self.assertEqual(reply['status'], 'planned', reply)
        info = reply['data']['summary']
        self.assertEqual(info['position_semantics'], 'grasp_reference')
        self.assertAlmostEqual(info['insertion_depth_m'], .020)
        self.assertAlmostEqual(info['ik']['cup_azimuth_deg'], 0.)
        self.assertAlmostEqual(info['ik']['angle_to_base_line_deg'], np.rad2deg(np.arccos(line @ f)), places=6)
        expected_entry = (base @ np.r_[center-.01*f, 1.])[:3]
        expected_close = (base @ np.r_[center+.02*f, 1.])[:3]
        np.testing.assert_allclose(np.asarray(info['entry_tcp_base'])[:3,3], expected_entry)
        np.testing.assert_allclose(np.asarray(info['target_tcp_base'])[:3,3], expected_close)
        np.testing.assert_allclose(info['move_target_input']['position_m'], center+.02*f)
        actual_axis = np.asarray(info['target_tcp_base'])[:3,:3] @ tcp[:3,:3].T
        np.testing.assert_allclose(actual_axis[:,2], -base[:3,:3] @ normal)
        self.assertNotIn('arrival_tcp_tolerance_m', info)
        self.assertNotIn('arrival_orientation_limit_deg', info)
        self.assertGreaterEqual(self.native_plans, 2)
        self.assertEqual(self.motions, 0)

        def controller_succeeded(trajectory, start, end, *, verify_final_joints):
            self.assertFalse(verify_final_joints)
            self.move(trajectory, start, end)
            # Reproduce a controller success with residual TCP position and orientation error.
            self.q[kin.names[0]] += .00495
            self.q[kin.names[3]] += np.deg2rad(1.2)

        self.b.robot.execute = controller_succeeded
        with patch('bright2.core.motion.arm.wait_arrival') as pose_check:
            executed = self.call('motion.execute', {'plan_id': reply['data']['plan_id']}, True)
        pose_check.assert_not_called()
        self.assertEqual(executed['status'], 'succeeded', executed)
        self.assertEqual(executed['data']['feedback']['completion_source'], 'trajectory_controller')
        self.assertEqual(self.motions, 1)

    def test_recorded_stage_one_selects_closest_reachable_bearing(self):
        self.b.xml = "offline"
        kin = ArmKinematics((Path(__file__).resolve().parents[1]/'fixtures/ex001_left_arm.urdf').read_text(), 'left')
        trace = []
        self.b.report_grasp = trace.append
        self.b.models['left'] = kin, pose_from_xyzrpy([.21408,0.,-.00593,0.,0.,0.])
        self.q.update(zip(kin.names, [-.38982,2.07257,-.66977,-1.40707,.01659,-.00706]))
        args = dict(arm='left', frame='left_neutral', position_m=[.3380157161,-.1223097382,-.1486343828],
                    opening_direction=[-.0511312727,-.0117302358,-.9986230493], grasp_policy='radial_insert',
                    calibration_id=self.b.calibration_id)
        with patch('bright2.core.motion.geometry.base_to_arm', return_value=np.eye(4)), \
             patch('bright2.core.motion.radial_cup.checked_compute', side_effect=lambda robot, fn: fn()):
            reply = self.call('motion.plan_cup', args)
        self.assertEqual(reply['status'], 'planned', reply)
        info = reply['data']['summary']
        self.assertEqual(trace[-1]['role'], 'selected')
        self.assertIn('rejected', [event['role'] for event in trace])
        self.assertIn('feasible', [event['role'] for event in trace])
        self.assertEqual([p['attempt'] for p in trace[:-1]], list(range(1,len(trace))))
        np.testing.assert_allclose(trace[-1]['closing'], info['target_tcp_base'])
        np.testing.assert_allclose(trace[-1]['entry'], info['entry_tcp_base'])
        # An independent 0.1-degree sweep of analytical IK first admitted the -10/+20 mm endpoints at -40.6 degrees.
        self.assertAlmostEqual(info['ik']['cup_azimuth_deg'], -40.6, delta=.5)
        self.assertAlmostEqual(info['ik']['angle_to_base_line_deg'], 41.04, delta=.5)
        direction = np.array(info['ik']['approach_direction_base'])
        center = np.array(info['grasp_reference_base_m'])
        np.testing.assert_allclose(info['center_base_m'], center)
        np.testing.assert_allclose(np.asarray(info['target_tcp_base'])[:3,3], center+.020*direction)
        self.assertEqual(self.motions, 0)

    def test_line_parallel_to_cup_axis_has_no_preferred_spin(self):
        line, normal, forward = radial_geometry(np.array([0.,0.,.5]), [0,0,-1], np.array([0.,0.,1.]))
        self.assertAlmostEqual(line @ forward, 0.)
        self.assertAlmostEqual(normal @ forward, 0.)
        self.assertAlmostEqual(np.linalg.norm(forward), 1.)

    def test_missing_or_zero_axis_and_wrong_frame_do_not_plan(self):
        args=dict(arm='left',frame='left_neutral',position_m=[.3,.1,.2],calibration_id=self.b.calibration_id)
        self.b.xml='offline'
        bad=[args,dict(args,opening_direction=[0,0,0]),dict(args,opening_direction=[0,0,-1],frame='right_neutral')]
        with patch('bright2.core.motion.geometry.base_to_arm',return_value=np.eye(4)):
            for inputs in bad:
                result=self.call('motion.plan_cup',inputs)
                self.assertNotEqual(result['status'],'planned',result)
        self.assertEqual(self.native_plans,0);self.assertEqual(self.motions,0)
