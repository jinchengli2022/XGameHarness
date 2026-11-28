import math
import time
import types
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

from bright2.adapters.ex001.tabletop import fit_table, verify_height
from bright2.core.motion import cover, two_joint_shake
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.trajectory import arrays, retime
from tests.contract.robot_fixture import RobotFixture
from tests.unit.test_robot_motion import Trajectory, Point


class CoverShakeTests(RobotFixture):
    def setUp(self):
        super().setUp()
        self.b.xml = ''
        self.b.load_may_be_held = True
        self.b.gripper.controller = 'left_gripper_controller'
        self.b.robot.controllers = lambda: {'left_gripper_controller': 'active'}
        self.b.limits = {n: dict(has_velocity_limits=True, max_velocity=2.,
                                 has_acceleration_limits=True, max_acceleration=8.) for n in ARM_NAMES}
        self.b.robot.stage_joint_limits = self.b.limits
        base = patch('bright2.core.motion.geometry.base_to_arm', return_value=np.eye(4))
        base.start()
        self.addCleanup(base.stop)
        table = patch('bright2.adapters.ex001.tabletop.measure', return_value=[0., 0., 0.])
        self.measure = table.start()
        self.addCleanup(table.stop)

    def test_complete_cover_from_stage_one_die_records_final_rim(self):
        from atomic.cover_dice.__main__ import cover as stage
        def invoke(op, name, inputs, execute):
            self.assertIn(name, ('motion.plan_cover', 'motion.execute'))
            return self.call(name, inputs, execute=execute)
        self.b.grasp_origin_offset_m = .005
        self.q['left_arm_joint3'] = .093 - .005 + .002
        self.q['left_arm_joint4'] = math.radians(2)
        die = dict(frame='left_neutral', position_m=[.06, -.13, .011],
                   calibration_id=self.b.calibration_id, observation_id='stage-one-die')
        result = stage(types.SimpleNamespace(invoke=invoke), 'cover', 'left', die)
        self.assertEqual(result['observation_id'], 'stage-one-die')
        self.measure.assert_called_once()
        self.assertEqual(result['status'], 'completed')
        self.assertGreater(self.native_plans, 12)
        self.assertEqual(self.motions, 1)
        np.testing.assert_allclose(result['feedback']['rim_height_range_m'], [.007, .007], atol=.0004)
        np.testing.assert_allclose([self.q[n] for n in ARM_NAMES[:2]], [.08,-.13], atol=.0004)

    def test_inactive_gripper_plans_read_only_and_resumes_before_arm_trajectory(self):
        state = {'left_gripper_controller': 'inactive'}
        self.b.robot.controllers = lambda: state
        self.b.held_close_position = self.grip = .568
        self.b.robot.debug_speed = True
        self.q[ARM_NAMES[2]] = cover.HALF_HEIGHT+.002
        events = []
        def resume(key, report):
            self.assertTrue(self.b.enabled)
            events.append(key)
            state['left_gripper_controller'] = 'active'
            report['status'] = 'close_not_fully_reached'
        self.b.gripper.execute = resume
        self.b.robot.execute = lambda *args, **kwargs: (events.append('arm'), self.move(*args, **kwargs))
        args = dict(arm='left',frame='left_neutral',position_m=[.06,-.13,.011],calibration_id=self.b.calibration_id)
        plan = self.call('motion.plan_cover',args)
        self.assertEqual(plan['status'],'planned',plan.get('error'))
        self.assertFalse(self.b.enabled)
        self.assertEqual(events,[])
        self.assertEqual(plan['data']['summary']['tcp_speed_limit_m_s'],.01)
        result = self.call('motion.execute',{'plan_id':plan['data']['plan_id']},execute=True)
        self.assertEqual(result['status'],'succeeded',result.get('error'))
        self.assertEqual(events,['c','arm'])

    def test_failed_resume_never_sends_arm_trajectory(self):
        from bright2.adapters.ex001.coupled_shake import resume_gripper, check_gripper
        states = {'left_gripper_controller':'inactive'}
        self.b.robot.controllers = lambda: states
        self.grip = .568
        with self.assertRaisesRegex(ValueError,'缺少'):
            check_gripper(self.b)
        self.b.held_close_position = .568
        plan = dict(gripper_start=self.grip, start=dict(self.q), resume_gripper=True)
        states['left_gripper_auto_zero_controller'] = 'active'
        with self.assertRaisesRegex(ValueError,'自动归零'):
            check_gripper(self.b)
        states.pop('left_gripper_auto_zero_controller')
        self.b.gripper.execute = Mock(side_effect=RuntimeError('switch failed'))
        with self.assertRaisesRegex(RuntimeError,'switch failed'):
            resume_gripper(self.b,plan,{})
        self.assertEqual(self.motions,0)
        states['left_gripper_controller'] = 'active'
        self.grip = 0.
        self.b.gripper.execute = lambda key, report: report.update(status='close_not_fully_reached')
        event = {}
        resume_gripper(self.b, plan, event)
        self.assertAlmostEqual(event['gripper_resume']['max_gripper_drift_rad'], .568)

    def test_cover_planning_failure_never_moves(self):
        self.measure.side_effect = ValueError("没有可解的桌面平面")
        reply = self.call('motion.plan_cover', dict(arm='left', frame='left_neutral',
                          position_m=[.1, 0, .3], calibration_id=self.b.calibration_id))
        self.assertEqual(reply['status'], 'rejected')
        self.assertEqual(self.motions, 0)

    def test_parabolic_and_vertical_parts_use_calibrated_gripper_axes(self):
        tool = Rotation.from_euler('y', 90, degrees=True).as_matrix()
        pose = np.eye(4)
        axes = Rotation.from_euler('x', 50, degrees=True).as_matrix()
        pose[:3,:3] = axes @ tool
        pose[:3,3] = [.04,0,.09]
        die = np.array([.12,.05,.012])
        # The physical center and mouth lie along -link6 Z from the grasp origin.
        grasp_origin = pose[:3,3] - .020*axes[:,0]
        center, mouth, _ = cover.cup_geometry(pose, tool, .0415)
        np.testing.assert_allclose(center, grasp_origin - .0415*axes[:,2])
        np.testing.assert_allclose(mouth, grasp_origin - .088*axes[:,2])
        targets = list(cover.cover_targets(pose, tool, [0,0,0], die))
        centers = [cover.cup_geometry(p,tool)[0] for p in targets]
        self.assertGreater(max(p[2] for p in centers), max(centers[0][2], centers[-4][2])+.04)
        for p in targets[-4:]:
            _, mouth, basis = cover.cup_geometry(p, tool)
            np.testing.assert_allclose(mouth[:2], die[:2], atol=1e-8)
            np.testing.assert_allclose(basis[:,2], [0,0,1], atol=1e-8)
        self.assertAlmostEqual(cover.rim_heights(targets[-1], tool, [0,0,0])[0], .007)

    def test_support_plane_uses_points_around_target(self):
        rng = np.random.default_rng(12)
        xy = rng.uniform(-.12,.12,(4500,2))
        z = .32+.014*xy[:,0]-.01*xy[:,1]+rng.normal(0,.0004,len(xy))
        z[:450] += .015
        plane = fit_table(np.column_stack((xy,z)), np.array([0.,0.,.334]))
        np.testing.assert_allclose(plane, [.014,-.01,.32], atol=.001)
        partial = fit_table(np.column_stack((xy,z))[xy[:,0]>.05], np.array([0.,0.,.334]))
        np.testing.assert_allclose(partial, plane, atol=.002)

    def test_sparse_steep_plane_far_from_white_die(self):
        xy = np.array([[.07,-.02],[.09,-.01],[.08,.02]])
        pts = np.column_stack((xy,.3+.2*xy[:,0]))
        for z in (.2,.4):
            np.testing.assert_allclose(fit_table(pts,np.array([0.,0.,z])),[.2,0.,.3],atol=1e-12)
        # Only one third of the neighbourhood belongs to the median height layer.
        layered = np.vstack([pts+[0.,0.,dz] for dz in (-.02,0.,.02)])
        np.testing.assert_allclose(fit_table(layered,np.array([0.,0.,.30])),[.2,0.,.3],atol=1e-12)
        for degenerate in (pts[:0], np.repeat(pts[:1],10,axis=0)):
            with self.assertRaisesRegex(ValueError,'不共线'):
                fit_table(degenerate,np.zeros(3))

    def test_visible_patch_checks_height_without_full_angular_coverage(self):
        rng = np.random.default_rng(42)
        xy = rng.uniform([.06,-.042],[.10,.042],(1200,2))
        plane = [.02,-.01,.72]
        reference = np.array([0.,0.,.727])
        table = dict(plane=plane,die_base_m=[0.,0.,.732],cover_operation='cover-test')
        heights = xy @ plane[:2]+plane[2]+.0015+rng.normal(0,.0002,len(xy))
        points = np.column_stack((xy, heights))
        np.testing.assert_allclose(fit_table(points, reference), [.02,-.01,.7215], atol=.001)
        verification = verify_height(points, reference, table)
        self.assertAlmostEqual(verification['height_delta_m'],.0015,delta=.00015)
        for dz in (.008,-.010):
            shifted = verify_height(points+[0.,0.,dz], reference, table)
            self.assertAlmostEqual(shifted['height_delta_m'], .0015+dz, delta=.00015)
            self.assertEqual(shifted['agreeing_cells'], 0)
        empty = verify_height(points[:0],reference,table)
        self.assertIsNone(empty['height_delta_m'])
        self.assertEqual(empty['visible_cells'],0)
        single = verify_height(points[:1],reference,dict(table,plane=[.2,0,.72]))
        self.assertEqual(single['visible_cells'],1)
        self.assertAlmostEqual(single['height_delta_m'], points[0,2]-(.2*points[0,0]+.72))
        # A dense matching pixel cannot hide a changed table across other cells.
        mixed = np.vstack((points+[0.,0.,.01], np.tile(points[0],(5000,1))))
        self.assertAlmostEqual(verify_height(mixed, reference, table)['height_delta_m'],
                               .0115, delta=.00015)

    def test_right_shake_depth_disagreement_is_diagnostic(self):
        # One median per 15 mm cell, reproducing the reported statistics.
        xy = np.array([[(i+.5)*.015, (j+.5)*.015] for i in range(-8, 8) for j in range(-8, 8)
                       if .055 < np.hypot((i+.5)*.015, (j+.5)*.015) < .12])[:27]
        offsets = [-.008]*13 + [-.002]*6 + [.009]*8
        points = np.repeat(np.column_stack((xy, .75+np.array(offsets))), 4, axis=0)
        table = dict(plane=[0., 0., .75], die_base_m=[0., 0., .76], cover_operation='cover')
        stats = verify_height(points, np.array([0., 0., .757]), table)
        self.assertAlmostEqual(stats['height_delta_m'], -.002)
        self.assertEqual((stats['agreeing_cells'], stats['visible_cells']), (6, 27))

    def test_cover_waypoint_and_final_geometry_are_diagnostics(self):
        self.q[ARM_NAMES[2]] = cover.HALF_HEIGHT+.002
        self.b.robot.spin = lambda: time.sleep(.0001)
        native_samples = cover.sample_poses
        def deviating_samples(*args, **kwargs):
            for pose in native_samples(*args, **kwargs):
                pose[0,3] += .02
                pose[2,3] -= .20
                yield pose
        def move_past_mouth(trajectory, start, end, *, verify_final_joints):
            self.assertFalse(verify_final_joints)
            self.move(trajectory, start, end)
            self.q[ARM_NAMES[0]] += .03
            self.q[ARM_NAMES[2]] -= .16
            self.b.robot.motion_observer(self.q)
        self.b.robot.execute = move_past_mouth
        with patch.object(cover,'sample_poses',deviating_samples):
            plan = self.call('motion.plan_cover',dict(arm='left',frame='left_neutral',
                             position_m=[.06,-.13,.09],calibration_id=self.b.calibration_id))
        self.assertEqual(plan['status'],'planned',plan['error'])
        self.assertGreater(plan['data']['summary']['max_waypoint_deviation_m'],.003)
        self.assertLess(plan['data']['summary']['planned_cover']['min_closed_end_height_m'], 0.)
        self.assertAlmostEqual(plan['data']['summary']['die_height_above_table_m'],.09)
        reply = self.call('motion.execute',{'plan_id':plan['data']['plan_id']},execute=True)
        self.assertEqual(reply['status'],'succeeded',reply['error'])
        feedback = reply['data']['feedback']
        self.assertAlmostEqual(feedback['mouth_die_xy_distance_m'],.03,delta=.0004)
        self.assertLess(feedback['rim_height_range_m'][0],0.)
        self.assertLess(feedback['min_closed_end_height_m'], 0.)

    def test_center_uses_saved_plane_with_no_visible_cells_and_records_release_height(self):
        bases = {s: np.eye(4) for s in ('left','right')}
        bases['left'][1,3] = .25
        bases['right'][1,3] = -.25
        self.b.robot.spin = lambda: time.sleep(.0001)
        self.b.cover_table = dict(plane=[0.,0.,0.],die_base_m=[.12,-.08,.012],cover_operation='cover')
        self.q.update(zip(ARM_NAMES[:6],[.34,.055,cover.HALF_HEIGHT+.025,0.,0.,0.]))
        self.grip = .55
        with patch('bright2.adapters.ex001.shake_setup.base_to_arm',
                   side_effect=lambda xml, arm, state: bases[arm]), patch(
                   'bright2.adapters.ex001.tabletop.read_base_points', return_value=np.empty((0,3))):
            plan = self.call('motion.plan_center_cup',{'arm':'left'})
        self.assertEqual(plan['status'],'planned',plan['error'])
        info = plan['data']['summary']
        self.assertEqual(info['table_plane'],self.b.cover_table['plane'])
        self.assertTrue(all(s['visible_cells']==0 and s['height_delta_m'] is None for s in info['table_height_samples']))
        self.assertGreater(info['starting_cover']['rim_height_range_m'][1],.015)
        self.assertGreater(info['starting_cover']['mouth_die_xy_distance_m'],.014)
        self.assertAlmostEqual(info['planned_rim_height_range_m'][0],0.,delta=.0004)
        def high_finish(trajectory,start,end, *, verify_final_joints):
            self.assertFalse(verify_final_joints)
            self.move(trajectory,start,end)
            self.q[ARM_NAMES[2]] += .020
            self.b.robot.motion_observer(self.q)
        self.b.robot.execute = high_finish
        reply = self.call('motion.execute',{'plan_id':plan['data']['plan_id']},execute=True)
        self.assertEqual(reply['status'],'succeeded',reply['error'])
        self.assertAlmostEqual(reply['data']['feedback']['rim_height_range_m'][0],.020,delta=.0004)

    def test_stage_uses_configured_vendor_planner_rates(self):
        self.b.limit_config = {'default_velocity_scaling_factor': .15, 'default_acceleration_scaling_factor': .2}
        self.b.use_stage_timing()
        self.assertEqual(self.b.robot.planner_scaling, (.15,.2))
        self.assertIs(self.b.robot.stage_joint_limits, self.b.limits)

    def test_vendor_timing_no_tcp_budget_and_honours_individual_limits(self):
        q = np.zeros((2,12)); q[1,0] = .2
        z = np.zeros_like(q)
        args = ([0.,1.],q,z,z,self.b.models)
        ordinary = retime(*args, max_tcp_speed=.01)[-1]
        native = retime(*args, max_tcp_speed=.01, manufacturer_limits=self.b.limits)[-1]
        self.assertLess(native['time_scale'], ordinary['time_scale'])
        self.assertIsNone(native['tcp_speed_limit_m_s'])
        debug = retime(*args, max_tcp_speed=.01, manufacturer_limits=self.b.limits, debug_speed=True)[-1]
        self.assertAlmostEqual(debug['time_scale'], ordinary['time_scale'])
        self.assertLessEqual(debug['sampled_tcp_peak_m_s']['left'], .01)
        self.assertEqual(debug['tcp_speed_limit_m_s'], .01)
        self.b.limits[ARM_NAMES[0]]['max_acceleration'] = .01
        self.assertLessEqual(retime(*args, manufacturer_limits=self.b.limits)[-1]['joint_acceleration_bound_rad_s2'], .010001)

    def test_debug_shake_limits_apply_after_left_delay_and_to_right(self):
        models = {side: model[0] for side, model in self.b.models.items()}
        for arm in models:
            models[arm].tcp_jacobian = lambda q, tcp: np.array([[2.,0,0,0,.1,0], [0.]*6, [0.]*6])
            args = self.q, models, np.eye(4), arm, self.b.limits
            native = two_joint_shake.make_profile(*args)[-1]
            profile = two_joint_shake.make_profile(*args, debug_speed=True)
            _, qs, _, _, info = two_joint_shake.delay_joint1(profile, models, np.eye(4), arm,
                                                             .028 if arm == 'left' else 0.)
            self.assertLess(info['actual_cruise_frequency_hz'], native['actual_cruise_frequency_hz'])
            self.assertLessEqual(info['sampled_tcp_peak_m_s'], .10)
            self.assertLessEqual(max(info['velocity_bounds_rad_s'].values()), .50)
            self.assertLessEqual(max(info['acceleration_bounds_rad_s2'].values()), .50)
            np.testing.assert_allclose(qs[0], qs[-1], atol=1e-9)

    def test_slide_seat_and_side_regrasp_on_both_arms(self):
        from bright2.adapters.ex001.shake_setup import current_pose
        bases = {}
        for side, y in [('left', .25), ('right', -.25)]:
            bases[side] = np.eye(4)
            bases[side][1, 3] = y
        xy = np.array(np.meshgrid(np.arange(.05,.65,.003), np.arange(-.35,.35,.003))).reshape(2,-1).T
        slope = .01
        points = np.column_stack((xy, slope * xy[:, 1]))
        self.b.robot.spin = lambda: time.sleep(.0001)
        for side, cup_y in [('left', .055), ('right', -.085)]:
            with self.subTest(arm=side):
                kin, tcp = self.b.models[side]
                self.b.selected_arm = side
                self.b.load_may_be_held = True
                self.grip = 0.
                self.b.gripper.controller = side+'_gripper_controller'
                self.b.robot.controllers = lambda: {self.b.gripper.controller: 'active'}
                self.q.update(zip(kin.names, [.34, cup_y, slope*cup_y+cover.HALF_HEIGHT+.007, 0., 0., .28]))
                with patch('bright2.adapters.ex001.shake_setup.base_to_arm',
                           side_effect=lambda xml, arm, state: bases[arm]), patch(
                           'bright2.adapters.ex001.tabletop.read_base_points', return_value=points):
                    def perform(capability):
                        plan = self.call(capability, {'arm': side})
                        self.assertEqual(plan['status'], 'planned', plan['error'])
                        result = self.call('motion.execute', {'plan_id': plan['data']['plan_id']}, execute=True)
                        self.assertEqual(result['status'], 'succeeded', result['error'])
                        return plan['data']['summary'], result['data']['feedback']
                    info, feedback = perform('motion.plan_center_cup')
                    self.assertAlmostEqual(info['mouth_target_xy_m'][1], 0.)
                    sample = info['table_height_samples'][-1]
                    np.testing.assert_allclose(sample['xy_base_m'], info['mouth_target_xy_m'])
                    self.assertGreaterEqual(sample['visible_cells'], 6)
                    self.assertAlmostEqual(feedback['rim_height_range_m'][0], 0., places=4)
                    seated = current_pose(self.b, self.q)
                    origin = seated[:3,3]-.020*seated[:3,0]
                    self.assertEqual(self.call('motion.plan_side_regrasp', {'arm': side})['status'], 'rejected')
                    opened = self.call('gripper.command', {'arm': side, 'command': 'open',
                                                           'open_feedback_only': True}, execute=True)
                    self.assertEqual(opened['data']['gripper_status'], 'open_command_completed')
                    self.grip = 1.34
                    # Include a 50 mm TCP radius in an arc inspection. The 60 mm
                    # commanded withdrawal is retained; 56 mm is not a rejection gate.
                    from bright2.core.motion import cartesian
                    inspect = cartesian.inspect
                    arc_checks = []
                    def inspect_arc(*args, linear, **kwargs):
                        if not linear:
                            inside = seated.copy()
                            inside[:3,3] = origin-.050*seated[:3,0]
                            arc_checks.append(inside)
                            with patch.object(cartesian,'sample_poses',return_value=[inside]):
                                return inspect(*args,linear=False,**kwargs)
                        return inspect(*args,linear=True,**kwargs)
                    with patch.object(cartesian,'inspect',side_effect=inspect_arc):
                        info, feedback = perform('motion.plan_side_regrasp')
                    self.assertFalse(info['open_gripper']['within_tolerance'])
                    self.assertAlmostEqual(feedback['open_gripper']['error_rad'], 1.34 - 1.526)
                    self.assertTrue(arc_checks)
                    self.assertAlmostEqual(info['heading_error_from_forward_deg'], 0., places=6)
                    final = current_pose(self.b, self.q)
                    np.testing.assert_allclose(final[:3,3]-.020*final[:3,0], origin, atol=.0003)
                    np.testing.assert_allclose(final[:3,0], [1.,0.,0.], atol=1e-6)
                    self.assertTrue(self.call('gripper.command', {'arm': side, 'command': 'close'}, execute=True)['executed'])

    def test_midline_uses_both_mounts_and_preserves_forward_distance(self):
        from bright2.core.motion.shake_setup import centerline
        left, right = np.eye(4), np.eye(4)
        left[:3,3], right[:3,3] = [1., 2., .9], [2., 1., .7]
        mouth = np.array([2.2, 2., .74])
        target, heading = centerline(left, right, mouth)
        midpoint = (left[:2,3]+right[:2,3])/2
        np.testing.assert_allclose(heading, [2**-.5, 2**-.5, 0.])
        self.assertAlmostEqual((target[:2]-midpoint) @ (left[:2,3]-right[:2,3]), 0.)
        self.assertAlmostEqual((target-mouth) @ heading, 0.)
        self.assertEqual(target[2], mouth[2])

    def test_reference_shake_both_axes_and_sync_feedback_through_state(self):
        kin = self.b.models['left'][0]
        self.b.grasp_origin_offset_m = .005
        kin.chain = [(np.eye(4), np.array([0.,0.,1.]), i) for i in range(6)]
        self.b.centered_cup = dict(arm='left', plane=[0.,0.,.025])
        kin.chain[0] = (np.eye(4), Rotation.from_euler('x',12,degrees=True).apply([0,0,1]),0)
        # Both axis tilts are recorded by the coupled planner.
        tilt = math.radians(5.42)
        kin.chain[4] = (np.eye(4), np.array([math.sin(tilt), 0., math.cos(tilt)]), 4)
        def fk(q):
            p = np.eye(4)
            p[:3,:3] = Rotation.from_euler('z',q[0]+q[4]).as_matrix()
            p[:3,3] = [.3*math.cos(q[0]), .3*math.sin(q[0]), .093 - .005 + .007]
            return p
        kin.fk = fk
        self.b.robot.state = lambda: dict(self.q)
        self.b.robot.messages = {'joints': [(0.,None)]}
        def joint_path(group, start, goal):
            path = Trajectory()
            path.joint_names = list(kin.names)
            for fraction in (0.,.5,1.):
                p = Point()
                p.positions = [start[n]+fraction*(goal.get(n,start[n])-start[n]) for n in kin.names]
                p.positions[1] += .01
                p.positions[0] += .002
                path.points.append(p)
            return path
        self.b.robot.plan = joint_path
        def move(trajectory, start, end, *, verify_final_joints):
            self.assertFalse(verify_final_joints)
            t,qs,_,_ = arrays(trajectory)
            self.assertTrue(np.all(np.diff(t)>0))
            lagged = False
            for at, q in zip(t,qs):
                self.q.update(zip(ARM_NAMES,q))
                if not lagged and q[0] > math.radians(2.5):
                    slow_wrist = dict(self.q, left_arm_joint5=start['left_arm_joint5'])
                    self.b.robot.messages['joints'][-1] = (at-.0001,None)
                    self.b.robot.motion_observer(slow_wrist)
                    time.sleep(.11)
                    self.b.robot.motion_observer(slow_wrist)
                    lagged = True
                self.b.robot.messages['joints'][-1] = (at,None)
                self.b.robot.motion_observer(self.q)
        self.b.robot.execute = move
        plan = self.call('motion.plan_two_joint_shake', {'arm': 'left'})
        self.assertEqual(plan['status'], 'planned', plan['error'])
        geometry = plan['data']['summary']['geometry']
        self.assertAlmostEqual(geometry['axis_tilt_from_base_vertical_deg'], 5.42)
        self.assertAlmostEqual(geometry['joint1_axis_tilt_deg'],12.)
        for key in ('sweep_check', 'compensated_path_check'):
            self.assertAlmostEqual(geometry[key]['max_inactive_position_delta_rad'], .01)
            self.assertAlmostEqual(geometry[key]['max_endpoint_error_rad'], .002)
        self.assertGreater(geometry['sweep_check']['max_normalized_progress_difference'], .0002)
        self.assertGreater(geometry['compensated_path_check']['max_path_deviation_rad'], .0002)
        self.assertLess(plan['data']['summary']['planned_rim_height_range_m'][0],0.)
        self.assertNotIn('axis_tilt_limit_deg', geometry)
        result = self.call('motion.execute', {'plan_id': plan['data']['plan_id']}, execute=True)
        self.assertEqual(result['status'], 'succeeded', result['error'])
        self.assertGreater(result['data']['feedback']['max_normalized_sync_error'],.4)
        self.assertLess(result['data']['feedback']['rim_height_range_m'][0],0.)
        for name, amplitude in zip(two_joint_shake.moving_names('left'), [3.,5.]):
            feedback = result['data']['feedback']['joints'][name]
            self.assertEqual(feedback['observed_cycles'],3)
            np.testing.assert_allclose(feedback['observed_offset_deg'],[-amplitude,amplitude],atol=.02)
        self.b.load_may_be_held = False
        self.assertEqual(self.call('motion.plan_two_joint_shake', {'arm':'left'})['status'], 'rejected')
