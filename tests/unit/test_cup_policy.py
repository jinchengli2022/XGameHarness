"""Cup grasp invariants; independent of live reachability or hardware motion."""
import math
from pathlib import Path
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from bright2.core.frames import pose_from_xyzrpy
from bright2.core.kinematics import ArmKinematics
from bright2.core.motion.orientation import cup_target, JOINT_MARGIN_RAD, solve
from bright2.core.motion.arm import make_absolute_goal
from bright2.core.motion.direct import target_pose
from bright2.capabilities.registry import validate_call, describe
from bright2.contracts import CapabilityError
import tests.unit.test_target_orientation as fixtures


class CupPolicyTests(unittest.TestCase):
    def test_normal_upright_sideways_and_tilt_match_agreed_grasps(self):
        base=pose_from_xyzrpy([.3,.2,.8,.2,-.3,.7])
        xyz=base[:3,3]+[.4,0,.1]
        tcp=pose_from_xyzrpy([.214,0,-.006,.3,-.2,.1])
        cases=[([0,0,-1],[1,0,0],[0,0,1]),
               ([0,0,1],[1,0,0],[0,0,-1]),
               ([-1,0,0],[0,0,-1],[1,0,0]),
               ([0,1,0],[0,0,-1],[0,-1,0]),
               ([-1,0,-1],[1/math.sqrt(2),0,-1/math.sqrt(2)],
                [1/math.sqrt(2),0,1/math.sqrt(2)])]
        for opening,forward,up in cases:
            with self.subTest(opening=opening):
                pose,info=cup_target(base,xyz,tcp,opening)
                gripper=pose[:3,:3]@tcp[:3,:3].T
                np.testing.assert_allclose(gripper[:,0],forward,atol=1e-12)
                np.testing.assert_allclose(gripper[:,2],up,atol=1e-12)
                np.testing.assert_allclose(pose[:3,3],xyz)
        # Upright reverses the same gripper face, with approach unchanged.
        normal,_=cup_target(base,xyz,tcp,[0,0,-1])
        upright,_=cup_target(base,xyz,tcp,[0,0,1])
        a=normal[:3,:3]@tcp[:3,:3].T; b=upright[:3,:3]@tcp[:3,:3].T
        np.testing.assert_allclose(a.T@b, np.diag([1,-1,-1]),atol=1e-12)

    def test_every_axis_preserves_rigid_grasp_and_rectifies_mouth_down(self):
        rng=np.random.default_rng(155)
        tcp=pose_from_xyzrpy([.214,0,-.006,.3,-.2,.1])
        for origin in ([.3,.25,.8,.2,-.3,.7],[.3,-.25,.8,-.2,.3,-.7]):
            base=pose_from_xyzrpy(origin)
            for raw in list(rng.normal(size=(100,3)))+[[0,0,-1],[0,0,1]]:
                opening=np.array(raw)/np.linalg.norm(raw)
                xyz=base[:3,3]+rng.uniform(-.4,.4,3)
                pose,info=cup_target(base,xyz,tcp,opening)
                R=pose[:3,:3]@tcp[:3,:3].T
                np.testing.assert_allclose(R.T@R,np.eye(3),atol=1e-12)
                self.assertAlmostEqual(np.linalg.det(R),1.)
                np.testing.assert_allclose(R[:,2],-opening,atol=1e-12)
                # Cup axis in TCP is a constant across every world orientation.
                np.testing.assert_allclose(pose[:3,:3].T@opening,tcp[:3,:3].T@[0,0,-1],atol=1e-12)
                upright=np.array(info['upright_reference_tcp_base'])
                delta=np.array(info['rigid_transform_to_upright_base'])
                np.testing.assert_allclose(delta@pose,upright,atol=1e-12)
                np.testing.assert_allclose(delta[:3,:3]@opening,[0,0,-1],atol=1e-12)
                np.testing.assert_allclose((delta@np.r_[xyz,1])[:3],xyz,atol=1e-12)
                for offset in ([0,0,0], [.04,.02,.03],[-.04,-.02,0]):
                    # Arbitrary contact coordinates remain fixed relative to TCP.
                    np.testing.assert_allclose(delta@pose@np.r_[offset,1],upright@np.r_[offset,1],atol=1e-12)
                if info['approach_policy']=='world_down_projection':
                    self.assertLess(R[2,0],0.)

    def test_world_gravity_and_radial_heading_ignore_mount_rotation(self):
        for xyz in ([.7,.5,.9],[-.1,.5,.9],[-.1,-.1,.9],[.7,-.1,.9]):
            poses=[]
            for rotation in ([0,0,0],[.8,-.4,2.]):
                base=pose_from_xyzrpy([.3,.2,.8]+rotation)
                pose,info=cup_target(base,xyz,np.eye(4),[0,0,-1]);poses.append(pose)
                radial=np.array(xyz)-base[:3,3];radial[2]=0;radial/=np.linalg.norm(radial)
                np.testing.assert_allclose(pose[:3,0],radial)
                np.testing.assert_allclose(pose[:3,2],[0,0,1])
            np.testing.assert_allclose(*poses)

    def test_near_vertical_heading_and_radial_degeneracy_are_deterministic(self):
        for opening in ([0,0,-1],[0,0,1],[.01,0,-1],[.01,0,1]):
            pose,info=cup_target(np.eye(4),[0,0,.4],np.eye(4),opening)
            self.assertEqual(info['heading_source'],'base_link_positive_x')
            self.assertEqual(info['approach_policy'],'radial_near_vertical')
            self.assertGreater(pose[0,0],.99)
        for bad in (None,[0,0,0],[1,2],[0,0,float('nan')],[0,0,float('inf')]):
            with self.subTest(bad=bad),self.assertRaises(ValueError):
                cup_target(np.eye(4),[.4,.2,.1],np.eye(4),bad)

    def test_cup_ik_transforms_direction_without_translation_for_both_arms(self):
        kin,tcp,base,point,state=fixtures.TargetOrientationTests().scene()
        base=pose_from_xyzrpy([.2,-.3,.8,.3,-.2,.7])
        kin.zero=pose_from_xyzrpy([.2,.1,0,.2,-.3,.1])
        kin.chain=[]  # Cup planning must not impose J5 shake geometry.
        kin.lower=np.full(6,-4.);kin.upper=np.full(6,4.)
        opening=(base@kin.zero)[:3,:3].T@np.array([-1.,0,0])
        targets=[]
        for side,delta in [('left',0.),('right',.15)]:
            kin.names=[side+'_arm_joint'+str(i) for i in range(1,7)]
            current=dict(state);current.update(zip(kin.names,[.25+delta,-.1,.2,.4,-.3,.2]))
            goal,info=make_absolute_goal({side:(kin,tcp)},base,current,point,
                                         orientation='cup',arm=side,opening_direction=opening)
            desired=np.array(info['target_tcp_base']);targets.append(desired)
            actual=base@kin.fk([goal[n] for n in kin.names])@tcp
            np.testing.assert_allclose(actual,desired,atol=.001)
            np.testing.assert_allclose(info['ik']['approach_direction_base'],[0,0,-1],atol=1e-12)
            self.assertEqual(info['ik']['cup_azimuth_deg'], 0.)
            self.assertIsNone(info['arrival_axis_tilt_limit_deg'])
            self.assertEqual(info['ik']['reserved_shake_amplitude_deg'],0.)
            self.assertEqual(info['ik']['arm_origin_frame'],side+'_arm_base_link')
            neutral=np.linalg.inv(base@kin.zero)@desired
            reconstructed=target_pose(base@kin.zero,point,Rotation.from_matrix(neutral[:3,:3]).as_quat())
            np.testing.assert_allclose(reconstructed,desired,atol=1e-12)
        np.testing.assert_allclose(*targets,atol=1e-12)

    def test_recorded_grasp_finds_an_axial_alternative(self):
        model = Path(__file__).resolve().parents[1] / 'fixtures/ex001_left_arm.urdf'
        kin = ArmKinematics(model.read_text(), 'left')
        # Stage 1 measurement that rejected the original radial heading by 9.55 degrees.
        center = np.array([.3380157161, -.1223097382, -.1486343828])
        opening = np.array([-.0511312727, -.0117302358, -.9986230493])
        seed = np.array([-.38982, 2.07257, -.66977, -1.40707, .01659, -.00706])
        tcp = pose_from_xyzrpy([.21408, 0., -.00593, 0., 0., 0.])
        q, info = solve(kin, tcp, np.eye(4), center, seed, None, cup=True,
                        opening_direction=opening)
        self.assertEqual(info['approach_policy'], 'cup_axis_search')
        self.assertGreater(abs(info['cup_azimuth_deg']), 1.)
        self.assertTrue(np.all(q >= kin.lower + JOINT_MARGIN_RAD))
        self.assertTrue(np.all(q <= kin.upper - JOINT_MARGIN_RAD))
        ideal = np.asarray(info['desired_tcp_base'])
        actual = kin.fk(q) @ tcp
        radial, _ = cup_target(np.eye(4), ideal[:3, 3], tcp, opening)
        spin = Rotation.from_rotvec(opening * np.deg2rad(info['cup_azimuth_deg']))
        np.testing.assert_allclose(ideal[:3, :3], spin.as_matrix() @ radial[:3, :3], atol=1e-8)
        np.testing.assert_allclose(ideal[:3, 2], -opening, atol=1e-8)
        target = (kin.zero @ np.r_[center, 1.])[:3]
        self.assertLess(np.linalg.norm(actual[:3, 3] - target), .001)
        self.assertLess(np.rad2deg(Rotation.from_matrix(ideal[:3, :3].T @ actual[:3, :3]).magnitude()), .5)
        np.testing.assert_allclose(info['rigid_transform_to_upright_base'] @ ideal,
                                   info['upright_reference_tcp_base'], atol=1e-10)

    def test_axis_search_cannot_rescue_unreachable_center(self):
        model = Path(__file__).resolve().parents[1] / 'fixtures/ex001_left_arm.urdf'
        kin = ArmKinematics(model.read_text(), 'left')
        with self.assertRaisesRegex(ValueError, '沿杯口轴搜索抓取方位后无合格逆解'):
            solve(kin, np.eye(4), np.eye(4), [2., 0., 0.], np.zeros(6), None,
                  cup=True, opening_direction=[0., 0., -1.])

    def test_contract_requires_opening_and_keeps_direct_motion_generic(self):
        common=dict(arm='right',frame='right_neutral',position_m=[.4,.2,.1],calibration_id='a'*64)
        args=dict(common,opening_direction=[0,0,-1])
        validate_call('motion.plan_cup',args)
        with self.assertRaises(CapabilityError):validate_call('motion.plan_cup',common)
        with self.assertRaises(CapabilityError):describe('motion.plan_target')
        for bad in ([1,2],[0,False,1],[float('nan'),0,1]):
            with self.assertRaises(CapabilityError):validate_call('motion.plan_cup',dict(args,opening_direction=bad))
        for orientation in ('keep','auto'):
            with self.assertRaises(CapabilityError):validate_call('motion.plan_cup',dict(args,orientation=orientation))
            with self.assertRaises(CapabilityError):validate_call('motion.move_target',dict(common,orientation=orientation),True)
        validate_call('motion.move_target',dict(common,quaternion_xyzw=[0,0,0,1]),True)
        with self.assertRaises(CapabilityError):
            validate_call('motion.move_target',dict(args,quaternion_xyzw=[0,0,0,1]),True)
