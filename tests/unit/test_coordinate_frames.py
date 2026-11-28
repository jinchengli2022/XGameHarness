import unittest
from bright2.core.motion.geometry import base_to_arm
import numpy as np

from bright2.core.frames import FrameSnapshot
from bright2.core.frames import pose_from_xyzrpy
from bright2.core.frames import xyzrpy_from_pose


def fixture(left=None, right=None, stamps=None):
    hnl = pose_from_xyzrpy([-.25,.1,.4,.1,.2,.3])
    hnr = pose_from_xyzrpy([.25,.1,.4,-.2,.1,-.3])
    cll = pose_from_xyzrpy([.02,.04,-.09,-.2,.1,1.2])
    crr = pose_from_xyzrpy([-.02,.04,-.09,.2,-.1,-1.2])
    merged = {"M_gripper_to_camL":cll, "M_gripper_to_camR":crr,
              "M_left_to_head":cll@np.linalg.inv(hnl), "M_right_to_head":crr@np.linalg.inv(hnr)}
    return FrameSnapshot(merged,[.21408,0,-.00593],
                         {"left":np.eye(4) if left is None else left,
                          "right":np.eye(4) if right is None else right},
                         stamps or {"left":100.,"right":100.01},100.)


class CoordinateFrameTests(unittest.TestCase):
    def test_all_frame_pairs_round_trip_and_composition(self):
        s=fixture(pose_from_xyzrpy([.1,.2,-.1,.2,.3,-.5]))
        target=pose_from_xyzrpy([.2,-.1,.8,.4,-.2,.1])
        for src in s.as_dict():
            for dst in s.as_dict():
                result=s.transform_pose(target,src,dst,timestamp=100.)
                np.testing.assert_allclose(s.transform_pose(result,dst,src,timestamp=100.),target,atol=1e-12)
        a=s.transform_point([.02,.03,.4],"left_camera","head_camera",timestamp=100.)
        b=s.transform_point(a,"head_camera","right_camera",timestamp=100.)
        direct=s.transform_point([.02,.03,.4],"left_camera","right_camera",timestamp=100.)
        np.testing.assert_allclose(b,direct,atol=1e-12)

    def test_moving_left_wrist_does_not_move_fixed_base_or_right_camera(self):
        old,new=fixture(),fixture(pose_from_xyzrpy([.1,0,0,0,.4,0]))
        for name in ("head_camera","left_neutral","right_neutral","right_camera"):
            np.testing.assert_allclose(old.as_dict()[name],new.as_dict()[name],atol=1e-12)
        self.assertFalse(np.allclose(old.as_dict()["left_camera"],new.as_dict()["left_camera"]))

    def test_tcp_compensation_restores_target_for_either_arm(self):
        s=fixture()
        target=pose_from_xyzrpy([.01,.04,.65,.1,.3,.2])
        for arm in ("left","right"):
            flange=s.preview_tcp_target(target,"head_camera",arm,timestamp=100.)
            result=np.array(s.as_dict()[f"{arm}_neutral"])@flange@s.T_link6_tcp
            np.testing.assert_allclose(result,target,atol=1e-12)

    def test_stale_unknown_nonrigid_inputs_rejected(self):
        with self.assertRaises(ValueError):
            fixture(stamps={"left":99.,"right":100.})
        s=fixture()
        for src,dst,stamp in (("pixels","head_camera",100.),("left_camera","head_camera",101.)):
            with self.assertRaises(ValueError):
                s.matrix(src,dst,timestamp=stamp)
        with self.assertRaises(ValueError):
            s.transform_pose(np.zeros((4,4)),"head_camera","left_camera",timestamp=100.)

    def test_xyzrpy_rotation_convention_and_singularities(self):
        for angles in ([.2,.4,-.7],[.3,np.pi/2,.9],[-.3,-np.pi/2,-.8]):
            pose=pose_from_xyzrpy([.1,.2,.3,*angles])
            np.testing.assert_allclose(pose_from_xyzrpy(xyzrpy_from_pose(pose)),pose,atol=1e-7)

class BodyTransformTests(unittest.TestCase):
    def test_body_transform_includes_lift_and_rotated_mount(self):
            xml = '''<robot><joint name="lift" type="prismatic"><parent link="base_link"/>
            <child link="lift_link"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/></joint>
            <joint name="mount" type="fixed"><parent link="lift_link"/><child link="left_arm_base_link"/>
            <origin xyz="0 .2 0" rpy="0 0 1.5707963267948966"/></joint></robot>'''
            pose = base_to_arm(xml, 'left', {'lift': .4})
            np.testing.assert_allclose(pose[:3, 3], [1, .2, .4])
            np.testing.assert_allclose(pose[:3, :3] @ [1, 0, 0], [0, 1, 0], atol=1e-12)
            with self.assertRaises(ValueError): base_to_arm(xml, 'right', {'lift': .4})
