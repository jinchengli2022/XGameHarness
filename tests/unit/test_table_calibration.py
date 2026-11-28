import unittest
import numpy as np

from experiments.calibration.table import mean_pose
from experiments.calibration.table import quaternion_pose
from experiments.calibration.table import table_from_marker
from experiments.calibration.table import transform


class TableGeometryTests(unittest.TestCase):
    def test_height_correction_follows_marker_normal_not_camera_z(self):
        camera_marker = quaternion_pose([.2,.3,.8],[np.sin(.4),0,0,np.cos(.4)])
        camera_table = table_from_marker(camera_marker,.005)
        table_marker = np.linalg.inv(camera_table) @ camera_marker
        np.testing.assert_allclose(table_marker[:3,3],[0,0,.005],atol=1e-12)
        np.testing.assert_allclose(table_marker[:3,:3],np.eye(3),atol=1e-12)

    def test_both_arm_targets_reconstruct_same_table_target(self):
        camera_table = quaternion_pose([.01,.03,.6],[1,0,0,0])
        table_tcp = transform(translation=[.10,.05,.08])
        flange_tcp = transform(translation=[.21408,0,-.00593])
        for camera_neutral in (quaternion_pose([-.2,.1,.4],[0,0,0,1]),
                               quaternion_pose([.2,.1,.4],[0,0,.70710678,.70710678])):
            neutral_table = np.linalg.inv(camera_neutral) @ camera_table
            neutral_flange_target = neutral_table @ table_tcp @ np.linalg.inv(flange_tcp)
            reconstructed = np.linalg.inv(camera_table) @ camera_neutral @ neutral_flange_target @ flange_tcp
            np.testing.assert_allclose(reconstructed,table_tcp,atol=1e-12)

    def test_mean_rotation_is_proper_and_handles_quaternion_sign(self):
        first = quaternion_pose([1,2,3],[.2,.3,.4,.8])
        second = quaternion_pose([1,2,3],[-.2,-.3,-.4,-.8])
        actual = mean_pose([first,second])
        np.testing.assert_allclose(actual,first,atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(actual[:3,:3]),1)

    def test_invalid_quaternion_rejected(self):
        for q in ([0,0,0,0],[0,0,float('nan'),1]):
            with self.assertRaises(ValueError):
                quaternion_pose([0,0,0],q)
