import copy
import unittest
import numpy as np
from bright2.core.frames import pose_from_xyzrpy
from bright2.core.motion.case1 import build_geometry, check_pose, vertical_in_neutral
from bright2.core.motion.cartesian import line_check, solve_pose


def profile():
    return {'T_cup_tcp': pose_from_xyzrpy([0, 0, .07, 0, 0, 0]).tolist(),
            'mouth_center_cup_m': [0., 0., 0.], 'opening_axis_cup': [0., 0., -1.], 'die_center_die_m': [0., 0., 0.],
            'pregrasp_offset_neutral_m': [0., -.06, 0.], 'cup_inner_radius_m': .035,
            'cup_outer_radius_m': .04, 'cup_inner_height_m': .08, 'die_size_m': .016,
            'tool_radius_m': .02, 'lift_m': .06, 'margin_m': .003, 'position_uncertainty_m': .002}


def geometry(**changes):
    p = profile(); p.update(changes)
    return build_geometry(pose_from_xyzrpy([-.15, 0., 0., 0., 0., 0.]),
                          pose_from_xyzrpy([.15, 0., .008, 0., 0., 0.]), p, [0,0,1])


class Case1GeometryTests(unittest.TestCase):
    def test_rotated_neutral_frame_still_lifts_along_base_z(self):
        base_neutral = pose_from_xyzrpy([.4, -.2, .3, .6, -.4, .2])
        neutral_base = np.linalg.inv(base_neutral)
        cup_base = pose_from_xyzrpy([-.15, 0, .5, 0, 0, 0])
        die_base = pose_from_xyzrpy([.15, 0, .508, 0, 0, 0])
        p = profile()
        p['pregrasp_offset_neutral_m'] = (base_neutral[:3,:3].T @ np.array([0,-.06,0])).tolist()
        g = build_geometry(neutral_base @ cup_base, neutral_base @ die_base, p, vertical_in_neutral(base_neutral))
        lift = base_neutral @ np.array(g['targets_neutral']['lift'])
        grasp = base_neutral @ np.array(g['targets_neutral']['approach'])
        np.testing.assert_allclose(lift[:3,3]-grasp[:3,3], [0,0,.06], atol=1e-12)
        cover = base_neutral @ np.array(g['targets_neutral']['cover'])
        np.testing.assert_allclose(cover[:3,3], [.15,0,.57], atol=1e-12)
        self.assertNotIn('table', g)

    def test_absolute_height_needs_no_table_origin_or_survey(self):
        g = build_geometry(pose_from_xyzrpy([-.15,0,.7,0,0,0]),
                           pose_from_xyzrpy([.15,0,.708,0,0,0]), profile(), [0,0,1])
        self.assertAlmostEqual(g['support_height_m'], .7)
        self.assertIn('operator', g['support_source'])

    def test_reveal_is_vertical_and_return_is_exact_parking_pose(self):
        g = geometry(); targets = g['targets_neutral']
        np.testing.assert_allclose(np.array(targets['reveal'])[:3, 3]-np.array(targets['cover'])[:3, 3], [0, 0, .06])
        np.testing.assert_allclose(targets['approach'], targets['lower'])
        np.testing.assert_allclose(targets['pregrasp'], targets['retreat'])
        for pose in targets.values(): np.testing.assert_allclose(np.array(pose)[:3, :3], np.eye(3))

    def test_cup_origin_is_not_tcp_and_offset_rotates_with_model(self):
        cup = pose_from_xyzrpy([-.15, 0, .09, 0, 0, np.pi/2])
        p = profile(); p['mouth_center_cup_m'] = [0, 0, -.09]
        p['T_cup_tcp'] = pose_from_xyzrpy([.01, 0, -.02, 0, 0, 0]).tolist()
        g = build_geometry(cup,
                           pose_from_xyzrpy([.15,0,.008,0,0,0]), p, [0,0,1])
        np.testing.assert_allclose(np.array(g['targets_neutral']['approach'])[:3,3], [-.15,.01,.07], atol=1e-12)

    def test_small_cup_short_lift_and_bad_grasp_rejected(self):
        for change in ({'cup_inner_radius_m': .018}, {'cup_inner_height_m': .018}, {'lift_m': .02},
                       {'opening_axis_cup': [0,0,1]}, {'tool_radius_m': .09},
                       {'pregrasp_offset_neutral_m': [0,0,.06]}):
            with self.subTest(change=change), self.assertRaises(ValueError): geometry(**change)

    def test_inconsistent_cup_and_die_support_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'inconsistent'):
            build_geometry(pose_from_xyzrpy([-.15,0,.02,0,0,0]),
                           pose_from_xyzrpy([.15,0,.008,0,0,0]), profile(), [0,0,1])

    def test_die_model_origin_is_not_assumed_to_be_its_center(self):
        p = profile(); p['die_center_die_m'] = [.008, .008, .008]
        g = build_geometry(pose_from_xyzrpy([-.15,0,0,0,0,0]),
                           pose_from_xyzrpy([.142,-.008,0,0,0,0]), p, [0,0,1])
        np.testing.assert_allclose(g['die_center_neutral_m'], [.15,0,.008], atol=1e-12)
        np.testing.assert_allclose(np.array(g['targets_neutral']['cover'])[:2,3], [.15,0], atol=1e-12)

    def test_transit_must_clear_die_and_contact_must_not_penetrate(self):
        g = geometry(); low = np.array(g['targets_neutral']['cover'])
        with self.assertRaises(ValueError): check_pose(g, low, 'transfer')
        low[2,3] -= .01
        with self.assertRaises(ValueError): check_pose(g, low, 'cover')

    def test_line_check_rejects_sideways_sweep_orientation_and_overshoot(self):
        start = np.eye(4); target = start.copy(); target[2,3] = .1
        for bad in (pose_from_xyzrpy([.004,0,.05,0,0,0]), pose_from_xyzrpy([0,0,.11,0,0,0]),
                    pose_from_xyzrpy([0,0,.05,.02,0,0])):
            with self.assertRaises(ValueError): line_check(bad, start, target)
        self.assertAlmostEqual(line_check(pose_from_xyzrpy([0,0,.05,0,0,0]), start, target), .05)


if __name__ == '__main__': unittest.main()
