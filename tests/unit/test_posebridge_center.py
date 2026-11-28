import unittest
import numpy as np
from bright2.core.frames import pose_from_xyzrpy
from bright2.adapters.posebridge.validation import convert_object, validate_result
from bright2.adapters.posebridge.settings import DEFAULT_POSEBRIDGE


def response():
    return {"request_id": "test-123", "object": "骰盅", "status": "estimated",
            "frame_id": DEFAULT_POSEBRIDGE["frame_id"], "timestamp_ms": 12000.,
            "capture_to_result_ms": 2500., "width": 1280, "height": 720,
            "object_to_opencv_camera_m": pose_from_xyzrpy([.1, -.2, .7, 0, 0, np.pi / 2]).tolist()}

def center_response():
    return dict(response(), object="白色大骰子", result_type="center",
                object_to_opencv_camera_m=None, center_camera_m=[.1, -.2, .7],
                center_pixel=[640, 360], cup_center_camera_m=None,
                cup_opening_direction_camera=None,
                pose_validation={"method": "mask_center_depth", "status": "accepted"})

def solution():
    return {"reference_snapshot": {"views": {"head": {"K": np.eye(3).tolist(), "D": [0.] * 5}}},
            "pairs": {s: {"robot_mapping_candidate": {
                "T_head_neutral_candidate": pose_from_xyzrpy([x, 0, 0, 0, .2, 0]).tolist()}}
                for s, x in (("left", -.3), ("right", .3))}}

class CenterTests(unittest.TestCase):

    def test_center_point_roundtrip_without_invented_orientation(self):
            result = convert_object(center_response(), DEFAULT_POSEBRIDGE, solution(), expected_object="白色大骰子")
            self.assertFalse(result["orientation_available"])
            self.assertEqual(result["position_semantics"], "visible_surface_sample")
            self.assertEqual(result["center_pixel"], [640, 360])
            for side in ("left", "right"):
                frame = result["object_frames"][side + "_neutral"]
                self.assertEqual(set(frame), {"xyz_m"})
                mapping = np.array(solution()["pairs"][side]["robot_mapping_candidate"]["T_head_neutral_candidate"])
                np.testing.assert_allclose((mapping @ np.r_[frame["xyz_m"], 1])[:3], [.1, -.2, .7])
            with self.assertRaisesRegex(ValueError, "orientation"):
                convert_object(center_response(), dict(DEFAULT_POSEBRIDGE, target_offset_object_m=[0, 0, 0]),
                               solution(), expected_object="白色大骰子")

    def test_center_invalid_or_failed_results_cannot_supply_coordinates(self):
            invalid = [{"center_camera_m": v} for v in (None, [1, 2], [True, 0, 1],
                       [0, 0, float("nan")], [0, 0, 0], [0, 0, -1])]
            invalid += [{"center_pixel": [-1, 2]}, {"center_pixel": [1.5, 2]},
                        {"pose_validation": {"method": "mask_center_depth", "status": "no_center_depth"}},
                        {"object_to_opencv_camera_m": np.eye(4).tolist()},
                        {"status": "pose_unavailable"}, {"result_type": "unknown"}]
            for change in invalid:
                with self.subTest(change=change), self.assertRaises(ValueError):
                    validate_result(dict(center_response(), **change), DEFAULT_POSEBRIDGE, expected_object="白色大骰子")
            failed = dict(center_response(), status="pose_unavailable", center_camera_m=None)
            self.assertIsNone(validate_result(failed, DEFAULT_POSEBRIDGE, expected_object="白色大骰子"))


class CupGeometryTests(unittest.TestCase):
    def cup_response(self):
        return dict(response(), cup_center_camera_m=[.13,-.18,.73],
                    cup_opening_direction_camera=[1.,2.,-3.])

    def test_center_and_axis_transform_for_both_arms_without_origin_confusion(self):
        result=convert_object(self.cup_response(),DEFAULT_POSEBRIDGE,solution())
        self.assertEqual(result['object_frames']['head_camera']['xyz_m'],[.1,-.2,.7])
        self.assertEqual(result['cup_geometry_frames']['head_camera']['position_m'],[.13,-.18,.73])
        opening=np.array([1.,2.,-3.])/np.sqrt(14)
        for side in ('left','right'):
            T=np.array(solution()['pairs'][side]['robot_mapping_candidate']['T_head_neutral_candidate'])
            geometry=result['cup_geometry_frames'][side+'_neutral']
            np.testing.assert_allclose((T@np.r_[geometry['position_m'],1])[:3],[.13,-.18,.73],atol=1e-12)
            np.testing.assert_allclose(T[:3,:3]@geometry['opening_direction'],opening,atol=1e-12)
            self.assertAlmostEqual(np.linalg.norm(geometry['opening_direction']),1.)
        self.assertEqual(result['target']['status'],'not_configured')

    def test_explicit_geometry_without_matrix_does_not_invent_full_pose(self):
        raw=dict(self.cup_response(),object_to_opencv_camera_m=None)
        result=convert_object(raw,DEFAULT_POSEBRIDGE,solution())
        self.assertEqual(result['result_type'],'cup_geometry')
        self.assertEqual(result['object_frames'],{})
        self.assertFalse(result['orientation_available'])
        self.assertTrue(result['opening_direction_available'])
        self.assertIn('right_neutral',result['cup_geometry_frames'])
        with self.assertRaisesRegex(ValueError,'full orientation'):
            convert_object(raw,dict(DEFAULT_POSEBRIDGE,target_offset_object_m=[0,0,0]),solution())

    def test_missing_geometry_never_falls_back_to_model_origin_or_axis(self):
        old=convert_object(response(),DEFAULT_POSEBRIDGE,solution())
        self.assertNotIn('cup_geometry_frames',old)
        partial=convert_object(dict(response(),cup_center_camera_m=[.1,.2,.8]),DEFAULT_POSEBRIDGE,solution())
        self.assertNotIn('cup_geometry_frames',partial)
        alias=dict(response(),center_camera_m=[.1,.2,.8],cup_opening_direction_camera=[0,0,-1])
        result=convert_object(alias,DEFAULT_POSEBRIDGE,solution())
        self.assertEqual(result['cup_geometry_frames']['head_camera']['position_m'],[.1,.2,.8])

    def test_invalid_geometry_or_failed_detection_is_rejected(self):
        for values in ([0,0,0],[1,2],[False,0,1],[0,0,float('nan')],[0,0,float('inf')]):
            with self.subTest(axis=values),self.assertRaises(ValueError):
                validate_result(dict(self.cup_response(),cup_opening_direction_camera=values),DEFAULT_POSEBRIDGE)
        for change in ({'cup_center_camera_m':[0,0,-1]}, {'cup_center_camera_m':[False,0,1]},
                       {'status':'pose_unavailable','object_to_opencv_camera_m':None}):
            with self.subTest(change=change),self.assertRaises(ValueError):
                validate_result(dict(self.cup_response(),**change),DEFAULT_POSEBRIDGE)
