import unittest
import numpy as np
from bright2.adapters.posebridge.validation import convert_object, validate_result
from bright2.adapters.posebridge.settings import DEFAULT_POSEBRIDGE
from tests.unit.test_posebridge import response, solution

class CupMetadataTests(unittest.TestCase):
    def test_new_origin_is_preserved_in_all_frames(self):
        raw=dict(response(), cup_origin_offset_from_base_m=.020,
                 cup_opening_direction_camera=[0,0,1],
                 cup_opening_axis_angles_camera_deg=[90,90,0])
        out=convert_object(raw,DEFAULT_POSEBRIDGE,solution())
        self.assertEqual(out['cup_origin_offset_from_base_m'],.020)
        self.assertEqual(out['cup_opening_axis_angles_camera_deg'],[90,90,0])
        np.testing.assert_allclose(out['object_frames']['head_camera']['matrix'],raw['object_to_opencv_camera_m'])
        for side in ('left','right'):
            mapping=np.array(solution()['pairs'][side]['robot_mapping_candidate']['T_head_neutral_candidate'])
            np.testing.assert_allclose(mapping@out['object_frames'][side+'_neutral']['matrix'],raw['object_to_opencv_camera_m'],atol=1e-12)

    def test_legacy_origin_and_missing_angles(self):
        out=convert_object(response(),DEFAULT_POSEBRIDGE,solution())
        self.assertEqual(out['cup_origin_offset_from_base_m'],0.)
        self.assertNotIn('cup_opening_axis_angles_camera_deg',out)
        self.assertEqual(out['object_frames']['head_camera']['xyz_m'],[.1,-.2,.7])

    def test_invalid_metadata_is_rejected(self):
        for key, values in [('cup_origin_offset_from_base_m',[None,True,-.02,float('nan'),'0.02']),
                            ('cup_opening_axis_angles_camera_deg',[[90,90],[90,90,181],[False,90,0],[90,float('inf'),0]])]:
            for value in values:
                with self.subTest(key=key,value=value),self.assertRaises(ValueError):
                    validate_result(dict(response(),**{key:value}),DEFAULT_POSEBRIDGE)

    def test_failed_result_cannot_retain_angles(self):
        with self.assertRaises(ValueError):
            validate_result(dict(response(),status='pose_unavailable',object_to_opencv_camera_m=None,
                                 cup_opening_axis_angles_camera_deg=[90,90,0]),DEFAULT_POSEBRIDGE)
