"""Run explicitly in the existing OpenCV/SciPy container, no dependency skips."""
import copy
import unittest
import numpy as np
from bright2.core.calibration import MARKER_POINTS
from bright2.core.calibration import estimate_marker
from bright2.core.calibration import model
from bright2.core.calibration import pose_delta
from experiments.calibration.inspect import project
from experiments.calibration.solve import decode
from experiments.calibration.solve import fit_pair
from experiments.calibration.solve import safe_path
from experiments.calibration.solve import robot_mapping_candidate
from pathlib import Path


def synthetic():
    camera=decode(np.array([.3,.02,.01,-.25,.1,.3]))
    views={'head':{'K':[[720.,0,640],[0,720.,360],[0,0,1]],'D':[.02,-.01,0,0,0],'model':'pinhole'},
           'left':{'K':[[280.,0,320],[0,279.,240],[0,0,1]],'D':[-.015,-.003,-.005,.003],'model':'fisheye'}}
    records=[]
    for i in range(8):
        head=decode(np.array([2.6,.08+.04*i,.03*i,-.1+.03*i,-.15+.02*(i%3),.65+.015*i]))
        poses={'head':head,'left':np.linalg.inv(camera)@head}
        corners={n:project(MARKER_POINTS@p[:3,:3].T+p[:3,3],*model(views[n])) for n,p in poses.items()}
        estimated={n:estimate_marker(corners[n],*model(views[n]))[0][1] for n in poses}
        records.append({'role':'fit' if i<6 else 'validation','position':i+1,'poses':estimated,'corners':corners,'data':{'views':views}})
    return camera,records


class SolverTests(unittest.TestCase):
    def test_known_mixed_lens_geometry_and_no_validation_leakage(self):
        expected,records=synthetic()
        fitted,status=fit_pair(records,'left')
        delta=pose_delta(expected,fitted)
        self.assertLess(delta['translation_mm'],1e-3)
        self.assertLess(delta['rotation_deg'],1e-3)
        self.assertEqual(status['fit_positions'],list(range(1,7)))
        altered=copy.deepcopy(records)
        for r in altered:
            if r['role']=='validation':
                r['corners']['left']+=100
                r['poses']['left'][:3,3]+=10
        frozen,_=fit_pair(altered,'left')
        np.testing.assert_allclose(frozen,fitted,atol=1e-12)

    def test_insufficient_positions_rejected(self):
        _,records=synthetic()
        with self.assertRaises(ValueError):fit_pair(records[:5],'left')

    def test_session_path_cannot_escape(self):
        with self.assertRaises(ValueError):safe_path(Path('/tmp/session'),'../../etc/passwd')

    def test_candidate_mapping_direction_with_known_moving_arm(self):
        old=decode(np.array([.1,.2,0.,.1,.1,.3]))
        true=decode(np.array([.3,.2,0.,.1,.2,.3]))
        arm0=decode(np.array([0.,.1,0.,.4,0.,.2]))
        arm1=decode(np.array([.1,.1,0.,.41,0.,.2]))
        hand_eye=decode(np.array([.2,.1,0.,.02,.03,.04]))
        tcp=decode(np.array([0.,0.,0.,.214,0.,-.006]))
        frames={'left_neutral':old,'left_link6':old@arm0,
                'left_camera':old@arm0@hand_eye,'left_tcp':old@arm0@tcp}
        candidate=robot_mapping_candidate(frames,'left',true@arm0@hand_eye)
        np.testing.assert_allclose(candidate['T_head_neutral_candidate'],true,atol=1e-12)
        np.testing.assert_allclose(np.array(candidate['T_head_neutral_candidate'])@arm1@np.array(candidate['T_link6_camera_assumed']),true@arm1@hand_eye,atol=1e-12)
        self.assertFalse(candidate['executable'])


if __name__=='__main__':unittest.main()
