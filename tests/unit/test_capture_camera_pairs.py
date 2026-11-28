import copy
import json
from pathlib import Path
import subprocess
import tempfile
import unittest

from experiments.calibration.capture import assess
from experiments.calibration.capture import capture_position
from experiments.calibration.capture import totals
from experiments.calibration.capture import run_snapshot


def frame(stamp=10.):
    identity = [[1.,0.,0.,0.],[0.,1.,0.,0.],[0.,0.,1.,0.],[0.,0.,0.,1.]]
    return {'stamp':stamp, 'views':{n:{'image_stamp':stamp,'skew_ms':0.,
        'marker_id_0_detected':True,'K':[1,2,3],'D':[0],'model':'test'} for n in ('head','left','right')},
        'image_state_skews_ms':{'left':0.,'right':0.}, 'source_sha256':{'calibration':'abc'},
        'robot_configuration':{n:{'stamp':stamp,'names':[n],'position':[0.]} for n in ('head','lift')},
        'T_head_frame':{'left_link6':copy.deepcopy(identity),'right_link6':copy.deepcopy(identity)},
        'marker':{'candidate_errors_px':[.1,.5]}}


class CaptureTests(unittest.TestCase):
    def test_partial_visibility_and_stale_frames(self):
        data = frame()
        data['views']['right']['marker_id_0_detected'] = False
        quality, stamps = assess(data, None, None)
        self.assertEqual(quality['valid_pairs'], {'left':True,'right':False})
        quality, _ = assess(data, None, stamps)
        self.assertFalse(any(quality['valid_pairs'].values()))

    def test_rejects_changed_configuration_and_intrinsics(self):
        reference = frame()
        for mutation in (
            lambda d: d['T_head_frame']['left_link6'][0].__setitem__(3,.01),
            lambda d: d['robot_configuration']['head'].__setitem__('position',[.1]),
            lambda d: d['robot_configuration']['lift'].__setitem__('position',[.02]),
            lambda d: d['views']['head'].__setitem__('K',[9]),
            lambda d: d.__setitem__('source_sha256',{}),
        ):
            data = frame(11.)
            mutation(data)
            with self.subTest(data=data):
                quality, _ = assess(data, reference, None)
                self.assertTrue(quality['reasons'])
                self.assertFalse(any(quality['valid_pairs'].values()))

    def test_rejects_unsynchronized_stale_and_bad_fit(self):
        for mutation in (
            lambda d:d['views']['head'].__setitem__('skew_ms',81),
            lambda d:d['robot_configuration']['head'].__setitem__('stamp',9.),
            lambda d:d['marker'].__setitem__('candidate_errors_px',[2.]),
            lambda d:d['views']['head'].__setitem__('image_stamp',float('nan')),
        ):
            data = frame();mutation(data)
            quality,_ = assess(data,None,None)
            self.assertFalse(any(quality['valid_pairs'].values()))

    def test_records_failures_and_counts_pairs_separately(self):
        session = {'positions':[],'frames_per_position':3,'min_valid':2}
        calls = []
        def runner(cmd, **kw):
            calls.append(cmd)
            destination = Path(kw['env']['BRIGHT2_FRAME_OUTPUT'])
            destination.mkdir()
            if len(calls) == 2:
                return subprocess.CompletedProcess(cmd,1)
            data = frame(10.+len(calls))
            data['views']['right']['marker_id_0_detected'] = False
            (destination/'frames.json').write_text(json.dumps(data))
            return subprocess.CompletedProcess(cmd,0)
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)
            reference,stamps=capture_position(session,out,out,'validation',None,None,runner)
            saved=json.loads((out/'session.json').read_text())
            self.assertEqual(saved['positions'][0]['valid_counts'],{'left':2,'right':0})
            self.assertEqual(totals(saved)['validation'],{'left':1,'right':0})
            self.assertEqual(saved['positions'][0]['frames'][1]['status'],'failed')
            self.assertIsNotNone(reference)
            saved['positions'][0]['excluded']=True
            self.assertEqual(totals(saved)['validation']['left'],0)

    def test_interruption_preserves_partial_data_without_counting_position(self):
        session={'positions':[],'frames_per_position':3,'min_valid':1}
        count=0
        def runner(cmd, **kw):
            nonlocal count
            count+=1
            if count==2: raise KeyboardInterrupt
            destination=Path(kw['env']['BRIGHT2_FRAME_OUTPUT']);destination.mkdir()
            (destination/'frames.json').write_text(json.dumps(frame()))
            return subprocess.CompletedProcess(cmd,0)
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(KeyboardInterrupt):
                capture_position(session,Path(tmp),Path(tmp),'fit',None,None,runner)
            saved=json.loads((Path(tmp)/'session.json').read_text())
            self.assertEqual(saved['positions'][0]['status'],'interrupted')
            self.assertEqual(saved['positions'][0]['valid_counts']['left'],1)
            self.assertEqual(totals(saved)['fit']['left'],0)

    def test_timeout_terminates_subprocess(self):
        with self.assertRaises(subprocess.TimeoutExpired):
            run_snapshot(['python3','-c','import time; time.sleep(10)'],timeout=.1,
                         stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)


if __name__ == '__main__':
    unittest.main()
