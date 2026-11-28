"""Exercise the actual stage scripts against a recording CLI, without a robot."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
FAKE_CONTROLLER = """import json, os
from atomic.common import StepFailed

def run_job(task, operation, arm, inputs, *, execute, debug_speed=False):
    if os.environ.get('RECORD_JOB_ONLY'):
        return {'status': 'succeeded', 'data': {'debug_speed': debug_speed, 'dice': [{'value': 1}]}}
    from atomic.shake_cup.__main__ import shake
    from atomic.grasp_cup.__main__ import grasp
    from atomic.release_and_home.__main__ import release_and_home
    from atomic.reveal_and_read_dice.__main__ import reveal
    try:
        return {'shake_cup': shake, 'grasp_cup': grasp, 'release_and_home': release_and_home, 'reveal_and_read_dice': reveal}[task](
            Fake(), operation, arm, **inputs)
    except StepFailed as exc:
        return exc.reply

class Fake:
    def invoke(self, key, cap, inputs, execute):
        with open(os.environ['CALLS'], 'a') as log:
            print(json.dumps([cap, key, inputs, execute]), file=log)
        data = {
            'perception.locate_object': {'calibration_id': 'a'*64,
                'cup_origin_offset_from_base_m': .005,
                'cup_geometry_frames': {s+'_neutral': {'position_m': [x,.0415,0], 'opening_direction': [0,1,0]}
                                        for s,x in [('left', .2), ('right', -.2)]},
                'object_frames': {
                s+'_neutral': {'matrix': [[1,0,0,x], [0,0,1,0], [0,-1,0,0], [0,0,0,1]]}
                for s,x in [('left', .2), ('right', -.2)]}},
            'motion.plan_home': {'plan_id': 'p-home'},
            'motion.plan_cup': {'plan_id': 'p-cup'},
            'gripper.command': {'arm': inputs.get('arm'), 'gripper_status': 'open_reached' if inputs.get('command') == 'open' else 'closed_reached'},
            'motion.plan_center_cup': {'plan_id': 'p-center', 'summary': {
                'mouth_target_xy_m': [.6, 0.], 'calibration_id': 'a'*64, 'shake_gap_m': .007}},
            'motion.plan_side_regrasp': {'plan_id': 'p-side', 'summary': {'heading_error_from_forward_deg': 2.}},
            'motion.plan_two_joint_shake': {'plan_id': 'p-wave', 'summary': {'motion': {
                'cycles': 3, 'actual_cruise_frequency_hz': 1.3, 'joint1_command_delay_s': .028}}},
            'motion.plan_linear': {'plan_id': 'p-test'},
            'motion.execute': {'motion_complete': True, 'feedback': {}},
            'observation.capture': {'observation_id': 'o-test'},
            'perception.recognize_dice': {'dice': [{'value': 4}]},
        }[cap]
        if cap == 'perception.locate_object' and inputs['object'] == 'white_die':
            data = {'calibration_id': os.environ.get('DIE_CALIBRATION', 'a'*64), 'observation_id': 'o-die',
                    'object_frames': {s+'_neutral': {'xyz_m': [x,.1,.01]}
                                      for s,x in [('left', .4), ('right', -.4)]}}
        if cap == 'gripper.command' and inputs.get('command') == 'open':
            if inputs.get('open_feedback_only'):
                data['gripper_status'] = 'open_command_completed'
            if os.environ.get('OPEN_FEEDBACK'):
                data['gripper_status'] = os.environ['OPEN_FEEDBACK']
        if cap == os.environ.get('FAIL_REQUEST') or key == os.environ.get('FAIL_STEP'):
            return {'status':'failed', 'request_id':key}
        if cap == 'perception.locate_object' and os.environ.get('NO_GEOMETRY'):
            data.pop('object_frames')
        if cap == 'gripper.command' and inputs.get('command') == 'close' and os.environ.get('CLOSE_OUTCOME'):
            return {'request_id':key,'capability':cap,'status':'unknown','executed':True,
                    'checks':{'gripper_command':'completed'}, 'data':{**data,'gripper_status':'close_not_fully_reached'},
                    'error': None if os.environ['CLOSE_OUTCOME'] == 'partial' else {'code':'TRANSPORT_UNKNOWN'}}
        if cap == 'motion.execute' and os.environ.get('FAIL_LIFT'):
            return {'status':'unknown','request_id':key}
        if cap == 'perception.recognize_dice' and os.environ.get('NO_DICE'):
            data = {'dice':[]}
        return {'status':'succeeded','data':data}
"""


class HarnessStageTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        for folder in ('state', 'atomic'):
            shutil.copytree(ROOT / folder, self.root / folder, ignore=shutil.ignore_patterns('__pycache__'))
        package = self.root / 'src/bright2/agent'
        package.mkdir(parents=True)
        for folder in [package, package.parent]:
            (folder / '__init__.py').touch()
        shutil.copyfile(ROOT / 'src/bright2/contracts.py', package.parent / 'contracts.py')
        (package / 'foreground.py').write_text(FAKE_CONTROLLER)
        self.calls = self.root / 'calls.jsonl'
        self.script = self.root / 'state/04_reveal_and_read_dice.sh'
        self.args = ['--execute', 'turn1', 'left', '0.02', 'a' * 64]

    def invoke(self, args, **env):
        return subprocess.run([self.script, *args], capture_output=True, text=True,
                              env=dict(os.environ, CALLS=str(self.calls), **env))

    def test_debug_suffix_all_stage_shells(self):
        for script in sorted((self.root/'state').glob('*.sh')):
            args = self.args if script.name.startswith('04') else self.args[:3]
            for extra in ([], ['--debug']):
                result = subprocess.run([script, *args, *extra], capture_output=True, text=True,
                                        env=dict(os.environ, RECORD_JOB_ONLY='1'))
                self.assertEqual(result.returncode, 0, (script.name, result.stderr))
                self.assertEqual(json.loads(result.stdout)['data']['debug_speed'], bool(extra))

    def test_interactive_cover_debug_suffix(self):
        import pty
        master, slave = pty.openpty()
        try:
            with subprocess.Popen([self.root/'state/02_cover_dice.sh', '--debug'], stdin=slave,
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                  env=dict(os.environ, RECORD_JOB_ONLY='1')) as proc:
                os.write(master, b'right\n')
                out, err = proc.communicate(timeout=10)
            self.assertEqual(proc.returncode, 0, err)
            self.assertIn('arm=right', err)
            self.assertTrue(json.loads(out)['data']['debug_speed'])
        finally:
            os.close(slave)
            os.close(master)

    def test_reveal_uses_completed_lift_then_new_image_in_one_session(self):
        result = self.invoke(self.args)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout)['data']['dice'], [{'value': 4}])
        calls = [json.loads(line) for line in self.calls.read_text().splitlines()]
        self.assertEqual([(c, k, execute) for c, k, _, execute in calls], [
            ('motion.plan_linear', 'turn1-plan', False), ('motion.execute', 'turn1-lift', True),
            ('observation.capture', 'turn1-image', False), ('perception.recognize_dice', 'turn1-read', False),
        ])
        self.assertEqual(calls[0][2]['delta_m'], [0, 0, 0.02])
        self.assertEqual(calls[1][2], {'plan_id': 'p-test'})
        self.assertEqual(calls[3][2], {'observation_id': 'o-test'})

    def test_unknown_lift_stops_before_capture(self):
        result = self.invoke(self.args, FAIL_LIFT='1')
        self.assertEqual(result.returncode, 3)
        self.assertEqual(json.loads(result.stdout)['request_id'], 'turn1-lift')
        self.assertEqual(len(self.calls.read_text().splitlines()), 2)

    def test_missing_dice_is_inconclusive(self):
        result = self.invoke(self.args, NO_DICE='1')
        self.assertEqual(result.returncode, 3)
        self.assertEqual(json.loads(result.stdout)['data']['dice'], [])

    def test_invalid_noninteractive_stage_requests_do_not_call_agent(self):
        for path in sorted((self.root / 'state').glob('0[2-3]*.sh')):
            self.assertEqual(subprocess.run([path], stdin=subprocess.DEVNULL, capture_output=True).returncode, 2)
            self.assertEqual(subprocess.run([path, "--help"], capture_output=True).returncode, 0)
        for args in (self.args[1:], [*self.args[:3], '-1', self.args[-1]],
                     [*self.args[:1], 'x' * 75, *self.args[2:]]):
            self.assertNotEqual(self.invoke(args).returncode, 0)
        self.assertFalse(self.calls.exists())

    def test_shake_preparation_order_and_failure_stops(self):
        self.script = self.root / 'state/03_shake_cup.sh'
        args = ['--execute', 'shake', 'right']
        steps = ['center-plan', 'center', 'open', 'regrasp-plan', 'regrasp', 'close', 'lift-plan', 'lift', 'plan', 'shake']
        for fail in (None, 'center', 'open', 'regrasp', 'close', 'lift'):
            with self.subTest(fail=fail):
                self.calls.unlink(missing_ok=True)
                result = self.invoke(args, FAIL_STEP='shake-'+fail if fail else '', CLOSE_OUTCOME='partial')
                self.assertEqual(result.returncode, 1 if fail else 0, result.stderr)
                calls = [json.loads(line) for line in self.calls.read_text().splitlines()]
                expected = steps[:steps.index(fail)+1] if fail else steps
                self.assertEqual([c[1] for c in calls], ['shake-'+s for s in expected])
                for cap, _, inputs, execute in calls:
                    if cap != 'motion.execute':
                        self.assertEqual(inputs['arm'], 'right')
                    self.assertEqual(execute, cap in ('gripper.command', 'motion.execute'))
                if not fail:
                    self.assertEqual(calls[6][2]['delta_m'], [0.,0.,.007])

    def test_shake_records_fully_closed_regrasp_and_continues(self):
        self.script = self.root / 'state/03_shake_cup.sh'
        result = self.invoke(['--execute', 'empty', 'left'])
        self.assertEqual(result.returncode, 0, result.stderr)
        reply = json.loads(result.stdout)
        self.assertEqual(reply['gripper_open_status'], 'open_command_completed')
        self.assertEqual(reply['regrasp_close_status'], 'closed_reached')
        last = json.loads(self.calls.read_text().splitlines()[-1])
        self.assertEqual(last[1], 'empty-shake')

    def test_grasp_closes_without_grip_check(self):
        self.script = self.root / 'state/01_grasp_cup.sh'
        for outcome in ('', 'partial'):
            with self.subTest(outcome=outcome):
                self.calls.unlink(missing_ok=True)
                result = self.invoke(['--execute', 'turn1', 'right'], CLOSE_OUTCOME=outcome)
                self.assertEqual(result.returncode, 0, result.stderr)
                reply = json.loads(result.stdout)
                self.assertEqual(reply['grasp_check'], 'not_performed')
                calls = [json.loads(line) for line in self.calls.read_text().splitlines()]
                self.assertEqual([item[1] for item in calls],
                                 ['turn1-die', 'turn1-locate', 'turn1-open', 'turn1-plan', 'turn1-approach', 'turn1-close'])
                self.assertEqual([c[2]['object'] for c in calls[:2]], ['white_die', 'dice_cup'])
                self.assertEqual(reply['white_die'], dict(frame='right_neutral', position_m=[-.4,.1,.01],
                                                          observation_id='o-die', calibration_id='a'*64))
                self.assertEqual(calls[3][2]['grasp_policy'], 'radial_insert')
                self.assertEqual(calls[3][2]['position_m'], [-.2, 0, 0])
                self.assertEqual(calls[3][2]['opening_direction'], [0, 1, 0])
                self.assertEqual(calls[3][2]['frame'], 'right_neutral')
                self.assertEqual(calls[4][2], {'plan_id': 'p-cup'})
                self.assertEqual(calls[-1][2], {'arm': 'right', 'command': 'close'})
                self.assertEqual([c[3] for c in calls], [False, False, True, False, True, True])

    def test_grasp_propagates_unknown_error_and_stops_on_earlier_failures(self):
        self.script = self.root / 'state/01_grasp_cup.sh'
        for env, count in [({'CLOSE_OUTCOME': 'timeout'}, 6), ({'FAIL_LIFT': '1'}, 5), ({'NO_GEOMETRY': '1'}, 1),
                           ({'FAIL_STEP': 'turn1-die'}, 1), ({'FAIL_STEP': 'turn1-locate'}, 2),
                           ({'DIE_CALIBRATION': 'b'*64}, 2)]:
            with self.subTest(env=env):
                self.calls.unlink(missing_ok=True)
                result = self.invoke(['--execute', 'turn1', 'left'], **env)
                self.assertNotEqual(result.returncode, 0)
                self.assertEqual(len(self.calls.read_text().splitlines()), count)

    def test_no_argument_grasp_in_terminal(self):
        import pty
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        os.write(master, b"left\n")
        result = subprocess.run([self.root / 'state/01_grasp_cup.sh'], stdin=slave,
                                capture_output=True, text=True, timeout=10,
                                env=dict(os.environ, CALLS=str(self.calls)))
        self.assertEqual(result.returncode, 0, result.stderr)
        reply = json.loads(result.stdout)
        self.assertEqual(reply['arm'], 'left')
        self.assertNotIn('session_id', reply)
        self.assertIn(reply['operation_id'], result.stderr)

    def test_release_then_project_home(self):
        self.script = self.root / 'state/00_release_and_home.sh'
        result = self.invoke(['--execute', 'reset1', 'right'])
        self.assertEqual(result.returncode, 0, result.stderr)
        reply = json.loads(result.stdout)
        self.assertEqual(reply['opened_gripper'], 'right')
        self.assertTrue(reply['home']['motion_complete'])
        calls = [json.loads(line) for line in self.calls.read_text().splitlines()]
        self.assertEqual(calls, [
            ['gripper.command', 'reset1-release', {'arm': 'right', 'command': 'open'}, True],
            ['motion.plan_home', 'reset1-home-plan', {'load': 'empty'}, False],
            ['motion.execute', 'reset1-home-execute', {'plan_id': 'p-home'}, True],
        ])

    def test_reset_stops_at_the_first_incomplete_step(self):
        self.script = self.root / 'state/00_release_and_home.sh'
        for env, count in [
            ({'OPEN_FEEDBACK': 'opening'}, 1),
            ({'FAIL_REQUEST': 'gripper.command'}, 1),
            ({'FAIL_REQUEST': 'motion.plan_home'}, 2),
            ({'FAIL_LIFT': '1'}, 3),
        ]:
            with self.subTest(env=env):
                self.calls.unlink(missing_ok=True)
                result = self.invoke(['--execute', 'reset1', 'left'], **env)
                self.assertNotEqual(result.returncode, 0)
                self.assertEqual(len(self.calls.read_text().splitlines()), count)

    def test_reset_without_execution_arguments_never_opens_gripper(self):
        self.script = self.root / 'state/00_release_and_home.sh'
        for args in (['session', 'reset1', 'left'], ['--execute', 'new', 'x' * 70, 'right']):
            self.assertNotEqual(self.invoke(args).returncode, 0)
        self.assertFalse(self.calls.exists())
