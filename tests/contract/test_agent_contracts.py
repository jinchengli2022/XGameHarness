import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import bright2.agent.cli as cli
from bright2.capabilities.registry import CATALOG
from bright2.capabilities.registry import validate_call
from bright2.contracts import CapabilityError
from bright2.contracts import loads
from bright2.contracts import request_envelope
from bright2.adapters.posebridge.validation import validate_result
from bright2.adapters.posebridge.client import request_pose
from bright2.adapters.posebridge.settings import DEFAULT_POSEBRIDGE
from tests.unit.test_posebridge import response


class AgentContractTests(unittest.TestCase):
    def invoke(self, *args):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = cli.main(list(args))
        self.assertEqual(len(out.getvalue().splitlines()), 1)
        return code, json.loads(out.getvalue())

    def test_discovery_and_placeholders_do_not_touch_robot_or_config(self):
        with patch('subprocess.run', side_effect=AssertionError('no processes')):
            code, result = self.invoke('list')
            self.assertEqual(code, 0)
            names = {c['name'] for c in result['data']['capabilities']}
            self.assertIn('motion.execute', names)
            self.assertIn('cup.cover_die', names)
            for name, capability in CATALOG.items():
                code, described = self.invoke('describe', name)
                self.assertEqual(code, 0)
                self.assertEqual(described['data'], capability)
            code, pending = self.invoke('call', 'dice.read_top_face', '--input', '{"observation_id":"test-frame"}')
            self.assertEqual(code, 4)
            self.assertEqual(pending['error']['code'], 'NOT_IMPLEMENTED')
            self.assertFalse(pending['executed'])

    def test_motion_requires_flag_id_and_session_before_host_is_called(self):
        with patch('subprocess.run', side_effect=AssertionError('no processes')):
            for args, expected in [
                (['call', 'gripper.command', '--input', '{"command":"close"}'], 'EXECUTE_REQUIRED'),
                (['call', 'gripper.command', '--input', '{"command":"close"}', '--execute'], 'REQUEST_ID_REQUIRED'),
                (['call', 'gripper.command', '--input', '{"command":"close"}', '--execute', '--request-id', 'close-1'], 'SESSION_REQUIRED'),
                (['call', 'robot.state', '--execute'], 'UNEXPECTED_EXECUTE'),
            ]:
                code, result = self.invoke(*args)
                self.assertEqual(code, 2)
                self.assertEqual(result['error']['code'], expected)

    def test_bad_types_unknown_fields_and_coordinate_frames_rejected(self):
        invalid = [('motion.plan_jog', {'key': 'r', 'step_mm': True}),
                   ('motion.plan_jog', {'key': 'r', 'step_mm': float('nan')}),
                   ('motion.plan_jog', {'key': 'r', 'joint': 7}),
                   ('motion.plan_target', {'position_m': [1, 2, 3], 'frame': 'head_camera', 'calibration_id': 'a'*64}),
                   ('motion.plan_target', {'position_m': [1, 2], 'frame': 'left_neutral', 'calibration_id': 'a'*64}),
                   ('robot.state', {'api_key': 'DO_NOT_ECHO'})]
        for name, args in invalid:
            with self.subTest(name=name), self.assertRaises(CapabilityError) as caught:
                validate_call(name, args)
            self.assertNotIn('DO_NOT_ECHO', str(caught.exception))
        with self.assertRaises(ValueError):
            loads('{"x": NaN}')

    def test_wire_envelope_does_not_allow_paths_as_ids(self):
        request = {'request_id': '../escape', 'capability': 'robot.state', 'input': {}, 'execute': False}
        with self.assertRaises(CapabilityError): request_envelope(request)
        request['request_id'] = 'okay'; request['execute'] = 1
        with self.assertRaises(CapabilityError): request_envelope(request)

    def test_native_experiments_are_not_silently_launched(self):
        with patch('subprocess.run', side_effect=AssertionError('no processes')):
            code, result = self.invoke('call', 'legacy.two_joint_shake')
        self.assertEqual(code, 2)
        self.assertEqual(result['error']['code'], 'LEGACY_ENTRYPOINT')

    def test_white_die_reuses_external_object_selector_without_changing_legacy_cup(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ('scripts/request_pose.py', 'src/pos3r/onetime_client.py', 'src/pos3r/robot_rgb_sender.py'):
                p = root / name; p.parent.mkdir(parents=True, exist_ok=True); p.write_text('# test')
            settings = dict(DEFAULT_POSEBRIDGE, client_root=str(root))
            reply = type('Reply', (), {'returncode': 0, 'stdout': json.dumps(response()).encode(), 'stderr': b''})()
            with patch('bright2.adapters.posebridge.client.subprocess.run', return_value=reply) as run:
                request_pose(settings, root, obj='white_die')
                self.assertEqual(run.call_args.args[0][-2:], ['--obj', 'white_die'])
                request_pose(settings, root)
                self.assertNotIn('--obj', run.call_args.args[0])
        white = dict(response(), object='白色大骰子')
        self.assertIsNotNone(validate_result(white, DEFAULT_POSEBRIDGE, expected_object='白色大骰子'))
        with self.assertRaises(ValueError): validate_result(white, DEFAULT_POSEBRIDGE)

    def test_stdout_stays_json_when_backend_prints(self):
        def noisy(*args, **kwargs):
            print('legacy diagnostic')
            return {'status': 'observed', 'data': {}}
        with patch('bright2.agent.client.call_session', side_effect=noisy):
            code, result = self.invoke('call', 'robot.state', '--session', 's-'+'a'*24)
        self.assertEqual(code, 0)
        self.assertEqual(result['status'], 'observed')


if __name__ == '__main__': unittest.main()

class Case1CliTests(unittest.TestCase):
    invoke = AgentContractTests.invoke
    def test_case1_template_has_no_executable_example_geometry(self):
        code, result = self.invoke('case1', 'template')
        self.assertEqual(code, 0)
        config = result['data']['config']
        self.assertNotIn('boundary_points_m', config)
        self.assertNotIn('survey_id', config)
        self.assertTrue(all(v is None for v in config['profile'].values()))

    def test_case1_execute_requires_flag_and_explicit_request_id(self):
        with patch('bright2.agent.client.call_session') as host:
            code, result = self.invoke('case1', 'execute', '--session', 's-'+'a'*24, '--plan', 'p-one', '--request-id','move')
            self.assertEqual(code, 2); host.assert_not_called()
            code, result = self.invoke('case1', 'execute', '--session', 's-'+'a'*24, '--plan','p-one','--execute')
            self.assertEqual(code, 2); host.assert_not_called()

    def test_case1_grasp_confirmation_calls_verify_without_motion(self):
        with patch('bright2.agent.client.call_session', return_value={'status':'observed','data':{}}) as host:
            code, result = self.invoke('case1','confirm','--session','s-'+'a'*24,'--task','case1-one',
                '--step','close','--check','cup_secure','--operator','human','--passed')
            self.assertEqual(code, 0)
            req = host.call_args.args[1]
            self.assertEqual(req['capability'], 'grasp.verify'); self.assertFalse(req['execute'])
            self.assertTrue(req['input']['passed'])

    def test_case1_setup_stops_on_failed_identity_without_table_or_motion(self):
        from tests.unit.test_case1_geometry import profile
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'case1.json'
            path.write_text(json.dumps({'calibration_id':'a'*64,'profile':profile()}))
            with patch('bright2.agent.client.call_session', return_value={'status':'rejected','data':{}}) as host, \
                 patch('bright2.agent.client.locate_object') as locate:
                code, _ = self.invoke('case1','setup','--session','s-'+'a'*24,'--input-file',str(path),
                    '--operator','human','--scene-confirmed','--hands-empty','--white-confirmed',
                    '--horizontal-support-confirmed','--cup-observation','cup','--die-observation','die')
                self.assertEqual(code, 2); self.assertEqual(host.call_count, 1); locate.assert_not_called()
                self.assertEqual(host.call_args.args[1]['capability'], 'dice.select_white')
