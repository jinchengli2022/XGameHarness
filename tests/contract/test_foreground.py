from contextlib import redirect_stderr
import io
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

from bright2.execution.foreground import run_stage


class ForegroundTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.backend = Mock(work=Path(temp.name), enabled=False, observation_pending=False, selected_arm="left")
        self.backend.read.return_value = {"mode": "idle"}
        self.factory = Mock(return_value=self.backend)
        self.cancelled = threading.Event()
        self.host = Mock(return_value=None)
        self.job = {"operation": "read", "arm": None, "execute": False, "task": "call", "inputs": {
            "request_id": "read", "capability": "robot.state", "input": {}, "execute": False}}

    def run_job(self):
        return run_stage(self.backend.work, self.job, self.cancelled, self.host, self.factory)

    def test_legacy_partial_close_record_proves_command_completion_only(self):
        import json
        from bright2.agent.foreground import held_close_position
        stages = self.backend.work
        record = dict(operation_id='grasp-test', arm='right')
        path = stages/'grasp-test/requests/grasp-test-close.json'
        path.parent.mkdir(parents=True)
        reply = dict(request_id='grasp-test-close', capability='gripper.command', status='unknown',
                     checks={'gripper_command':'completed'}, executed=True, error=None,
                     data={'arm':'right','gripper_status':'close_not_fully_reached','feedback':{'position_rad': .568}})
        path.write_text(json.dumps(reply))
        self.assertEqual(held_close_position(stages, record, 'right'), .568)
        self.assertIsNone(held_close_position(stages, record, 'left'))
        reply['error'] = {'code':'TRANSPORT_UNKNOWN'}
        path.write_text(json.dumps(reply))
        self.assertIsNone(held_close_position(stages, record, 'right'))

    def test_table_belongs_to_one_close_arm_and_calibration(self):
        from bright2.agent.foreground import host_io
        from bright2.contracts import CapabilityError, loads, atomic_json
        directory = self.backend.work/'cover-a'
        def event(name, directory=directory, **data):
            return host_io(dict(event=name, **data),directory,None,None)
        hold = directory.parent/'held-arm.json'
        event('hold', arm='left', request_id='close-new', grasp_origin_offset_m=.005)
        self.assertEqual(event('held_grasp_origin', arm='left'), .005)
        atomic_json(hold,dict(arm='left',operation_id='grasp-a'))
        self.assertIsNone(event('held_grasp_origin', arm='left'))
        def begin(calibration='cal-a'):
            return event('begin_cover', arm='left', calibration_id=calibration)
        die = dict(frame='left_neutral', observation_id='o-die', calibration_id='cal-a', position_m=[.1,.2,.3])
        with self.assertRaisesRegex(CapabilityError, '缺少'):
            begin()
        with self.assertRaisesRegex(CapabilityError, '闭爪记录已变化'):
            event('save_grasp_die', arm='left', white_die=die)
        event('save_grasp_die', directory=self.backend.work/'grasp-a', arm='left', white_die=die)
        with self.assertRaisesRegex(CapabilityError, '标定'):
            begin('cal-b')
        grasp = begin()['grasp']
        self.assertEqual(begin()['white_die'], dict(die, grasp=grasp))
        table = dict(plane=[0.,0.,.75], die_base_m=[.64,.02,.76], calibration_id='cal-a')
        event('save_cover_table', arm='left', grasp=grasp, table=table)
        def read_table():
            return event('get_cover_table', arm='left', calibration_id='cal-a')
        self.assertEqual(read_table()['plane'],table['plane'])
        self.assertEqual(read_table()['cover_operation'],'cover-a')
        self.assertIsNone(event('get_cover_table',arm='left',calibration_id='cal-b'))
        with self.assertRaises(CapabilityError):
            event('get_cover_table',arm='right',calibration_id='cal-a')
        record = loads(hold.read_bytes())
        record['request_id'] = 'new-close'
        atomic_json(hold, record)
        self.assertIsNone(read_table())
        with self.assertRaises(CapabilityError):
            event('save_cover_table', arm='left', grasp=grasp, table=table)
        with self.assertRaisesRegex(CapabilityError, '缺少'):
            begin()
        record['request_id'] = grasp['request_id']
        atomic_json(hold, record)
        self.assertEqual(begin()['grasp'], grasp)
        self.assertIsNone(read_table())
        event('save_cover_table', arm='left', grasp=grasp, table=table)
        event('forget_cover_table',arm='left')
        self.assertIsNone(read_table())
        with self.assertRaisesRegex(CapabilityError, '缺少'):
            begin()
        event('release')
        self.assertFalse(hold.exists())

    def test_only_completed_cover_after_idle_publishes_table(self):
        from bright2.contracts import CapabilityError
        self.job.update(task='cover_dice',arm='left',execute=True,inputs={})
        def host(kind, **data):
            if kind == 'held_arm':
                return 'left'
            if kind == 'begin_cover':
                return {'grasp': {'operation_id':'grasp-a'}, 'white_die': {'observation_id':'o-stage1'}}
            if kind == 'save_cover_table':
                self.backend.stop.assert_called()
                self.assertEqual(data['grasp']['operation_id'],'grasp-a')
        self.host.side_effect = host
        with patch('atomic.cover_dice.__main__.cover') as cover:
            cover.side_effect = CapabilityError('CHECK_FAILED','failed')
            self.assertEqual(self.run_job()['status'],'rejected')
            self.assertNotIn('save_cover_table',[c.args[0] for c in self.host.call_args_list])
            self.backend.stop.reset_mock()
            cover.side_effect = None
            cover.return_value = dict(status='completed', table={'calibration_id':'cal-a'})
            self.assertEqual(self.run_job()['status'],'completed')
            self.assertEqual(self.host.call_args.args[0], 'save_cover_table')
            self.assertEqual(cover.call_args.kwargs['white_die'], {'observation_id':'o-stage1'})
            self.host.reset_mock()
            self.backend.stop.side_effect = RuntimeError('idle failed')
            with self.assertRaisesRegex(RuntimeError,'idle failed'):
                self.run_job()
            self.assertNotIn('save_cover_table',[c.args[0] for c in self.host.call_args_list])

    def test_die_handoff_requires_completed_grasp_and_idle(self):
        from bright2.contracts import CapabilityError
        self.job.update(task='grasp_cup', arm='left', execute=True, inputs={})
        with patch('atomic.grasp_cup.__main__.grasp') as grasp:
            grasp.side_effect = CapabilityError('CHECK_FAILED', '定位失败')
            self.assertEqual(self.run_job()['status'], 'rejected')
            self.host.assert_called_once_with('held_arm')

            grasp.side_effect = None
            grasp.return_value = dict(status='completed', white_die={'observation_id': 'o-die'})
            self.backend.enabled = True
            self.backend.stop.return_value = {'idle_confirmed': False}
            self.host.reset_mock()
            with self.assertRaisesRegex(RuntimeError, '空闲'):
                self.run_job()
            self.host.assert_called_once_with('held_arm')

            self.backend.stop.return_value = {'idle_confirmed': True}
            def host(kind, **data):
                if kind == 'save_grasp_die':
                    self.backend.robot.close.assert_called()
                    raise CapabilityError('GRASP_CHANGED', '抓取记录已变化')
            self.host.side_effect = host
            result = self.run_job()
            self.assertEqual(result['error']['code'], 'DIE_HANDOFF_FAILED')
            self.assertTrue(result['executed'])
            self.assertTrue(result['data']['close_command_completed'])

    def test_read_logs_and_result_from_same_process(self):
        stream = io.StringIO()
        with redirect_stderr(stream):
            reply = self.run_job()
        self.assertEqual(reply["status"], "observed")
        self.assertIn("开始 robot.state", stream.getvalue())
        self.assertIn("observed", stream.getvalue())
        self.factory.assert_called_once_with(self.backend.work, self.cancelled, verify_commands=False, require_idle=False)
        self.host.assert_called_once_with("held_arm")
        self.backend.stop.assert_called_once()
        self.backend.robot.close.assert_called_once()
        self.assertTrue((self.backend.work / "requests/read.json").is_file())

    def test_read_only_cannot_move(self):
        self.job["inputs"].update(capability="gripper.command", input={"arm": "left", "command": "open"}, execute=True)
        self.assertEqual(self.run_job()["error"]["code"], "READ_ONLY_SESSION")
        self.backend.gripper_command.assert_not_called()

    def test_held_arm_restored_and_interruption_closes_ros(self):
        self.host.return_value = "right"
        self.backend.read.side_effect = KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            self.run_job()
        self.backend.select_arm.assert_called_once_with("right")
        self.assertTrue(self.backend.load_may_be_held)
        self.backend.stop.assert_called_once()
        self.backend.robot.close.assert_called_once()
        self.backend.close.assert_not_called()

    def test_grasp_uses_host_only_for_vision_and_held_arm_records(self):
        self.job.update(task="grasp_cup", arm="left", execute=True, settings={}, inputs={})
        backend = self.backend
        backend.work.mkdir(exist_ok=True)
        def read(name, args):
            if name == "_perception.begin":
                return {"observation_token": "o-123"}
            return {"calibration_id": "a"*64, "cup_origin_offset_from_base_m": .005, "observation_id": "o-123",
                    "object_frames": {"left_neutral": {"xyz_m": [.4, .1, .01],
                        "matrix": [[1,0,0,.2], [0,1,0,0], [0,0,1,0], [0,0,0,1]]}}}
        backend.read.side_effect = read
        backend.plan.return_value = {"summary": {}, "arm": "left"}
        backend.execute.return_value = {"motion_complete": True}
        backend.gripper_command.side_effect = [
            {"arm": "left", "gripper_status": "open_reached"},
            {"arm": "left", "gripper_status": "closed_reached"}]
        from bright2.agent.foreground import host_io
        def real_handoff(kind, **data):
            if kind == 'pose':
                return {}
            return host_io(dict(event=kind, **data), backend.work/self.job['operation'], None, None)
        self.host.side_effect = real_handoff
        self.assertEqual(self.run_job()["completion"], "close_command_completed")
        self.assertEqual([call.args[0] for call in self.host.call_args_list],
                         ["held_arm", "pose", "pose", "release", "hold", "save_grasp_die"])
        self.assertEqual([c.kwargs["object"] for c in self.host.call_args_list if c.args[0] == "pose"],
                         ["white_die", "dice_cup"])
        self.assertEqual(self.host.call_args_list[-2].kwargs["grasp_origin_offset_m"], .005)
        self.assertEqual(self.host.call_args.kwargs['white_die']['position_m'], [.4, .1, .01])
        self.assertEqual(backend.gripper_command.call_count, 2)
        backend.execute.assert_called_once()

        self.job.update(task='cover_dice', operation='cover')
        backend.calibration_id = 'a'*64
        self.host.reset_mock()
        backend.plan.return_value = dict(arm='left', summary=dict(
            die_base_m=[.5,.1,.01], arc_rise_m=.06, rim_gap_m=.007, table_plane=[0.,0.,0.]))
        backend.execute.return_value = {'feedback': {}}
        covered = self.run_job()
        self.assertEqual(covered['observation_id'], 'o-123')
        self.assertEqual(backend.plan.call_args.args[1]['position_m'], [.4, .1, .01])
        self.assertNotIn('pose', [c.args[0] for c in self.host.call_args_list])
