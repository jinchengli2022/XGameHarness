import json
from pathlib import Path
import tempfile
import threading
import time
import unittest

from bright2.contracts import CapabilityError
from bright2.execution.dispatcher import Engine
from bright2.execution.session import SessionServer
from bright2.execution.rpc import rpc


def request(name, args=None, *, identifier='request-1', execute=False):
    return {'request_id': identifier, 'capability': name, 'input': args or {}, 'execute': execute}


class FakeBackend:
    def __init__(self):
        self.plans = 0; self.executions = 0; self.stops = 0; self.closes = 0
        self.closed_gripper = False; self.observation_pending = False
        self.changed = False; self.fail_execute = False; self.fail_stop = False
        self.tick_hook = None
    def plan(self, name, args):
        self.plans += 1
        return {'summary': {'motion': 'test-only'}, 'kind': name}
    def check_plan(self, plan):
        if self.changed: raise CapabilityError('START_CHANGED', 'start changed')
    def execute(self, plan):
        self.executions += 1
        if self.fail_execute: raise RuntimeError('feedback lost')
        return {'motion_complete': True, 'task_success': None}
    def check_gripper_command(self, args): pass
    def gripper_command(self, args):
        self.closed_gripper = args['command'] == 'close'
        return {'grasp_confirmed': False, 'result_status': 'unknown' if self.closed_gripper else 'succeeded'}
    def stop(self):
        self.stops += 1; self.observation_pending = False
        if self.fail_stop: raise RuntimeError('idle not confirmed')
        return {'idle_confirmed': True, 'gripper_controller_preserved': True, 'load_hold_confirmed': False}
    def close(self, *, object_supported=False):
        if self.closed_gripper and not object_supported:
            raise CapabilityError('OBJECT_SUPPORT_REQUIRED', 'support first')
        self.closes += 1
        return {'closed': True}
    def read(self, name, args):
        if name == '_perception.begin': self.observation_pending = True
        if name in ('_perception.finish', '_perception.abort'): self.observation_pending = False
        return {'grasp_confirmed': False}
    def tick(self, *, monitor):
        if self.tick_hook: self.tick_hook()
        time.sleep(.001)
    def cached_state(self): return {'simulation_only': True}


class EngineTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.backend = FakeBackend()
        self.engine = Engine(self.backend, allow_motion=True, clock=lambda: self.now)
    def plan(self):
        result = self.engine.dispatch(request('motion.plan_jog', {'arm': 'left', 'key': 'r'}))
        self.assertEqual(result['status'], 'planned')
        return result['data']['plan_id']
    def execute(self, token):
        return self.engine.dispatch(request('motion.execute', {'plan_id': token}, execute=True))

    def test_read_only_session_cannot_enable_or_execute(self):
        token = self.plan(); self.engine.allow_motion = False
        result = self.execute(token)
        self.assertEqual(result['error']['code'], 'READ_ONLY_SESSION')
        self.assertEqual(self.backend.executions, 0)
        self.assertEqual(self.backend.stops, 0)

    def test_plan_is_consumed_once_and_expires(self):
        token = self.plan()
        self.assertEqual(self.execute(token)['status'], 'succeeded')
        self.assertEqual(self.execute(token)['error']['code'], 'PLAN_INVALID')
        self.assertEqual(self.backend.executions, 1)
        token = self.plan(); self.now += 61
        self.assertEqual(self.execute(token)['error']['code'], 'PLAN_INVALID')
        self.assertEqual(self.backend.executions, 1)

    def test_new_plan_and_gripper_command_invalidate_old_plan(self):
        old = self.plan(); self.plan()
        self.assertEqual(self.execute(old)['error']['code'], 'PLAN_INVALID')
        old = self.plan()
        result = self.engine.dispatch(request('gripper.command', {'arm': 'left', 'command': 'close'}, execute=True))
        self.assertEqual(result['status'], 'unknown')
        self.assertFalse(result['data']['grasp_confirmed'])
        self.assertEqual(self.execute(old)['error']['code'], 'PLAN_INVALID')

    def test_start_change_rejected_before_effects(self):
        token = self.plan(); self.backend.changed = True
        result = self.execute(token)
        self.assertEqual(result['error']['code'], 'START_CHANGED')
        self.assertFalse(result['executed'])
        self.assertEqual(self.backend.executions, 0)

    def test_execution_failure_stops_and_latches_fault(self):
        token = self.plan(); self.backend.fail_execute = True
        result = self.execute(token)
        self.assertEqual(result['status'], 'failed')
        self.assertTrue(result['executed'])
        self.assertTrue(result['data']['stop']['idle_confirmed'])
        self.assertEqual(self.backend.stops, 1)
        self.assertEqual(self.engine.dispatch(request('motion.plan_jog', {'arm': 'left', 'key': 'r'}))['error']['code'], 'SESSION_FAULT')

    def test_failed_stop_never_reports_confirmed(self):
        self.backend.fail_stop = True
        stopped = self.engine.stop()
        self.assertFalse(stopped['idle_confirmed'])
        self.assertEqual(self.engine.fault['code'], 'STOP_UNCONFIRMED')

    def test_pending_perception_prevents_motion_without_tearing_down_hold(self):
        self.engine.dispatch(request('_perception.begin'))
        result = self.engine.dispatch(request('gripper.command', {'arm': 'left', 'command': 'open'}, execute=True))
        self.assertEqual(result['error']['code'], 'OBSERVATION_PENDING')
        self.assertEqual(self.backend.stops, 0)
        self.engine.dispatch(request('_perception.abort'))
        self.plan()

    def test_close_with_possible_load_requires_support_and_never_homes(self):
        self.engine.dispatch(request('gripper.command', {'arm': 'left', 'command': 'close'}, execute=True))
        result = self.engine.dispatch(request('session.close'))
        self.assertEqual(result['error']['code'], 'OBJECT_SUPPORT_REQUIRED')
        self.assertEqual(self.backend.closes, 0)
        result = self.engine.dispatch(request('session.close', {'object_supported': True}))
        self.assertEqual(result['status'], 'succeeded')
        self.assertTrue(self.engine.closed)
        self.assertEqual(self.backend.executions, 0)

    def test_placeholder_is_side_effect_free(self):
        result = self.engine.dispatch(request('cup.upright', {'observation_id': 'x'}, execute=True))
        self.assertEqual(result['status'], 'not_implemented')
        self.assertEqual(self.backend.executions, 0)
        self.assertEqual(self.backend.stops, 0)

    def test_close_feedback_failure_is_unknown_not_no_effects(self):
        def close(**kwargs):
            raise RuntimeError('controller deactivation reply lost')
        self.backend.close = close
        result = self.engine.dispatch(request('session.close'))
        self.assertEqual(result['status'], 'unknown')
        self.assertIsNone(result['executed'])
        self.assertEqual(result['error']['code'], 'CLOSE_UNCONFIRMED')
        self.assertFalse(self.engine.closed)
        self.assertIsNotNone(self.engine.fault)


class ServerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.backend = FakeBackend()
        self.cancel = threading.Event()
        self.server = SessionServer(Path(self.temp.name), Engine(self.backend, allow_motion=True), self.cancel)
    def tearDown(self): self.temp.cleanup()

    def test_duplicate_request_and_conflicting_id_never_execute_twice(self):
        plan = request('motion.plan_jog', {'arm': 'left', 'key': 'r'}, identifier='plan')
        self.assertEqual(self.server.submit(plan)['status'], 'running')
        self.server.cycle()
        result = self.server.submit(plan)
        token = result['data']['plan_id']
        move = request('motion.execute', {'plan_id': token}, identifier='move', execute=True)
        self.server.submit(move); self.server.cycle()
        self.assertEqual(self.server.submit(move)['status'], 'succeeded')
        self.assertEqual(self.backend.executions, 1)
        conflict = request('motion.execute', {'plan_id': 'another'}, identifier='move', execute=True)
        self.assertEqual(self.server.submit(conflict)['error']['code'], 'REQUEST_ID_CONFLICT')
        saved = json.loads((Path(self.temp.name) / 'requests/move.json').read_text())
        self.assertEqual(saved['result']['status'], 'succeeded')
        self.assertEqual((Path(self.temp.name) / 'requests/move.json').stat().st_mode & 0o777, 0o600)

    def test_busy_does_not_queue_next_command_and_stop_cancels_pending(self):
        first = request('motion.plan_jog', {'arm': 'left', 'key': 'r'}, identifier='first')
        second = request('motion.plan_jog', {'arm': 'left', 'key': 'r'}, identifier='second')
        self.server.submit(first)
        self.assertEqual(self.server.submit(second)['error']['code'], 'BUSY')
        self.assertIsNone(self.server.lookup('second'))
        stop = request('session.stop', identifier='stop')
        self.server.submit(stop)
        self.assertTrue(self.cancel.is_set())
        self.server.cycle()
        self.assertEqual(self.server.lookup('first')['result']['error']['code'], 'CANCELLED')
        self.assertEqual(self.server.lookup('stop')['result']['status'], 'succeeded')
        self.assertEqual(self.backend.plans, 0)

    def test_query_is_available_during_busy_request(self):
        self.server.submit(request('robot.state', identifier='state'))
        queried = self.server.submit(request('request.status', {'request_id': 'state'}, identifier='query'))
        self.assertEqual(queried['data']['request']['status'], 'running')
        status = self.server.submit(request('session.status', identifier='status'))
        self.assertEqual(status['data']['pending_request'], 'state')

    def test_stop_interrupts_active_motion_and_query_stays_available(self):
        entered = threading.Event()
        def execute(plan):
            self.backend.executions += 1
            entered.set()
            deadline = time.monotonic() + 2
            while not self.cancel.is_set() and time.monotonic() < deadline:
                time.sleep(.001)
            if self.cancel.is_set(): raise RuntimeError('cooperative stop')
            raise RuntimeError('test timed out before stop')
        self.backend.execute = execute
        self.server.submit(request('motion.plan_jog', {'arm': 'left', 'key': 'r'}, identifier='plan'))
        self.server.cycle()
        token = self.server.lookup('plan')['result']['data']['plan_id']
        self.server.submit(request('motion.execute', {'plan_id': token}, identifier='move', execute=True))
        worker = threading.Thread(target=self.server.cycle)
        worker.start()
        self.assertTrue(entered.wait(timeout=1))
        status = self.server.submit(request('session.status', identifier='status'))
        self.assertEqual(status['data']['active_request'], 'move')
        self.server.submit(request('session.stop', identifier='stop'))
        worker.join(timeout=3)
        self.assertFalse(worker.is_alive())
        self.server.cycle()
        motion = self.server.lookup('move')['result']
        self.assertTrue(motion['executed'])
        self.assertEqual(motion['status'], 'failed')
        self.assertTrue(self.server.lookup('stop')['result']['data']['idle_confirmed'])
        self.assertIsNotNone(self.server.engine.fault)
        self.assertEqual(self.backend.closes, 0)

    def test_real_unix_transport_and_close_flush_final_result(self):
        thread = threading.Thread(target=self.server.run)
        thread.start()
        path = Path(self.temp.name) / 'control.sock'
        deadline = time.monotonic() + 3
        while not path.exists() and time.monotonic() < deadline: time.sleep(.01)
        try:
            state = request('robot.state', identifier='state')
            reply = rpc(path, state)
            self.assertEqual(reply['status'], 'running')
            while time.monotonic() < deadline:
                reply = rpc(path, request('request.status', {'request_id': 'state'}, identifier='query'))
                if reply['data']['request']['status'] != 'running': break
                time.sleep(.01)
            self.assertEqual(reply['data']['request']['status'], 'observed')
            rpc(path, request('session.close', identifier='close'))
            thread.join(timeout=3)
            saved = json.loads((Path(self.temp.name) / 'requests/close.json').read_text())
            self.assertEqual(saved['result']['status'], 'succeeded')
            self.assertEqual(self.backend.closes, 1)
        finally:
            if not self.server.engine.closed:
                self.server.engine.closed = True
            thread.join(timeout=3)
        self.assertFalse(thread.is_alive())
        status = json.loads((Path(self.temp.name) / 'status.json').read_text())
        self.assertTrue(status['closed'])


if __name__ == '__main__': unittest.main()
