from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import bright2.agent.client as host
from bright2.contracts import CapabilityError
from bright2.contracts import result
from tests.contract.test_agent_session import request


class HostTests(unittest.TestCase):
    def test_transport_timeout_is_unknown_without_resubmitting(self):
        req = request('robot.state')
        with patch.object(host, 'descriptor', return_value={}), \
             patch.object(host, 'exchange', side_effect=subprocess.TimeoutExpired('rpc', 12)) as exchange, \
             patch.object(host, 'collect_artifacts', side_effect=lambda meta, response: response):
            answer = host.call_session('unused', req)
        self.assertEqual(answer['status'], 'unknown')
        self.assertIsNone(answer['executed'])
        self.assertEqual(answer['request_id'], req['request_id'])
        exchange.assert_called_once()

    def test_source_change_rejects_before_rpc(self):
        req = request('motion.execute', {'plan_id': 'p-test'}, execute=True)
        with patch.object(host, 'descriptor', return_value={'source_id': 'old'}), \
             patch.object(host, 'source_id', return_value='new'), patch.object(host, 'exchange') as exchange:
            with self.assertRaisesRegex(CapabilityError, 'changed'):
                host.call_session('unused', req)
        exchange.assert_not_called()

    def test_unavailable_session_with_running_journal_does_not_claim_completion(self):
        req = request('motion.execute', {'plan_id': 'p-test'}, execute=True)
        with patch.object(host, 'exchange', side_effect=OSError()), \
             patch.object(host, 'remote_json', return_value={'result': result(req, 'running')}):
            answer = host.query({}, 'request-1')
        self.assertEqual(answer['status'], 'unknown')
        self.assertEqual(answer['error']['code'], 'SESSION_UNAVAILABLE')

    def test_observation_replay_is_not_new_inference_and_changed_input_conflicts(self):
        req = request('perception.locate_object', {'object': 'dice_cup'})
        with tempfile.TemporaryDirectory() as directory, \
             patch.object(host, 'session_path', return_value=Path(directory)), \
             patch.object(host, 'descriptor', return_value={}), \
             patch.object(host, '_locate_object', return_value=result(req, 'observed')) as infer:
            host.locate_object('unused', req)
            repeated = host.locate_object('unused', req)
            self.assertTrue(repeated['replayed_observation'])
            self.assertEqual(infer.call_count, 1)
            changed = dict(req, input={'object': 'white_die'})
            with self.assertRaisesRegex(CapabilityError, 'different arguments'):
                host.locate_object('unused', changed)

    def test_interrupted_observation_is_not_reissued_with_same_id(self):
        req = request('perception.locate_object', {'object': 'dice_cup'})
        with tempfile.TemporaryDirectory() as directory, \
             patch.object(host, 'session_path', return_value=Path(directory)), \
             patch.object(host, 'descriptor', return_value={}), \
             patch.object(host, '_locate_object', side_effect=TimeoutError()) as infer, \
             patch.object(host, 'query', return_value={'capability': 'request.status', 'status': 'rejected'}):
            with self.assertRaises(TimeoutError):
                host.locate_object('unused', req)
            answer = host.locate_object('unused', req)
            self.assertEqual(answer['status'], 'unknown')
            self.assertEqual(answer['error']['code'], 'OBSERVATION_INTERRUPTED')
            self.assertEqual(infer.call_count, 1)


if __name__ == '__main__': unittest.main()
