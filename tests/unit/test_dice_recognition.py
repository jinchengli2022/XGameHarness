import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from bright2.adapters.dice_recognition import request_dice
from bright2.agent import client
from bright2.contracts import CapabilityError


class DiceRecognitionTests(unittest.TestCase):
    def test_multipart_ssh_preserves_uncertain_values(self):
        image = b"\xff\xd8capture"
        output = {"dice": [{"value": 4}, {"value": None}]}
        completed = subprocess.CompletedProcess([], 0, json.dumps(output).encode())
        with patch("bright2.adapters.dice_recognition.run", return_value=completed) as run:
            self.assertEqual(request_dice(image, include_annotated=True), output)
        self.assertEqual(run.call_args.kwargs["input"], image)
        self.assertEqual(run.call_args.args[0][-2], "team-server")
        self.assertIn("file=@-", run.call_args.args[0][-1])
        self.assertIn("include_annotated=true", run.call_args.args[0][-1])

    def test_invalid_response_is_a_structured_failure(self):
        completed = subprocess.CompletedProcess([], 0, b'{"dice":[{"value":7}]}')
        with patch("bright2.adapters.dice_recognition.run", return_value=completed):
            with self.assertRaises(CapabilityError) as error:
                request_dice(b"\xff\xd8capture")
        self.assertEqual(error.exception.code, "DICE_RESPONSE_INVALID")

    def test_same_session_observation_and_replay(self):
        session_id = "s-" + "1" * 24
        observation_id = "o-" + "2" * 32
        image = b"\xff\xd8capture"
        request = {"capability": "perception.recognize_dice", "request_id": "read-die",
                   "input": {"observation_id": observation_id}, "execute": False}
        missing_remote = CapabilityError("HOST_COMMAND_FAILED", "no existing request")
        with tempfile.TemporaryDirectory() as temp, patch.object(client, "ROOT", Path(temp)):
            local = client.session_path(session_id)
            directory = local / "artifacts" / "observations" / observation_id
            directory.mkdir(parents=True)
            (directory / "head.jpg").write_bytes(image)
            (directory / "observation.json").write_text(
                json.dumps({"observation_id": observation_id, "timestamp_s": 42.0}))
            with patch.object(client, "descriptor", return_value={"session_id": session_id}), \
                 patch.object(client, "remote_json", side_effect=missing_remote), \
                 patch("bright2.adapters.dice_recognition.request_dice",
                       return_value={"dice": [{"value": 1}]}) as recognize:
                answer = client.recognize_dice(session_id, request)
                self.assertEqual(answer["status"], "observed")
                self.assertFalse(answer["executed"])
                self.assertEqual(answer["data"]["timestamp_s"], 42.0)
                self.assertEqual(client.query({"session_id": session_id}, "read-die"), answer)
                replay = client.recognize_dice(session_id, request)
                self.assertTrue(replay["replayed_observation"])
                recognize.assert_called_once_with(image, include_annotated=False)
