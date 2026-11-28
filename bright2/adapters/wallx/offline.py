"""Offline simulator: no vendor imports, ROS, robot commands or cloud sockets."""
import argparse
import json
from pathlib import Path
import socket
import tempfile
import threading
import time
from types import SimpleNamespace

import numpy as np

from bright2.adapters.wallx.config import ManualOptions
from bright2.adapters.wallx.protocol import Channel
from bright2.adapters.wallx.protocol import GateClosed
from bright2.adapters.wallx.protocol import connect_gate
from bright2.adapters.wallx.runtime import ManualSyncMixin
from bright2.adapters.wallx.terminal import interact


def synthetic_chunk():
    left = np.zeros((33, 7))
    left[:, 0] = np.arange(33) * 0.001
    left[:, 6] = 0.5
    right = left.copy()
    right[:, 1] = 0.1
    return {"follow1_pos": left, "follow2_pos": right,
            "action_pred": np.concatenate((left, right), axis=1)}


class OfflineClient(ManualSyncMixin):
    """Test double whose only I/O is the local manual-control socket."""
    def __init__(self, path):
        self._bright2_options = ManualOptions(str(path))
        self.action_terminator = self.remote_control = self._destroyed = False
        self._control_epoch = 0
        self._control_loop_active = threading.Event()
        self._latency_control_period = SimpleNamespace(reset=lambda: None)
        self.max_retries = 3
        self.client = SimpleNamespace(connection_epoch=1, _public_history_reset_done_epoch=None)
        self.instruction = ""
        self.events = []
        self.full_outputs = []
        self.executed = []
        self.failure = None

    def set_instruction(self, instruction, *, source):
        self.instruction = instruction
        self.events.append({"event": "instruction", "instruction": instruction})
        return True

    def _maybe_apply_interpolate_multiplier(self):
        pass

    def _collect_sensor_data_checked(self):
        self.events.append({"event": "collect", "instruction": self.instruction})
        return {"instruction": self.instruction, "sample_id": len(self.events)}

    def _instruction_text_from_inputs(self, inputs):
        return inputs["instruction"]

    def _publish_model_io_input(self, inputs, request_id):
        pass

    def _publish_model_io_output(self, outputs, request_id):
        self.full_outputs.append(outputs)

    def _inference_with_retry(self, inputs):
        self.events.append({"event": "mock_api", **inputs, "max_attempts": self.max_retries})
        return synthetic_chunk()

    def _execute_actions_checked(self, outputs, *, expected_control_epoch):
        if self._bright2_cancelled() or expected_control_epoch != self._control_epoch:
            return False
        self.executed.append(outputs)
        self.events.append({"event": "mock_execute", "rows_including_anchor": len(outputs["action_pred"]),
                            "model_steps": len(outputs["action_pred"]) - 1,
                            "last_left_x": float(outputs["follow1_pos"][-1, 0])})
        return True

    def pause_for_remote_control(self):
        self.remote_control = True
        self._control_epoch += 1
        self.events.append({"event": "mock_stop"})

    def run(self):
        try:
            self.execute_model()
        except BaseException as exc:
            self.failure = exc


def main(argv=None):
    parser = argparse.ArgumentParser(description="BRIGHT2 离线演练：模拟 API 和执行器，不连接机器人")
    parser.add_argument("--script", type=Path, help="仅离线：按行读取指令，空行复用，文件结束退出")
    parser.add_argument("--trace", type=Path, help="保存模拟流程 JSON（无图像/密钥）")
    args = parser.parse_args(argv)
    try:
        import readline  # noqa: F401
    except ImportError:
        pass
    print("OFFLINE：全部观测、API 和执行器均为模拟；只使用本地 Unix socket。")
    with tempfile.TemporaryDirectory(prefix="bright2-offline-") as folder:
        path = Path(folder) / "control.sock"
        client = OfflineClient(path)
        worker = threading.Thread(target=client.run, daemon=True)
        worker.start()
        deadline = time.monotonic() + 5
        while not path.exists():
            if client.failure or time.monotonic() > deadline:
                raise RuntimeError("offline gate failed to open") from client.failure
            time.sleep(0.01)
        reader = input
        if args.script:
            lines = iter(args.script.read_text().splitlines())
            reader = lambda prompt: next(lines, "/quit")
        try:
            with connect_gate(path) as sock:
                result = interact(Channel(sock), read=reader)
        except (KeyboardInterrupt, GateClosed):
            result = 1
        finally:
            worker.join(3)
        if worker.is_alive():
            raise RuntimeError("offline worker did not stop")
        if args.trace:
            args.trace.write_text(json.dumps(client.events, ensure_ascii=False, indent=2) + "\n")
        if client.failure:
            raise RuntimeError("offline worker failed") from client.failure
        print(f"OFFLINE 完成：模拟 API {len(client.full_outputs)} 次，模拟执行 {len(client.executed)} 轮。")
        return result


if __name__ == "__main__":
    raise SystemExit(main())
