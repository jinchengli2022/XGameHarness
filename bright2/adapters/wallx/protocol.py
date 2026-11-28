"""Local, single-operator socket gate. No ROS or cloud dependencies."""
import json
import errno
import os
from pathlib import Path
import select
import socket
import stat
import time
import uuid

from bright2.adapters.wallx.trajectory import TrajectoryError

MAX_MESSAGE = 8192


class GateClosed(Exception):
    """The operator disconnected or the robot session was stopped."""


def connect_gate(path, *, timeout=3.0, cancelled=lambda: False):
    """Socket bind creates a path before listen; wait for the listener, not just the file."""
    deadline = time.monotonic() + timeout
    while not cancelled():
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            sock.connect(str(path))
            return sock
        except OSError as exc:
            sock.close()
            if exc.errno not in (errno.ENOENT, errno.ECONNREFUSED) or time.monotonic() >= deadline:
                raise
            time.sleep(.01)
    raise GateClosed("session stopped while connecting to manual gate")


class Channel:
    def __init__(self, sock):
        self.sock = sock
        self.buffer = bytearray()
        self.sock.settimeout(0.1)

    def send(self, message):
        try:
            self.sock.sendall(json.dumps(message, ensure_ascii=False).encode() + b"\n")
        except OSError as exc:
            raise GateClosed("operator channel closed") from exc

    def receive(self, cancelled=lambda: False):
        while not cancelled():
            if b"\n" in self.buffer:
                raw, _, remaining = self.buffer.partition(b"\n")
                self.buffer = bytearray(remaining)
                try:
                    result = json.loads(raw)
                except (ValueError, UnicodeDecodeError) as exc:
                    raise GateClosed("invalid local command") from exc
                if not isinstance(result, dict):
                    raise GateClosed("local command must be an object")
                return result
            try:
                block = self.sock.recv(1024)
            except socket.timeout:
                continue
            except OSError as exc:
                raise GateClosed("operator channel closed") from exc
            if not block:
                raise GateClosed("operator disconnected")
            self.buffer.extend(block)
            if len(self.buffer) > MAX_MESSAGE:
                raise GateClosed("local command too large")
        raise GateClosed("robot session stopped")

    def ensure_quiet(self):
        # No commands may be queued while inference/execution is in progress.
        # Tokens also reject already-buffered duplicate commands next round.
        if self.buffer or select.select([self.sock], [], [], 0)[0]:
            raise GateClosed("operator disconnected or queued an out-of-turn command")


class ManualGate:
    def __init__(self, path, cancelled=lambda: False, *, execute_steps=8, prediction_steps=32):
        self.path = Path(path)
        self.cancelled = cancelled
        self.execute_steps = execute_steps
        self.prediction_steps = prediction_steps
        self.listener = None
        self.peer = None
        self.channel = None
        self.last_instruction = ""
        self.reset_pending = False
        self._bound = False
        self._quit_requested = False

    def __enter__(self):
        parent = self.path.parent
        parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        info = parent.stat()
        if info.st_uid != os.geteuid() or stat.S_IMODE(info.st_mode) & 0o077:
            raise ValueError("socket parent must be owned by this user and have mode 0700")
        # Never unlink a pre-existing socket: another session may own it.
        self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            self.listener.bind(str(self.path))
            self._bound = True
            os.chmod(self.path, 0o600)
            self.listener.listen(1)
            self.listener.settimeout(0.1)
        except BaseException:
            self.__exit__(None, None, None)
            raise
        return self

    def _accept(self):
        while not self.cancelled():
            try:
                self.peer, _ = self.listener.accept()
                self.channel = Channel(self.peer)
                return
            except socket.timeout:
                pass
        raise GateClosed("robot session stopped")

    def next_step(self):
        if self.channel is None:
            self._accept()
        while True:
            token = uuid.uuid4().hex
            self.channel.send({"event": "ready", "token": token,
                               "last_instruction": self.last_instruction,
                               "reset_pending": self.reset_pending, "execute_steps": self.execute_steps})
            command = self.channel.receive(self.cancelled)
            if command.get("token") != token:
                raise GateClosed("stale/duplicate step token")
            operation = command.get("command")
            if operation == "quit":
                self._quit_requested = True
                return None
            if operation == "new":
                self.last_instruction = ""
                self.reset_pending = True
                continue
            if operation != "step" or not isinstance(command.get("instruction"), str):
                raise GateClosed("invalid step command")
            instruction = command["instruction"].strip() or self.last_instruction
            if not instruction:
                self.channel.send({"event": "invalid", "message": "首次或新一局必须输入 instruction"})
                continue
            self.channel.ensure_quiet()
            self.last_instruction = instruction
            self.channel.send({"event": "accepted", "instruction": instruction})
            return instruction, self.reset_pending

    def check_operator(self):
        if self.cancelled():
            raise GateClosed("robot session stopped")
        self.channel.ensure_quiet()

    def complete(self, *, reset_applied):
        if reset_applied:
            self.reset_pending = False
        self.channel.send({"event": "done", "executed_model_steps": self.execute_steps,
                           "discarded_model_steps": self.prediction_steps - self.execute_steps})

    def fail(self, message):
        if self.channel:
            try:
                self.channel.send({"event": "error", "message": message})
            except GateClosed:
                pass

    def __exit__(self, exc_type, exc, traceback):
        if exc_type is not None and not issubclass(exc_type, GateClosed):
            detail = str(exc) if isinstance(exc, TrajectoryError) else exc_type.__name__
            self.fail(f"本轮失败：{detail}；客户端将停止，不会自动重试。请查看客户端日志。")
        elif self._quit_requested and self.channel:
            try:
                self.channel.send({"event": "closed"})
            except GateClosed:
                pass
        if self.peer:
            self.peer.close()
        if self.listener:
            self.listener.close()
        if self._bound:
            self.path.unlink(missing_ok=True)
            self._bound = False
