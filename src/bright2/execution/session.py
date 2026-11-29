"""Persistent controller owner. RPC thread never touches ROS; main thread does."""
from collections import deque
import json
import os
from pathlib import Path
import socketserver
import threading
import time

from bright2.contracts import CapabilityError
from bright2.contracts import atomic_json
from bright2.contracts import dumps
from bright2.contracts import failure
from bright2.contracts import fingerprint
from bright2.contracts import identifier
from bright2.contracts import request_envelope
from bright2.contracts import result
from bright2.execution.dispatcher import Engine
from bright2.execution.journal import RequestJournal
from bright2.execution.rpc import receive


class SessionServer:
    def __init__(self, work, engine, cancel):
        self.work, self.engine, self.cancel = Path(work), engine, cancel
        self.lock = threading.RLock()
        self.pending = deque()
        self.active = None
        self.stop_tickets = []
        self.journal = RequestJournal(work)
        self.records = self.journal.records
        self.cached = {}
        self.cached_at = None
        self.last_stop = None
        self.server = None

    def save_record(self, request_id, record):
        self.journal.save(request_id, record)

    def lookup(self, request_id):
        return self.journal.lookup(request_id)

    def status(self):
        with self.lock:
            return {"session_id": self.work.name.removeprefix("bright2-agent-"), "allow_motion": self.engine.allow_motion,
                    "closed": self.engine.closed, "fault": self.engine.fault,
                    "state_revision": self.engine.revision, "active_request": self.active,
                    "pending_request": self.pending[0]["request_id"] if self.pending else None,
                    "pending_requests": [request["request_id"] for request in self.pending],
                    "last_stop": self.last_stop, "cached_robot_state": self.cached,
                    "cache_age_s": None if self.cached_at is None else time.monotonic() - self.cached_at}

    def submit(self, request):
        request_envelope(request)
        name, args, request_id = request["capability"], request["input"], request["request_id"]
        with self.lock:
            if name in ("session.status", "request.status", "session.stop"):
                from bright2.capabilities.registry import validate_call
                validate_call(name, args, request["execute"])
            if name == "session.status":
                return result(request, data=self.status())
            if name == "request.status":
                record = self.lookup(args["request_id"])
                if record is None:
                    return failure(request, CapabilityError("REQUEST_NOT_FOUND", "No accepted request with this ID; do not infer execution"))
                return result(request, data={"request": record["result"]})
            digest = fingerprint(request)
            record = self.lookup(request_id)
            if record is not None:
                if record["fingerprint"] != digest:
                    return failure(request, CapabilityError("REQUEST_ID_CONFLICT", "Same ID was already used with different arguments"))
                return record["result"]
            if self.engine.closed:
                return failure(request, CapabilityError("SESSION_CLOSED", "Session is closed"))
            if name == "session.stop":
                answer = result(request, "running", data={"stop_requested": True}, executed=None)
                self.save_record(request_id, {"fingerprint": digest, "result": answer})
                self.stop_tickets.append(request)
                self.cancel.set()
                return answer
            answer = result(request, "running", executed=None)
            self.save_record(request_id, {"fingerprint": digest, "result": answer})
            self.pending.append(request)
            return answer

    def complete(self, request, answer):
        with self.lock:
            record = self.records[request["request_id"]]
            self.save_record(request["request_id"], dict(record, result=answer))

    def cycle(self):
        with self.lock:
            stops = self.stop_tickets
            self.stop_tickets = []
            request = None
            if stops:
                while self.pending:
                    queued = self.pending.popleft()
                    self.complete(queued, failure(queued, CapabilityError("CANCELLED", "Cancelled before execution")))
            elif self.pending:
                request = self.pending.popleft()
                self.active = request["request_id"]
        if stops:
            self.cancel.clear()
            self.last_stop = self.engine.stop()
            if self.engine.fault is None:
                self.engine.fault = {"code": "SESSION_STOPPED", "message": "Stop requested; inspect and close this session before resuming"}
            status = "failed" if self.last_stop.get("error") else "succeeded"
            for stop in stops:
                self.complete(stop, result(stop, status, data=self.last_stop, executed=self.last_stop.get("control_changed", False)))
        elif request:
            answer = self.engine.dispatch(request)
            self.complete(request, answer)
            with self.lock:
                self.active = None
                if self.engine.closed:
                    while self.pending:
                        queued = self.pending.popleft()
                        self.complete(queued, failure(queued, CapabilityError("SESSION_CLOSED", "Session closed before execution")))
                    for stop in self.stop_tickets:
                        self.complete(stop, result(stop, "succeeded", data={"closed": True}, executed=False))
                    self.stop_tickets.clear()
        else:
            try:
                self.engine.tick()
            except Exception as exc:
                self.cancel.clear()
                self.last_stop = self.engine.trip(exc)
        if not self.engine.closed:
            try:
                self.cached = self.engine.backend.cached_state()
                self.cached_at = time.monotonic()
            except Exception:
                pass  # Keep the previous timestamp; never label stale cached data fresh.

    def run(self):
        owner = self
        class Handler(socketserver.StreamRequestHandler):
            def handle(self):
                self.connection.settimeout(3)
                request = {}
                try:
                    request = receive(self.rfile)
                    answer = owner.submit(request)
                except (CapabilityError, ValueError, TypeError, OSError) as exc:
                    if not isinstance(exc, CapabilityError):
                        exc = CapabilityError("INVALID_REQUEST", "Expected one valid JSON request")
                    answer = failure(request if isinstance(request, dict) else {}, exc)
                try:
                    self.wfile.write((dumps(answer) + "\n").encode())
                except (BrokenPipeError, ConnectionResetError):
                    pass  # Request/result journal remains authoritative.
        socket_path = self.work / "control.sock"
        self.server = socketserver.UnixStreamServer(str(socket_path), Handler)
        os.chmod(socket_path, 0o600)
        thread = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": .05}, daemon=True)
        thread.start()
        saved = 0.
        try:
            while not self.engine.closed:
                self.cycle()
                now = time.monotonic()
                if now - saved >= .5:
                    atomic_json(self.work / "status.json", dict(self.status(), state="ready"))
                    saved = now
        finally:
            atomic_json(self.work / "status.json", dict(self.status(), state="closed" if self.engine.closed else "unknown"))
            self.server.shutdown()
            self.server.server_close()
            thread.join(timeout=2)
            socket_path.unlink(missing_ok=True)

