"""Bounded, local Unix-socket JSON messages. No ROS or filesystem execution."""
import argparse
import socket
import sys

from bright2.contracts import dumps
from bright2.contracts import loads

MAX_MESSAGE_BYTES = 1024 * 1024


def receive(stream):
    line = stream.readline(MAX_MESSAGE_BYTES + 1)
    if not line.endswith(b"\n") or len(line) > MAX_MESSAGE_BYTES:
        raise ValueError("missing/oversized JSON line")
    return loads(line)


def rpc(path, request, timeout=5):
    packet = (dumps(request) + "\n").encode()
    if len(packet) > MAX_MESSAGE_BYTES:
        raise ValueError("request exceeds message limit")
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(timeout)
        connection.connect(str(path))
        connection.sendall(packet)
        with connection.makefile("rb") as stream:
            return receive(stream)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("socket")
    args = parser.parse_args()
    try:
        request = receive(sys.stdin.buffer)
        print(dumps(rpc(args.socket, request)))
        return 0
    except (OSError, ValueError) as exc:
        # The host turns this into UNKNOWN, retaining the original request ID.
        print(dumps({"transport_error": type(exc).__name__}))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
