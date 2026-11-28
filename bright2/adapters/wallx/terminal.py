"""Human input for a connected manual gate, without robot startup privileges."""
import argparse
import socket
import sys

from bright2.adapters.wallx.protocol import Channel
from bright2.adapters.wallx.protocol import GateClosed
from bright2.adapters.wallx.protocol import connect_gate


def read_interactive(prompt):
    if sys.stdin.isatty():
        import termios
        # Discard key repeat/type-ahead collected while the previous step ran.
        # Only input entered at the new prompt grants another step.
        termios.tcflush(sys.stdin.fileno(), termios.TCIFLUSH)
    return input(prompt)


def interact(channel, read=input, write=print):
    while True:
        event = channel.receive()
        kind = event.get("event")
        if kind == "ready":
            previous = event.get("last_instruction", "")
            write(f"\n等待指令；每轮执行 {event.get('execute_steps', 8)} 步。上次：{previous or '（无）'}")
            write("回车复用；↑ 编辑历史；/new 新一局；/quit 退出")
            try:
                line = read("instruction> ").strip()
            except (EOFError, KeyboardInterrupt):
                line = "/quit"
            command = {"token": event["token"]}
            if line == "/quit":
                command["command"] = "quit"
            elif line == "/new":
                command["command"] = "new"
            else:
                command.update(command="step", instruction=line)
            channel.send(command)
        elif kind == "accepted":
            write(f"本轮指令：{event['instruction']}；正在采样、推理和执行…")
        elif kind == "done":
            write(f"本轮已执行 {event['executed_model_steps']} 个模型步，"
                  f"剩余 {event['discarded_model_steps']} 步已丢弃。")
        elif kind == "invalid":
            write(event["message"])
        elif kind == "error":
            write(event["message"])
            return 1
        elif kind == "closed":
            write("退出请求已接收；客户端将停止并清理会话。")
            return 0
        else:
            raise GateClosed("unknown gate response")


def main(argv=None):
    parser = argparse.ArgumentParser(description="连接 BRIGHT2 手动单步终端；不会启动机器人")
    parser.add_argument("--socket", required=True, help="与推理节点处于同一文件系统的 Unix socket")
    args = parser.parse_args(argv)
    if not sys.stdin.isatty():
        parser.error("需要交互 TTY；不接受管道批量确认动作")
    try:
        import readline  # noqa: F401 - in-memory ↑ history; never written to disk
    except ImportError:
        pass
    try:
        with connect_gate(args.socket) as sock:
            return interact(Channel(sock), read=read_interactive)
    except (GateClosed, OSError) as exc:
        print(f"手动终端已断开：{exc}。不会自动重连。", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\n终端已关闭；客户端会在本轮边界检测断开，现有急停/STOP 仍独立有效。")
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
