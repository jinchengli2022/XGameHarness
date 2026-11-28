"""Interactive live session; explicit entrypoint, never called by offline checks."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time

from bright2.adapters.wallx.config import validate_manual_profile
from bright2.adapters.wallx.live_node import overlay_root
from bright2.adapters.wallx.live_node import verify_running
from bright2.adapters.wallx.protocol import Channel
from bright2.adapters.wallx.protocol import connect_gate
from bright2.adapters.wallx.terminal import interact
from bright2.adapters.wallx.terminal import read_interactive
from bright2.adapters.wallx.settings import DEFAULTS
from bright2.adapters.wallx.settings import load_settings
from bright2.adapters.wallx.settings import native_config
from types import SimpleNamespace

LAUNCHER = "/opt/xr/bot/x2robot_client/share/x2robot_client/scripts/start_ex001.sh"


def main(argv=None):
    parser = argparse.ArgumentParser(description="BRIGHT2 实机手动同步；从配置读取密钥、步数和history")
    parser.add_argument("--dry-run", action="store_true", help="仅校验配置和厂商CLI，不启动机器人或连接API")
    parser.add_argument("--settings", type=Path, help="由主机启动器传入的私有配置快照")
    args = parser.parse_args(argv)
    if args.settings:
        try:
            settings = load_settings(args.settings, require_key=not args.dry_run)
        except ValueError as exc:
            parser.error(str(exc))
        config = native_config(settings)
        address = settings["model_address"]
        robot_type = settings["robot_type"]
        home_on_stop = settings["home_on_stop"]
        del settings
    else:
        if not args.dry_run:
            parser.error("请使用主机 bash tools/dev/run_manual_robot.sh 读取已保存配置")
        config = json.loads((overlay_root() / "manual-sync.example.json").read_text())
        address = "wss://maas-api.x2robot.com/v1/vla/wallx"
        robot_type = "ex001"
        home_on_stop = DEFAULTS["home_on_stop"]
    validate_manual_profile(SimpleNamespace(infer_params=config, infer_type="sync",
                                           robot_type=robot_type, robot_mode="end_pose"))
    path = Path(config["async_params"]["bright2_manual"]["socket_path"])
    if not args.dry_run:
        if not sys.stdin.isatty():
            parser.error("实机运行需要交互TTY")
        verify_running()  # Refuse stock/stale nodes BEFORE hardware enable.
        if path.exists():
            parser.error("manual gate already exists; finish the previous session first")
    if args.dry_run:
        config["async_params"]["api_key"] = "OFFLINE_PLACEHOLDER"
    with tempfile.TemporaryDirectory(prefix="bright2-session-") as folder:
        secret = Path(folder) / "infer-params.json"
        with open(secret, "x", opener=lambda p, flags: os.open(p, flags, 0o600)) as stream:
            json.dump(config, stream)
        config["async_params"].pop("api_key")
        command = ["bash", LAUNCHER, "--attach", "--infer-type", "sync",
                   "--model-address", address,
                   "--instruction", "BRIGHT2 manual: waiting for operator",
                   "--embodiment", config["async_params"]["embodiment"], "--normalization", "provided",
                   "--return-body", '{"car_pose":false,"head_pose":false,"lift":false}',
                   "--infer-params", "@" + str(secret)]
        if home_on_stop:
            command.append("--home-on-stop")
        if args.dry_run:
            return subprocess.call(command + ["--dry-run"])
        # The stock launcher owns INIT/START and STOP/CLOSE. Its output goes to a
        # private file so interactive instructions are not mixed with ROS logs.
        log_fd, log_name = tempfile.mkstemp(prefix="bright2-session-", suffix=".log")
        print(f"正在初始化实机；启动日志：{log_name}", flush=True)
        result = 1
        child = None
        try:
            with os.fdopen(log_fd, "w") as log:
                child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, start_new_session=True)
                deadline = time.monotonic() + 120
                while not path.exists():
                    if child.poll() is not None:
                        raise RuntimeError(f"实机启动失败，退出码 {child.returncode}；查看 {log_name}")
                    verify_running()
                    if time.monotonic() > deadline:
                        raise TimeoutError(f"等待手动门控超时；查看 {log_name}")
                    time.sleep(.1)
                verify_running()
                try:
                    import readline  # noqa: F401
                except ImportError:
                    pass
                with connect_gate(path) as sock:
                    result = interact(Channel(sock), read=read_interactive)
        except KeyboardInterrupt:
            result = 130
        except Exception as exc:
            print(f"实机会话退出：{exc}", file=sys.stderr)
        finally:
            # Stock launcher needs Ctrl+C even after gate's own STOP/CLOSE.
            # Give its bounded service cleanup time; never SIGKILL motion owners.
            if child is not None and child.poll() is None:
                print("正在 STOP → CLOSE；成功后执行 mode 11 全关节回零，等待完成。"
                      if home_on_stop else "正在 STOP → CLOSE；不执行回零。", flush=True)
                try:
                    child.send_signal(signal.SIGINT)
                except ProcessLookupError:
                    pass
                old_sigint = signal.signal(signal.SIGINT, signal.SIG_IGN)
                try:
                    # STOP/CLOSE services plus home mode switch, planner FINISH
                    # and IDLE switch each have their own bounded vendor waits.
                    child.wait(timeout=420 if home_on_stop else 150)
                except subprocess.TimeoutExpired:
                    print(f"退出清理/回零未确认完成，请检查机器人及日志 {log_name}", file=sys.stderr)
                    result = 1
                finally:
                    signal.signal(signal.SIGINT, old_sigint)
            if child is not None and child.poll() not in (None, 0):
                result = 1
            elif child is not None and child.poll() == 0 and home_on_stop:
                print(f"退出流程已完成；回零执行结果见启动日志：{log_name}", flush=True)
        return result


if __name__ == "__main__":
    raise SystemExit(main())
