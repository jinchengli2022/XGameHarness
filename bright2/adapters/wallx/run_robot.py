"""Host launcher: persistent settings stay on the host, per-run copies are removed."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from bright2.adapters.wallx.settings import DEFAULT_PATH
from bright2.adapters.wallx.settings import DEFAULTS
from bright2.adapters.wallx.settings import SETTINGS_VERSION
from bright2.adapters.wallx.settings import load_settings
from bright2.adapters.wallx.settings import summarize


def init_settings(path):
    path = Path(path)
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    try:
        with open(path, "x", opener=lambda p, flags: os.open(p, flags, 0o600)) as stream:
            json.dump(DEFAULTS, stream, indent=2, ensure_ascii=False)
            stream.write("\n")
    except FileExistsError:
        return False
    return True


def docker_python(container, arguments, *, interactive=False, stdin=False):
    command = ["docker", "exec"]
    if interactive:
        command.append("-it")
    elif stdin:
        command.append("-i")
    return command + [container, "bash", "-c",
        'source /opt/xr/setup.bash; '
        'export PYTHONPATH="/opt/bright2/current${PYTHONPATH:+:$PYTHONPATH}"; '
        'exec python3 "$@"', "bright2", *arguments]


def launch(container, settings, *, dry_run=False):
    # Fail before copying a key if the service hasn't been upgraded to settings support.
    probe = f"from bright2.adapters.wallx.settings import SETTINGS_VERSION; assert SETTINGS_VERSION == {SETTINGS_VERSION}"
    if not dry_run:
        probe += "; from bright2.adapters.wallx.live_node import verify_running; verify_running()"
    result = subprocess.run(docker_python(container, ["-c", probe]), capture_output=True)
    if result.returncode:
        raise RuntimeError("容器未加载新版配置支持；先运行 python3 tools/dev/deploy_manual.py --install")
    # PoseBridge is a host-only feature; existing v4 overlays need no reinstall.
    payload = {k: v for k, v in settings.items() if k not in ("posebridge", "case1")}
    if dry_run:
        payload["api_key"] = ""  # Never transport the real key during validation.
    upload = """import os, sys, tempfile
fd, path = tempfile.mkstemp(prefix='bright2-settings-', suffix='.json')
try:
    with os.fdopen(fd, 'wb') as stream:
        stream.write(sys.stdin.buffer.read())
except BaseException:
    os.unlink(path)
    raise
print(path)
"""
    result = subprocess.run(docker_python(container, ["-c", upload], stdin=True),
                            input=json.dumps(payload).encode(), capture_output=True, check=True)
    remote = result.stdout.decode().strip()
    if not remote.startswith("/tmp/bright2-settings-") or "\n" in remote or "/" in remote[5:]:
        raise RuntimeError("配置传输未返回有效临时路径")
    try:
        arguments = ["-m", "bright2.adapters.wallx.robot_session", "--settings", remote]
        if dry_run:
            arguments.append("--dry-run")
        child = subprocess.Popen(docker_python(container, arguments, interactive=not dry_run))
        while True:
            try:
                return child.wait()
            except KeyboardInterrupt:
                # Docker's terminal forwards Ctrl+C; retain the settings snapshot
                # until the session finishes its STOP/CLOSE cleanup.
                continue
    finally:
        subprocess.run(docker_python(container, ["-c", "import os, sys; os.unlink(sys.argv[1])", remote]),
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main(argv=None):
    parser = argparse.ArgumentParser(description="从持久配置启动 BRIGHT2 实机手动模式")
    parser.add_argument("--config", type=Path, default=DEFAULT_PATH)
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--init-config", action="store_true", help="创建默认配置，不覆盖已有文件")
    actions.add_argument("--check-config", action="store_true", help="只校验主机配置，不接触容器/API/硬件")
    actions.add_argument("--dry-run", action="store_true", help="容器内厂商配置校验，不发API/硬件命令")
    args = parser.parse_args(argv)
    path = args.config.expanduser().resolve()
    try:
        if args.init_config:
            created = init_settings(path)
            print(f"{'已创建' if created else '已存在，保留原配置'}：{path}")
            return 0
        settings = load_settings(path, require_key=not (args.check_config or args.dry_run))
        print(f"配置：{path}\n{summarize(settings)}", flush=True)
        if args.check_config:
            print("API Key：已设置" if settings["api_key"] else "API Key：尚未填写")
            return 0
        if not args.dry_run and not sys.stdin.isatty():
            raise ValueError("实机运行需要交互 TTY")
        return launch(os.environ.get("X2ROBOT_CLIENT_CONTAINER", "ex001_client-robot_client-1"),
                      settings, dry_run=args.dry_run)
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"启动失败：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
