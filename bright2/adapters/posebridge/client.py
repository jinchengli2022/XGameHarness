from bright2 import ROOT
"""Host entry point for one fresh PoseBridge observation and read-only preview."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import queue
import re
import signal
import subprocess
import tempfile
import threading

from bright2.adapters.posebridge.settings import DEFAULT_POSEBRIDGE
from bright2.adapters.posebridge.settings import validate_posebridge
from bright2.adapters.posebridge.settings import load_posebridge_settings
from bright2.adapters.wallx.settings import DEFAULT_PATH

CONTAINER = "ex001_client-robot_client-1"


def request_pose(settings, output, *, obj=None):
    if obj not in (None, "dice_cup", "white_die"):
        raise ValueError("unsupported PoseBridge object")
    root = Path(settings["client_root"]).expanduser().resolve()
    files = [root / "scripts/request_pose.py", root / "src/pos3r/onetime_client.py",
             root / "src/pos3r/robot_rgb_sender.py"]
    fingerprints = {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    (output / "client-source.json").write_text(json.dumps(fingerprints, indent=2) + "\n")
    command = ["python3", str(files[0]), "--server", settings["server"],
               "--timeout", str(settings["timeout_s"])]
    if obj is not None:
        command += ["--obj", obj]
    try:
        response = subprocess.run(command, cwd=root, capture_output=True,
                                  timeout=settings["timeout_s"] + 40)
    except subprocess.TimeoutExpired:
        raise TimeoutError("PoseBridge 取帧/请求总超时；未使用历史结果") from None
    if response.returncode:
        # Do not persist arbitrary upstream error bodies (which may contain secrets).
        code = re.search(rb"HTTP ([0-9]{3})", response.stderr)
        suffix = " HTTP " + code[1].decode() if code else ""
        raise RuntimeError(f"PoseBridge 请求失败（exit={response.returncode}{suffix}）；检查相机及服务状态")
    try:
        result = json.loads(response.stdout)
        if not isinstance(result, dict):
            raise ValueError()
        encoded = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
    except (ValueError, UnicodeDecodeError):
        raise ValueError("PoseBridge 未返回单条有效 JSON 对象") from None
    (output / "response.json").write_text(encoded + "\n")
    return result


def docker(*args, check=True):
    result = subprocess.run(["docker", *args], capture_output=True, timeout=30)
    if check and result.returncode:
        raise RuntimeError("Docker 只读工作进程准备/结果传输失败")
    return result


def stop_worker(child, remote):
    if child is None or child.poll() is not None:
        return
    # Stop only the worker created in this unique directory, never robot services.
    script = ("import os,pathlib,signal,sys; p=pathlib.Path(sys.argv[1])/'worker.pid'; "
              "os.kill(int(p.read_text()), int(sys.argv[2])) if p.exists() else None")
    for sig in (signal.SIGTERM, signal.SIGKILL):
        docker("exec", CONTAINER, "python3", "-c", script, remote, str(int(sig)), check=False)
        try:
            child.wait(timeout=8)
            return
        except subprocess.TimeoutExpired:
            pass
    child.kill()
    child.wait(timeout=5)


def run_preview(settings, output):
    remote = None
    child = None
    reader = None
    with (output / "worker.log").open("w") as log:
        try:
            remote = docker("exec", CONTAINER, "mktemp", "-d", "/tmp/bright2-object-XXXXXX").stdout.decode().strip()
            if not re.fullmatch(r"/tmp/bright2-object-[A-Za-z0-9]+", remote):
                raise RuntimeError("unexpected worker directory")
            docker("cp", str(ROOT / "bright2"), CONTAINER + ":" + remote + "/bright2")
            docker("cp", str(ROOT / "experiments"), CONTAINER + ":" + remote + "/experiments")
            docker("cp", str(ROOT / "calibration/head-camera-pairs-20261127.json"),
                   CONTAINER + ":" + remote + "/solution.json")
            # Only this non-secret subsection crosses into the temporary worker.
            (output / "settings.json").write_text(json.dumps(settings, ensure_ascii=False, indent=2) + "\n")
            docker("cp", str(output / "settings.json"), CONTAINER + ":" + remote + "/settings.json")
            shell = ('source /opt/xr/setup.bash; export PYTHONPATH="$1${PYTHONPATH:+:$PYTHONPATH}"; '
                     'exec flock -n -E 75 /tmp/bright2-aruco-reach.lock '
                     'python3 -u -m experiments.calibration.pose_preview --work "$1"')
            child = subprocess.Popen(["docker", "exec", CONTAINER, "bash", "-c", shell,
                                      "bright2-object", remote], stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True)
            ready = queue.Queue()
            def drain():
                for line in child.stdout:
                    log.write(line)
                    log.flush()
                    if line.strip() == "BRIGHT2_POSE_READY":
                        ready.put(True)
                ready.put(False)
            reader = threading.Thread(target=drain, daemon=True)
            reader.start()
            try:
                is_ready = ready.get(timeout=45)
            except queue.Empty:
                raise TimeoutError("机器人只读检查启动超时") from None
            if not is_ready:
                raise RuntimeError("机器人只读检查未就绪（请查看 preview.json / worker.log；也可能互斥锁被占用）")
            print("只读检查就绪，正在采集新图像并请求骰盅位姿……", flush=True)
            request_pose(settings, output)
            if child.poll() is not None:
                raise RuntimeError("等待视觉结果时机器人状态检查失败，结果已拒绝")
            docker("cp", str(output / "response.json"), CONTAINER + ":" + remote + "/input.tmp")
            docker("exec", CONTAINER, "mv", remote + "/input.tmp", remote + "/input.json")
            try:
                return child.wait(timeout=120)
            except subprocess.TimeoutExpired:
                raise TimeoutError("只读规划超时") from None
        finally:
            if remote is not None and re.fullmatch(r"/tmp/bright2-object-[A-Za-z0-9]+", remote):
                try:
                    stop_worker(child, remote)
                finally:
                    if reader is not None:
                        reader.join(timeout=5)
                    copied = docker("cp", CONTAINER + ":" + remote + "/result/.", str(output), check=False)
                    if copied.returncode:
                        print("工作进程结果未取回，保留主机日志及容器目录：" + remote, flush=True)
                        if child is not None and child.returncode == 0:
                            raise RuntimeError("预览完成但结果传输失败；不能报告本轮成功")
                    else:
                        docker("exec", CONTAINER, "rm", "-rf", remote, check=False)


def print_preview(output):
    path = output / "preview.json"
    if not path.exists():
        return
    report = json.loads(path.read_text())
    print("结果：" + report["status"])
    if report.get("error"):
        print("原因：" + report["error"])
    if report["status"] not in ("observed", "preview_ready"):
        return
    print("骰盅模型原点 XYZ（米）；完整矩阵/RPY 见 preview.json：")
    for frame, pose in report["object_frames"].items():
        print(f"  {frame:>14}: " + ", ".join(f"{v:.6f}" for v in pose["xyz_m"]))
    target = report["target"]
    if target["status"] == "not_configured":
        print("TCP 目标：未配置（未将物体模型原点用作抓取点）。")
    else:
        print(f"TCP 目标：{target['status']}；{target.get('arm')}；neutral XYZ={target.get('neutral_xyz_m')}")
        if "motion" in target:
            print(f"只读轨迹预计 {target['motion']['duration_s']:.2f} 秒；没有发送运动命令。")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_PATH)
    parser.add_argument("--check-config", action="store_true", help="仅校验配置，不连接相机/服务")
    parser.add_argument("--arm", choices=("left", "right"))
    parser.add_argument("--target-offset-object", nargs=3, type=float, metavar=("X", "Y", "Z"),
                        help="显式只读 TCP 目标偏移，物体坐标系，单位米；不是相机上方偏移")
    args = parser.parse_args(argv)
    output = None
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        if args.config.exists():
            settings = load_posebridge_settings(args.config)
        elif args.config == DEFAULT_PATH:
            settings = dict(DEFAULT_POSEBRIDGE)
        else:
            raise ValueError("指定配置文件不存在")
        if args.arm:
            settings["arm"] = args.arm
        if args.target_offset_object is not None:
            settings["target_offset_object_m"] = args.target_offset_object
        settings = validate_posebridge(settings)
        if args.check_config:
            print("PoseBridge 配置有效；未连接相机、API 或机器人。")
            return 0
        base = ROOT / ".build/posebridge"
        base.mkdir(parents=True, exist_ok=True)
        output = Path(tempfile.mkdtemp(prefix="run-", dir=base))
        code = run_preview(settings, output)
        print_preview(output)
        return code
    except (Exception, KeyboardInterrupt) as exc:
        error = "用户中断" if isinstance(exc, KeyboardInterrupt) else str(exc)
        if output is not None:
            (output / "host-error.json").write_text(json.dumps({"error": error, "executed": False}, ensure_ascii=False) + "\n")
            print_preview(output)
        print("未完成：" + error)
        return 1
    finally:
        if output is not None:
            print("记录目录：" + str(output))


if __name__ == "__main__":
    raise SystemExit(main())
