#!/usr/bin/env python3
"""Move the EX001 gripper TCPs to 30 cm above their original home positions.

Copied from /home/xr/workspace/go_home/go_up_home.py. Case startup reuses
move_arms_up with its existing backend so there is only one robot controller.
"""

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Event, Thread

TCP_RISE_M = 0.30


def run_on_host(arm, execute):
    harness = Path(os.environ.get("ZYT_HARNESS_ROOT", Path(__file__).resolve().parents[1])).expanduser()
    sys.path.insert(0, str(harness / "src"))
    from bright2.agent.client import CONTAINER, LIMITS_CONTAINER, LIMITS_PATH
    from bright2.agent.foreground import terminal_signals

    docker_exec = ["docker", "exec", CONTAINER]
    remote = subprocess.check_output(
        [*docker_exec, "mktemp", "-d", "/tmp/go-home-XXXXXXXX"], text=True
    ).strip()
    if not re.fullmatch(r"/tmp/go-home-[A-Za-z0-9]{8}", remote):
        raise RuntimeError("容器返回了意外的临时目录")

    try:
        with TemporaryDirectory() as temp:
            bundle = Path(temp) / "bundle"
            bundle.mkdir()
            shutil.copytree(
                harness / "src" / "bright2", bundle / "bright2",
                ignore=shutil.ignore_patterns("__pycache__"),
            )
            shutil.copyfile(Path(__file__).resolve(), bundle / "go_home.py")
            shutil.copyfile(harness / "calibration" / "urdf-fixed.json", bundle / "solution.json")
            with (bundle / "joint_limits.yaml").open("wb") as limits:
                subprocess.run(
                    ["docker", "exec", LIMITS_CONTAINER, "cat", LIMITS_PATH],
                    stdout=limits, check=True,
                )
            subprocess.run(["docker", "cp", "-a", str(bundle) + "/.", f"{CONTAINER}:{remote}/"], check=True)

        shell = (
            'source /opt/xr/setup.bash >&2 && cd "$1" && shift && '
            'export PYTHONPATH="$PWD:${PYTHONPATH:-}" && exec python3 -u go_home.py --worker "$@"'
        )
        command = ["docker", "exec", "-i", CONTAINER, "bash", "-c", shell, "go-home", remote, arm]
        command.append("--execute" if execute else "--plan-only")
        with terminal_signals():
            with subprocess.Popen(command, stdin=subprocess.PIPE, start_new_session=True) as worker:
                try:
                    return worker.wait()
                finally:
                    # Closing stdin signals the worker to cancel and return the controller to idle.
                    worker.stdin.close()
                    worker.wait()
    finally:
        subprocess.run([*docker_exec, "rm", "-rf", "--", remote], check=True)


def build_arm_target(backend, side, start):
    import numpy as np

    from bright2.core.motion.arm import arrival_sample, checked_compute
    from bright2.core.motion.constants import HOME_BODY, TCP_TARGET_TOLERANCE_M
    from bright2.core.motion.geometry import base_to_arm
    from bright2.core.motion.orientation import ARRIVAL_ORIENTATION_TOLERANCE_DEG

    arm_base = base_to_arm(backend.xml, side, start)
    kin, link_to_tcp = backend.models[side]
    seed = np.array([start[name] for name in kin.names])
    start_tcp = arm_base @ kin.fk(seed) @ link_to_tcp

    # Harness home uses zero arm joints and the fixed HOME_BODY position.
    home_arm_base = base_to_arm(backend.xml, side, HOME_BODY)
    home_tcp = home_arm_base @ kin.zero @ link_to_tcp
    target_tcp = home_tcp.copy()
    target_tcp[2, 3] += TCP_RISE_M
    info = {
        "kind": "absolute_target",
        "arm": side,
        "start_tcp_base": start_tcp.tolist(),
        "target_tcp_base": target_tcp.tolist(),
        "arrival_orientation_limit_deg": ARRIVAL_ORIENTATION_TOLERANCE_DEG,
    }
    report = {
        "original_home_tcp_m": home_tcp[:3, 3].tolist(),
        "start_tcp_m": start_tcp[:3, 3].tolist(),
        "target_tcp_m": target_tcp[:3, 3].tolist(),
    }
    goal = {name: start[name] for name in kin.names}
    current = arrival_sample(backend.models, arm_base, goal, info, start)
    report["already_at_target"] = (
        current["tcp_error_m"] <= TCP_TARGET_TOLERANCE_M
        and current["orientation_error_deg"] <= ARRIVAL_ORIENTATION_TOLERANCE_DEG
    )
    if not report["already_at_target"]:
        # The kinematics solver accepts a link6 pose in the arm's neutral frame.
        target_link = np.linalg.inv(arm_base @ kin.zero) @ target_tcp @ np.linalg.inv(link_to_tcp)
        joints, report["ik"] = checked_compute(backend.robot, lambda: kin.inverse(target_link, seed))
        goal = dict(zip(kin.names, joints.tolist()))
    return arm_base, info, goal, report


def move_arms_up(backend, arm="both", *, execute=True):
    """Run the same Home +30 cm motion within the caller's control session."""
    from bright2.core.motion.arm import arrival_sample, checked_compute
    from bright2.core.motion.trajectory import prepare_trajectory, stage_timing

    if arm == "both":
        sides = ("left", "right")
        group = "dual_arm"
        backend.robot.stationary_arm_hold = None
    else:
        sides = (arm,)
        group = arm + "_arm"
        backend.select_arm(arm)

    start = backend.current()
    targets = {side: build_arm_target(backend, side, start) for side in sides}
    report = {
        "arm": arm,
        "frame": "base_link",
        "rise_above_original_home_m": TCP_RISE_M,
        "arms": {side: target[3] for side, target in targets.items()},
        "executed": False,
    }
    if all(target["already_at_target"] for target in report["arms"].values()):
        return dict(report, status="already_at_target")

    goal = {}
    for _, _, arm_goal, arm_report in targets.values():
        goal.update(arm_goal)
        arm_report["goal_joints_rad"] = arm_goal

    native = backend.robot.plan(group, start, goal)
    trajectory = checked_compute(backend.robot, lambda: prepare_trajectory(
        native, start, goal, backend.models, **stage_timing(backend.robot),
    ))
    end = trajectory.points[-1].time_from_start
    report.update(status="planned", duration_s=end.sec + end.nanosec * 1e-9)
    if execute:
        backend.enable(start, mode=29)
        backend.robot.execute(trajectory, start, goal, verify_final_joints=False)
        final_state = backend.current()
        # Follow harness policy: controller completion finishes the motion;
        # measured pose errors are recorded without a new arrival gate.
        for arm_base, info, arm_goal, arm_report in targets.values():
            feedback = arrival_sample(backend.models, arm_base, arm_goal, info, final_state)
            arm_report.update(
                final_tcp_m=feedback["tcp_base_xyz_m"],
                tcp_error_m=feedback["tcp_error_m"],
                orientation_error_deg=feedback["orientation_error_deg"],
            )
        report.update(status="completed", executed=True, completion_source="trajectory_controller")
    return report


def plan_and_move(args, cancelled):
    from bright2.adapters.ex001.context import RosBackend

    backend = RosBackend(Path.cwd(), cancelled, verify_commands=args.execute)
    try:
        return move_arms_up(backend, args.arm, execute=args.execute)
    finally:
        try:
            backend.stop()
        finally:
            backend.robot.close()


def run_worker(args):
    from bright2.contracts import Cancelled

    cancelled = Event()

    def cancel(*_):
        cancelled.set()

    def watch_host():
        os.read(sys.stdin.fileno(), 1)
        cancel()

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, cancel)
    Thread(target=watch_host, daemon=True).start()
    try:
        report = plan_and_move(args, cancelled)
    except Cancelled:
        return 130
    print(json.dumps(report, ensure_ascii=False), flush=True)
    return 0


def main():
    parser = argparse.ArgumentParser(description="将夹爪 TCP 移到原 Home 位正上方 30 cm，保持原 Home 朝向")
    parser.add_argument("arm", nargs="?", default="both", choices=("both", "left", "right"),
                        help="默认抬起双臂，也可指定 left 或 right")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", dest="execute", action="store_true", help="规划并执行（默认）")
    mode.add_argument("--plan-only", dest="execute", action="store_false", help="只规划轨迹")
    parser.set_defaults(execute=True)
    parser.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        return run_worker(args) if args.worker else run_on_host(args.arm, args.execute)
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"go_home: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
