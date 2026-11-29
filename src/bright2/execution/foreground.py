"""Run a complete stage on the foreground ROS thread."""
import os
from pathlib import Path
import queue
import signal
import sys
import threading
import time

from bright2.capabilities.registry import validate_call
from bright2.contracts import CapabilityError, Cancelled, atomic_json, dumps, failure, loads, result
from bright2.execution.dispatcher import Engine


class StageController:
    def __init__(self, backend, job, host, publish=None):
        self.publish = publish
        self.backend = backend
        self.engine = Engine(backend, allow_motion=job["execute"])
        self.job = job
        self.host = host
        self.grasp_origin_offset_m = None
        self.tcp_to_side_grasp = None
        self.invalidate_cover_on_move = job['task'] in ('shake_cup', 'reveal_and_read_dice')

    def invoke(self, operation, capability, inputs, execute=False):
        req = dict(request_id=operation, capability=capability, input=inputs, execute=execute)
        start = time.monotonic()
        print(f"[{operation}] 开始 {capability}", file=sys.stderr, flush=True)
        if self.publish:
            update = dict(step=capability, phase="running", request=operation)
            if capability == "perception.locate_object":
                update["object"] = inputs["object"]
            if capability == "motion.plan_cup":
                update["target"] = dict(arm=inputs["arm"], frame=inputs["frame"], point=inputs["position_m"], status="requested")
            elif capability.startswith("motion.plan_"):
                update["target"] = None
            self.publish(update)
        try:
            if capability.startswith("perception."):
                validate_call(capability, inputs, execute)
                reply = self.perceive(req)
            else:
                if capability == "gripper.command" and inputs.get("command") == "close":
                    validate_call(capability, inputs, execute)
                    if not self.engine.allow_motion or inputs["arm"] != self.backend.selected_arm:
                        raise CapabilityError("GRIPPER_ARM", "夹爪闭合须在所选臂的运动阶段执行")
                    self.host("hold", monitor=self.backend, arm=inputs["arm"], request_id=operation,
                              grasp_origin_offset_m=self.grasp_origin_offset_m, tcp_to_side_grasp=self.tcp_to_side_grasp)
                if (capability == "gripper.command" and inputs.get("command") == "open"
                        and execute and self.engine.allow_motion and self.backend.load_may_be_held):
                    self.host("forget_cover_table", monitor=self.backend, arm=inputs["arm"])
                if capability == "motion.execute" and self.invalidate_cover_on_move:
                    self.host("forget_cover_table", monitor=self.backend, arm=self.backend.selected_arm)
                    self.backend.cover_table = None
                    self.invalidate_cover_on_move = False
                if self.publish and capability == "motion.plan_cup":
                    self.backend.report_grasp = lambda pose: self.publish(dict(
                        step=capability, request=operation, phase="solving", pose=pose))
                    try:
                        reply = self.engine.dispatch(req)
                    finally:
                        self.backend.report_grasp = None
                else:
                    reply = self.engine.dispatch(req)
                if (self.job["task"] in ("shake_cup", "replace_cup") and capability == "gripper.command"
                        and inputs.get("command") == "close" and reply["checks"].get("gripper_command") == "completed"):
                    # Both stages close again after releasing the cup onto the table.
                    self.backend.grasp_origin_offset_m = self.grasp_origin_offset_m
                    self.backend.tcp_to_side_grasp = self.tcp_to_side_grasp
                    self.backend.held_close_position = reply["data"]["feedback"]["position_rad"]
                if (capability == "gripper.command" and
                        reply["data"].get("gripper_status") in ("open_reached", "open_command_completed")):
                    try:
                        self.host("release", monitor=self.backend)
                    except CapabilityError as exc:
                        reply = dict(reply, status="unknown", error={"code": exc.code, "message": str(exc)})
        except CapabilityError as exc:
            reply = failure(req, exc)
        atomic_json(self.backend.work / "requests" / (operation + ".json"), reply)
        details = reply["error"] or {k: v for k, v in reply["data"].items()
                                     if k in ("plan_id", "gripper_status", "motion_complete", "observation_id", "dice")}
        print(f"[{operation}] {reply['status']} ({time.monotonic()-start:.2f}s) {dumps(details)}",
              file=sys.stderr, flush=True)
        if self.publish:
            data = reply["data"]
            update = dict(step=capability, request=operation, phase=reply["status"], error=reply.get("error"))
            update["details"] = {k: data[k] for k in ("plan_id", "artifact", "observation_id", "gripper_status", "motion_complete", "dice") if k in data}
            if capability == "perception.locate_object":
                update["object"] = inputs["object"]
            if reply["status"] == "planned":
                summary = data["summary"]
                update["geometry"] = {k: summary[k] for k in (
                    "entry_tcp_base", "target_tcp_base", "die_base_m", "arm") if k in summary}
                matrix = summary.get("target_tcp_base")
                if matrix is not None:
                    update["target"] = dict(arm=inputs.get("arm"), frame="base_link", matrix=matrix, status="planned")
                elif capability == "motion.plan_home":
                    update["target"] = dict(frame="home", body=summary["home_body"], status="planned")
            if capability == "perception.recognize_dice" and reply["status"] == "observed":
                update["dice_result"] = {k: v for k, v in data.items() if k != "annotated_image_base64"}
            if capability == "perception.locate_object" and reply["status"] == "observed":
                update["observation"] = {key: data.get(key) for key in (
                    "center_camera_m", "cup_center_camera_m", "cup_opening_direction_camera", "timestamp_ms",
                    "calibration_id", "depth_verified", "frame_id")}
                update["observation"]["object"] = inputs["object"]
                update["observation"]["matrix_camera"] = data.get("object_frames", {}).get("head_camera", {}).get("matrix")
            self.publish(update)
        return reply

    def perceive(self, req):
        args = req["input"]
        if req["capability"] == "perception.recognize_dice":
            oid = args["observation_id"]
            capture = getattr(self.backend, "captured_images", {}).get(oid)
            if capture is None:
                raise CapabilityError("OBSERVATION_NOT_FOUND", "图像须在本阶段采集")
            data = self.host("dice", monitor=self.backend, observation_id=oid,
                             include_annotated=args.get("include_annotated", False))
            data.update(observation_id=oid, timestamp_s=capture["data"]["timestamp_s"])
            reply = result(req, "observed", data=data, checks={"task": "unknown"})
            reply["artifacts"] = [f"observations/{oid}/head.jpg"]
            if data.get("annotated_image_artifact"):
                reply["artifacts"].append(data["annotated_image_artifact"])
            return reply
        begin = self.engine.dispatch(dict(req, capability="_perception.begin", input=dict(
            object=args["object"], settings=self.job["settings"], require_depth=args.get("require_depth", True))))
        if begin["status"] != "observed":
            return dict(begin, capability=req["capability"])
        token = begin["data"]["observation_token"]
        try:
            pose = self.host("pose", monitor=self.backend, object=args["object"], request_id=req["request_id"])
        except CapabilityError:
            self.engine.dispatch(dict(req, capability="_perception.abort", input={"token": token}))
            raise
        completed = self.engine.dispatch(dict(req, capability="_perception.finish", input={"token": token, "response": pose}))
        return dict(completed, capability=req["capability"])


def run_stage(work, job, cancelled, host, factory, publish=None):
    from atomic.common import StepFailed
    tag, op = job["task"], job["operation"]
    request = job["inputs"] if tag == "call" else dict(request_id=op, capability=tag)
    try:
        backend = factory(work, cancelled, verify_commands=job["execute"],
                          require_idle=tag != "call" or request["capability"] != "robot.state")
    except Exception as exc:
        return failure(request, CapabilityError("STAGE_START_FAILED", str(exc)))
    try:
        print(f"[{op}] ROS 已就绪", file=sys.stderr, flush=True)
        ctl = StageController(backend, job, host, publish)
        held = host("held_arm")
        arm = job["arm"] or held or "left"
        if tag in ('cover_dice', 'shake_cup', 'reveal_and_read_dice', 'replace_cup'):
            backend.held_close_position = host("held_close_position", arm=arm)
        if (tag in ('cover_dice', 'shake_cup', 'reveal_and_read_dice', 'replace_cup') or
                     (tag == 'call' and request['capability'] in ('motion.plan_cover', 'motion.plan_center_cup', 'motion.plan_two_joint_shake'))):
            geometry = host('held_grasp_geometry', arm=arm) or {}
            backend.grasp_origin_offset_m = geometry.get('grasp_origin_offset_m')
            backend.tcp_to_side_grasp = geometry.get('tcp_to_side_grasp')
        if tag == 'shake_cup' or (tag == 'call' and request['capability'] == 'motion.plan_center_cup'):
            backend.cover_table = host('get_cover_table', arm=arm, calibration_id=backend.calibration_id)
            ctl.grasp_origin_offset_m = backend.grasp_origin_offset_m
        backend.select_arm(arm)
        backend.load_may_be_held = held == arm or tag in ("cover_dice", "shake_cup", "reveal_and_read_dice", "replace_cup")
        stage_inputs = job['inputs']
        if tag == 'cover_dice':
            cover_start = host('begin_cover', arm=arm, calibration_id=backend.calibration_id)
            white_die = cover_start['white_die']
            if white_die is None:
                from atomic.grasp_cup.actions import locate_die
                observed = locate_die(ctl, op+'-die')['data']
                frame = arm+'_neutral'
                white_die = dict(frame=frame, position_m=observed['object_frames'][frame]['xyz_m'],
                                 observation_id=observed['observation_id'], calibration_id=observed['calibration_id'])
            stage_inputs = dict(stage_inputs, white_die=white_die)
        elif tag == 'replace_cup':
            host('begin_replace', arm=arm)
        if tag == "reveal_and_read_dice" and not held:
            host("hold", arm=arm)
        if tag != "call":
            backend.use_stage_timing(debug_speed=job.get("debug_speed", False))
        if tag == "call":
            return ctl.invoke(op, request["capability"], request["input"], request["execute"])
        from atomic.cover_dice.__main__ import cover
        from atomic.shake_cup.__main__ import shake
        from atomic.grasp_cup.__main__ import grasp
        from atomic.release_and_home.__main__ import release_and_home
        from atomic.reveal_and_read_dice.__main__ import reveal
        from atomic.replace_cup.__main__ import replace
        stages = {"cover_dice": cover, "shake_cup": shake, "grasp_cup": grasp, "release_and_home": release_and_home, "reveal_and_read_dice": reveal, "replace_cup": replace}
        reply = stages[tag](ctl, op, arm, **stage_inputs)
    except StepFailed as exc:
        return exc.reply
    except CapabilityError as exc:
        return failure(request, exc)
    finally:
        try:
            stopped = backend.stop()
        finally:
            backend.robot.close()
    # Save geometry after the stage and its cleanup complete.
    if tag == 'grasp_cup' and reply.get('status') == 'completed':
        try:
            host('save_grasp_die', arm=arm, white_die=reply['white_die'])
        except CapabilityError as exc:
            return failure(request, CapabilityError('DIE_HANDOFF_FAILED',
                f'闭爪命令已完成，保存白骰位置失败：{exc}', status='failed',
                data={'close_command_completed': True}), executed=True)
    if tag in ('cover_dice', 'replace_cup') and reply.get('status') == 'completed':
        try:
            updated_die = {'white_die': reply['white_die']} if tag == 'replace_cup' else {}
            grasp = reply['grasp'] if tag == 'replace_cup' else cover_start['grasp']
            host('save_cover_table', arm=arm, grasp=grasp, table=reply['table'], **updated_die)
        except CapabilityError as exc:
            return failure(request, CapabilityError('TABLE_HANDOFF_FAILED',
                f'罩骰动作已完成，保存桌面记录失败：{exc}', status='failed',
                data={'cover_motion_completed': True}), executed=True)
    return reply


def main():
    from bright2.adapters.ex001.context import RosBackend
    job = loads(Path("job.json").read_bytes())
    work = Path("../run").resolve()
    os.umask(0o077)
    # Only host I/O requests and the final result use this pipe. ROS and stage logs
    # inherit the terminal's stderr, including output from native vendor libraries.
    wire = os.fdopen(os.dup(1), "w", buffering=1)
    os.dup2(2, 1)
    cancelled = threading.Event()
    replies = queue.SimpleQueue()
    def read_host():
        try:
            with os.fdopen(os.dup(0), "rb") as stream:
                for line in stream:
                    replies.put(loads(line))
        finally:
            cancelled.set()
            replies.put(None)
    def host(event, *, monitor=None, **data):
        wire.write(dumps(dict(event=event, **data)) + "\n")
        while not cancelled.is_set():
            try:
                reply = replies.get() if monitor is None else replies.get_nowait()
            except queue.Empty:
                monitor.tick(cache_state=False)
                continue
            if reply is None:
                break
            if "error" in reply:
                raise CapabilityError(**reply["error"])
            return reply["data"]
        raise Cancelled("终端连接已关闭")
    def cancel(*_):
        cancelled.set()
        replies.put(None)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, cancel)
    threading.Thread(target=read_host, daemon=True).start()
    try:
        def publish(update):
            wire.write(dumps({"event": "progress", "update": update}) + "\n")
        reply = run_stage(work, job, cancelled, host, RosBackend, publish)
    except Exception as exc:
        request = job["inputs"] if job["task"] == "call" else {"request_id": job["operation"], "capability": job["task"]}
        if isinstance(exc, CapabilityError):
            reply = failure(request, exc)
        else:
            reply = failure(request, CapabilityError("STAGE_FAILED", str(exc), status="unknown"), executed=None)
    wire.write(dumps({"event": "result", "reply": reply}) + "\n")


if __name__ == "__main__":
    main()
