#!/usr/bin/env python3
"""Case 5: regrasp after interference, optionally only after the first roll."""

from itertools import combinations, count
import math
import sys
import time

import case3
from case1 import report_action, select_task_arm


# Read retry cadence and the user-requested cup observation sequence.
POLL_INTERVAL_S = 1.0
CUP_WAIT_S = 5.0
CUP_STABLE_SAMPLES = 3
CUP_STABILITY_M = 0.02


def parser():
    command = case3.parser(case_number=5)
    command.description = __doc__
    return command


def host_io(event, directory, remote, settings):
    """Copy the exact RGB frame already used by the existing PoseBridge request."""
    from urllib.parse import quote
    from urllib.request import ProxyHandler, build_opener

    from bright2.adapters.docker import run
    from bright2.agent.client import CONTAINER
    from case1 import host_io as harness_host_io
    from bright2.contracts import identifier

    if event["event"] != "case5.pose_image":
        return harness_host_io(event, directory, remote, settings)

    observation_id = identifier(event["observation_id"])
    pose_request = quote(event["pose_request_id"], safe="")
    image_url = settings["server"].rstrip("/") + f"/api/requests/{pose_request}/rgb.jpg"
    with build_opener(ProxyHandler({})).open(image_url, timeout=settings["timeout_s"]) as response:
        image = response.read()
    folder = directory / "observations" / observation_id
    folder.mkdir(parents=True, exist_ok=True)
    source = folder / "head.jpg"
    source.write_bytes(image)
    run(["docker", "cp", str(source), f"{CONTAINER}:{remote}/run/observations/{observation_id}/head.jpg"])
    return {"image_artifact": f"observations/{observation_id}/head.jpg"}


def save_pose_frame(controller, pose):
    """Save the opening pose's RGB frame once for all scoring attempts this roll."""
    from bright2.contracts import atomic_json

    backend = controller.backend
    observation_id = pose["observation_id"]
    artifact = controller.host(
        "case5.pose_image",
        monitor=backend,
        observation_id=observation_id,
        pose_request_id=pose["request_id"],
    )
    capture = {
        "observation_id": observation_id,
        "timestamp_s": pose["timestamp_ms"] / 1000.0,
        "calibration_id": pose["calibration_id"],
        "frame_id": pose["frame_id"],
        "source": "posebridge_request_rgb",
        "pose_request_id": pose["request_id"],
        **artifact,
    }
    atomic_json(backend.work / "observations" / observation_id / "observation.json", capture)
    return capture


def read_pose_frame(controller, operation, capture):
    """Recognize pips only on the saved opening frame, including retries."""
    from atomic.common import call

    backend = controller.backend
    observation_id = capture["observation_id"]
    if not hasattr(backend, "captured_images"):
        backend.captured_images = {}
    backend.captured_images[observation_id] = {"captured_at": time.monotonic(), "data": capture}
    try:
        return call(
            controller,
            operation + "-read",
            "perception.recognize_dice",
            {"observation_id": observation_id, "include_annotated": True},
        )["data"]
    finally:
        backend.captured_images.pop(observation_id, None)


def wait_until(backend, due):
    """Keep ROS and cancellation responsive while waiting for the next poll."""
    from bright2.contracts import Cancelled

    while time.monotonic() < due:
        if backend.cancel.is_set():
            raise Cancelled("Case 5 观测已取消")
        backend.tick(cache_state=False)
    if backend.cancel.is_set():
        raise Cancelled("Case 5 观测已取消")


def read_and_locate(controller, operation, roll_number, total, *, pose, capture):
    """Score the fixed opening image after the shared Codex fallback, when needed."""
    from atomic.common import StepFailed
    from atomic.reveal_and_read_dice.scored_die import locate_scored_die
    from bright2.contracts import Cancelled, CapabilityError
    from case6 import select_white_die

    after_read_action = "按累计点数决定继续或收尾"
    records = []
    due = time.monotonic()
    for attempt in count(1):
        wait_until(controller.backend, due)
        due = time.monotonic() + POLL_INTERVAL_S
        request = f"{operation}-roll{roll_number:02d}-read{attempt}"
        data = {}
        selected = None
        selection = None
        score_source = None
        recognized = False
        error = None
        try:
            report_action(controller, "读取已保存的开盅画面", after_read_action, dice_value=None)
            data = read_pose_frame(controller, request, capture)
            recognized = True
            if pose is None:
                bbox = data["dice"][0].get("bbox_xyxy") if len(data["dice"]) == 1 else None
                pose = locate_scored_die(controller, request + "-white", capture["observation_id"], bbox=bbox)
            selected, selection = select_white_die(data["dice"], pose["center_pixel"])
            if selected is not None:
                score_source = selected.get("recognition_source", "dice_service_8094")
        except Cancelled:
            raise
        except StepFailed as exc:
            error = exc.reply.get("error") or {"message": "白骰定位或读点未完成"}
        except CapabilityError as exc:
            error = {"code": exc.code, "message": str(exc)}
        if selected is not None:
            outcome = "value_accepted"
            selection = dict(selection, score_source=score_source, score_value=selected["value"])
            decision, _ = case3.decide_after_roll(total + selected["value"])
            next_action = ("落盅松爪并复位，等待 5 秒后连续检测骰盅位置"
                           if decision == "continue" else "立即结束，保持当前持盅姿态")
        elif recognized:
            outcome = "unreadable"
            error = error or {
                "code": "OPENING_DIE_UNREADABLE",
                "message": "保存的开盅画面经点数服务及其兜底流程后，仍未提供能唯一关联白骰的点数，不再重复识别同一张图。",
            }
            next_action = "开盅画面缺少可用的白骰点数，保留记录并结束任务"
        else:
            outcome = "uncertain"
            next_action = "重试已保存的开盅画面读点"
        record = {
            "attempt": attempt,
            "request_id": request,
            "outcome": outcome,
            "score_source": score_source,
            "white_pose": pose,
            "selection": selection,
            "error": error,
            "data": {key: value for key, value in data.items() if key != "annotated_image_base64"},
        }
        records.append(record)
        if controller.publish:
            controller.publish({
                "step": "case5.read_white_die",
                "phase": "observed" if selected is not None else "unknown",
                "request": request,
                "roll_number": roll_number,
                "read_attempt": record,
                "score_observation_id": capture["observation_id"],
                "dice_value_source": score_source,
                "dice_value": selected["value"] if selected is not None else None,
                "cumulative_total": total + selected["value"] if selected is not None else total,
                "error": error,
                "next_action": next_action,
            })
        if selected is not None:
            score_label = "Codex 兜底点数" if score_source == "codex" else "点数"
            print(
                f"[{operation}] 第 {roll_number} 次投掷采用开盅画面白骰{score_label} {selected['value']}；"
                f"点数已固定，{next_action}。",
                file=sys.stderr,
                flush=True,
            )
            return selected["value"], pose, records, due
        if recognized:
            raise CapabilityError(error["code"], error["message"])



def move_linear(controller, operation, arm, delta):
    """Execute the requested translation without a Case-level arrival check."""
    from atomic.common import execute_plan, plan_linear

    planned = plan_linear(
        controller, operation + "-plan", arm, controller.backend.calibration_id, delta,
    )["data"]
    return execute_plan(controller, operation, planned["plan_id"], execute=True)["data"]


def seat_cup(controller, operation, arm, plane):
    """Place the cup at table height while leaving rotation about its axis free."""
    import numpy as np
    from atomic.common import call, execute_plan
    from bright2.core.motion import cover

    backend = controller.backend
    kin, tcp = backend.models[arm]
    state = backend.current()
    current = backend.base_arm @ kin.fk([state[name] for name in kin.names]) @ tcp
    to_side = np.eye(4) if backend.tcp_to_side_grasp is None else np.asarray(backend.tcp_to_side_grasp)
    origin = backend.grasp_origin_offset_m
    offset = 0.0 if origin is None else cover.HALF_HEIGHT - origin
    side_pose = current @ to_side
    rim_height, _, _ = cover.rim_heights(side_pose, tcp[:3, :3], plane, offset)
    target_center, _, _ = cover.cup_geometry(side_pose, tcp[:3, :3], offset)
    target_center[2] -= float(rim_height)
    planned = call(controller, operation + "-plan", "motion.plan_replace_cup", {
        "arm": arm,
        "target_cup_center_base_m": target_center.tolist(),
    })["data"]
    return execute_plan(controller, operation, planned["plan_id"], execute=True)["data"]


def reset_arm(controller, operation, arm):
    """Return only the released arm to its recorded task-start joint positions."""
    from bright2.contracts import atomic_json, result
    from bright2.core.motion.shake_setup import plan_joint_goal

    backend = controller.backend
    start = backend.current()
    kin, _ = backend.models[arm]
    goal = {name: controller.case5_start_joints[name] for name in kin.names}
    report_action(controller, "规划当前手臂复位", "返回任务开始时的手臂位置")
    trajectory, _, end, summary = plan_joint_goal(
        backend.robot, backend.models, backend.base_arm, start, arm, goal,
    )
    controller.engine.plans.clear()
    controller.engine.revision += 1
    report_action(controller, "当前手臂复位", "复位完成")
    backend.enable(start, mode=29)
    backend.robot.execute(
        trajectory, start, {name: end[name] for name in goal}, verify_final_joints=False,
    )
    data = {"arm": arm, "target_joints": goal, "summary": summary, "motion_complete": True}
    atomic_json(
        backend.work / "requests" / (operation + ".json"),
        result({"request_id": operation, "capability": "case5.reset_arm"},
               "succeeded", executed=True, data=data),
    )
    return data


def release_and_reset(controller, job, operation, arm):
    from atomic.grasp_cup.actions import set_gripper

    backend = controller.backend
    report_action(controller, "松爪放下骰盅", "夹爪上抬离开骰盅")
    opened = set_gripper(
        controller, operation + "-open", arm, "open", execute=True, open_feedback_only=True,
    )["data"]
    backend.held_close_position = None
    backend.grasp_origin_offset_m = None
    backend.tcp_to_side_grasp = None
    backend.cover_table = None
    controller.grasp_origin_offset_m = None
    controller.tcp_to_side_grasp = None
    report_action(controller, "夹爪上抬离开骰盅", "当前手臂复位")
    retreat = move_linear(controller, operation + "-retreat", arm, [0.0, 0.0, job["lift_height_m"]])
    reset = reset_arm(controller, operation + "-reset", arm)
    return {"open": opened, "retreat": retreat, "reset": reset}


def wait_for_stable_cup(controller, operation):
    """Wait after reset, then compare all pairs in the latest three cup poses."""
    from atomic.common import StepFailed
    from atomic.grasp_cup.actions import locate_cup

    records = []
    window = []
    report_action(controller, "机械臂已复位，等待 5 秒", "连续三次检测骰盅位置",
                  cup_wait_s=CUP_WAIT_S)
    print(f"[{operation}] 机械臂已复位，等待 {CUP_WAIT_S:g} 秒后连续检测骰盅位置。",
          file=sys.stderr, flush=True)
    wait_until(controller.backend, time.monotonic() + CUP_WAIT_S)
    report_action(controller, "连续检测骰盅位置", "最近三次两两偏移均小于 2 cm 后选臂抓盅")
    for poll in count(1):
        wait_until(controller.backend, time.monotonic())
        request = f"{operation}-cup-poll{poll}"
        try:
            pose = locate_cup(controller, request)["data"]
        except StepFailed as exc:
            window.clear()
            record = {"request_id": request, "outcome": "unobserved",
                      "sample_count": 0, "error": exc.reply.get("error")}
            records.append(record)
            if controller.publish:
                controller.publish({"step": "case5.wait_cup_stable", "phase": "unknown",
                                    "pose_poll": record, "current_action": "骰盅暂未定位，重新连续采样",
                                    "next_action": "连续三次检测骰盅位置"})
            continue
        position = list(pose["cup_geometry_frames"]["head_camera"]["position_m"])
        window.append({"observation_id": pose["observation_id"], "position_m": position})
        window = window[-CUP_STABLE_SAMPLES:]
        distances = [math.dist(first["position_m"], second["position_m"])
                     for first, second in combinations(window, 2)]
        stable = len(window) == CUP_STABLE_SAMPLES and all(
            distance < CUP_STABILITY_M for distance in distances
        )
        record = {"request_id": request, "observation_id": pose["observation_id"],
                  "frame": "head_camera", "position_m": position,
                  "window_observations": list(window), "sample_count": len(window),
                  "required_samples": CUP_STABLE_SAMPLES, "pairwise_distances_m": distances,
                  "stability_threshold_m": CUP_STABILITY_M, "stable": stable}
        records.append(record)
        if controller.publish:
            controller.publish({"step": "case5.wait_cup_stable",
                                "phase": "completed" if stable else "observed", "pose_poll": record,
                                "current_action": "骰盅连续三次位置稳定" if stable else "连续检测骰盅位置",
                                "next_action": "按最新骰盅位置选臂抓盅" if stable else "继续采样最近三次位置"})
        offsets_mm = ", ".join(f"{distance * 1000:.1f}" for distance in distances) or "尚无位置对"
        print(f"[{operation}] 骰盅连续采样 {len(window)}/{CUP_STABLE_SAMPLES}，"
              f"两两偏移 [{offsets_mm}] mm，要求全部 < {CUP_STABILITY_M * 1000:g} mm；"
              + ("位置稳定，使用最新观测选臂抓盅。" if stable else "继续检测。"),
              file=sys.stderr, flush=True)
        if stable:
            return pose, records


def grasp_and_cover(controller, job, operation, *, cup, die):
    """Use the latest stable cup pose and the scored frame's die position."""
    from atomic.common import execute_plan
    from atomic.cover_dice.__main__ import cover
    from atomic.grasp_cup.actions import plan_grasp, set_gripper
    from case2 import cover_table_record

    backend = controller.backend
    report_action(controller, "沿用本轮读点原图中的白骰位置", "按最新稳定的骰盅位置选臂")
    job["arm"] = "auto"
    arm = select_task_arm(controller, job, cup=cup, operation=operation)
    frame = arm + "_neutral"
    matrix = cup["object_frames"][frame]["matrix"]
    controller.grasp_origin_offset_m = cup["cup_origin_offset_from_base_m"]
    report_action(controller, "张开新选手臂夹爪", "规划重新抓取骰盅")
    set_gripper(controller, operation + "-open", arm, "open", execute=True, open_feedback_only=True)
    report_action(controller, "规划重新抓取骰盅", "移动到骰盅新位置")
    planned = plan_grasp(
        controller, operation + "-grasp-plan", arm, cup["calibration_id"],
        [row[3] for row in matrix[:3]], [row[2] for row in matrix[:3]],
    )["data"]
    controller.tcp_to_side_grasp = planned["summary"].get("tcp_to_side_grasp")
    report_action(controller, "移动到骰盅新位置", "闭爪抓住骰盅")
    execute_plan(controller, operation + "-grasp", planned["plan_id"], execute=True)
    report_action(controller, "闭爪抓住骰盅", "按新白骰位置罩骰")
    closed = set_gripper(controller, operation + "-close", arm, "close", execute=True)["data"]
    backend.grasp_origin_offset_m = controller.grasp_origin_offset_m
    backend.tcp_to_side_grasp = controller.tcp_to_side_grasp
    backend.held_close_position = closed["feedback"]["position_rad"]
    white_die = {"frame": frame, "position_m": die["object_frames"][frame]["xyz_m"],
                 "calibration_id": die["calibration_id"], "observation_id": die["observation_id"]}
    report_action(controller, "按新白骰位置罩骰", "按累计分数决定继续或收尾")
    covered = cover(controller, operation + "-cover", arm, white_die, stage="case5_regrasp_cover")
    backend.cover_table = cover_table_record(**covered["table"], cover_operation=operation + "-cover")
    return {"arm": arm, "arm_selection": job["arm_selection"], "white_die": white_die,
            "cup_observation_id": cup["observation_id"], "grasp_summary": planned["summary"],
            "close": closed, "cover": covered}


def reveal_read_and_replace(controller, job, operation, arm, calibration_id, roll_number, total):
    if job.get("fast_mode") and roll_number > 1:
        return case3.reveal_read_and_replace(
            controller, job, operation, arm, calibration_id, roll_number, total,
            return_to_start=False,
        )

    from atomic.reveal_and_read_dice.scored_die import capture_scored_frame

    request = f"{operation}-roll{roll_number:02d}"
    plane = list(controller.backend.cover_table["plane"])
    offset_y = (1.0 if arm == "left" else -1.0) * abs(job["lateral_m"])
    report_action(controller, "竖直提起骰盅", "向当前手臂外侧平移骰盅",
                  roll_number=roll_number, dice_value=None, cumulative_total=total)
    lifted = move_linear(controller, request + "-lift", arm, [0.0, 0.0, job["lift_height_m"]])
    report_action(controller, "向当前手臂外侧平移骰盅", "保存开盅画面")
    shifted = move_linear(controller, request + "-side", arm, [0.0, offset_y, 0.0])
    report_action(controller, "保存开盅画面", "读取本轮白骰点数")
    opening_frame = capture_scored_frame(controller, request + "-opening-image")["data"]
    value, first_pose, attempts, _ = read_and_locate(
        controller, operation, roll_number, total, pose=None, capture=opening_frame,
    )
    observed = {
        "dice_value": value, "dice_value_source": attempts[-1]["score_source"],
        "read_complete": True, "read_attempt_count": len(attempts), "read_attempts": attempts,
        "score_observation_id": first_pose["observation_id"], "first_white_pose": first_pose,
        "cover_die_pose": first_pose,
        "roll_arm": arm, "next_arm": arm, "aside_offset_y_m": offset_y,
        "aside_motion": {"lift": lifted, "translate": shifted},
        "cup_replaced": False, "replace_feedback": None,
    }
    decision, decision_reason = case3.decide_after_roll(total + value)
    report_action(controller, "本轮点数与累计已确认",
                  "落盅复位后等待稳定并重新抓盅" if decision == "continue" else None,
                  dice_value=value, cumulative_total=total + value,
                  decision=decision, decision_reason=decision_reason)
    if decision != "continue":
        return observed

    report_action(controller, "下降放盅", "松爪后撤离并复位")
    lowered = seat_cup(controller, request + "-lower", arm, plane)
    released = release_and_reset(controller, job, request + "-aside", arm)

    stable_cup, polls = wait_for_stable_cup(controller, request)
    reacquired = grasp_and_cover(controller, job, request + "-reacquire", cup=stable_cup, die=first_pose)
    return {
        **observed, "next_arm": reacquired["arm"],
        "aside_motion": {"lift": lifted, "translate": shifted, "lower": lowered, **released},
        "cup_wait_s": CUP_WAIT_S, "cup_stable_samples": CUP_STABLE_SAMPLES,
        "cup_stability_threshold_m": CUP_STABILITY_M,
        "stable_cup_pose": stable_cup, "cup_pose_polls": polls,
        "reacquired": reacquired, "white_die": reacquired["white_die"],
        "replace_feedback": reacquired["cover"]["feedback"], "cup_replaced": True,
    }


def finish_reply(request, controller, backend, job, original_cup_center, calibration_id,
                 rolls, total, *, status, stop_reason, extra_checks=None, extra_data=None):
    """Finish from the revealed pose: place the cup aside and reset the active arm."""
    from bright2.contracts import result

    arm = job["arm"]
    operation = job["operation"] + "-finish"
    report_action(controller, "落盅收尾", "松爪并复位")
    lowered = seat_cup(controller, operation + "-lower", arm, backend.cover_table["plane"])
    released = release_and_reset(controller, job, operation, arm)
    report_action(controller, "Case 5 完成", None, cumulative_total=total)
    checks = {"task": "case5_completed" if status == "succeeded" else "case5_incomplete",
              "decision": "stop_above_7_policy_followed" if status == "succeeded" else "stopped_on_unknown_evidence",
              "total": "calculated_from_opening_frames", "cup_release": "command_completed",
              "arm_reset": "motion_completed", **(extra_checks or {})}
    data = {"case": 5, "operation_id": job["operation"], "arm": arm,
            "calibration_id": calibration_id, "target_total": case3.TARGET_TOTAL,
            "forced_continue_max": case3.FORCED_CONTINUE_MAX,
            "policy": case3.POLICY,
            "roll_values": [roll["dice_value"] for roll in rolls], "roll_count": len(rolls),
            "rolls": rolls, "final_total": total, "target_reached": total == case3.TARGET_TOTAL,
            "target_exceeded": total > case3.TARGET_TOTAL,
            "distance_to_target": case3.TARGET_TOTAL - total, "stop_reason": stop_reason,
            "cup_released": True, "cup_held_raised": False,
            "finish_motion": {"lower": lowered, **released}, **(extra_data or {})}
    return result(request, status, executed=True, checks=checks, data=data)


def shake_again(controller, backend, operation, arm, roll_number):
    # The second roll still follows the first roll's release and new grasp.
    if controller.job.get("fast_mode") and roll_number > 2:
        return case3.shake_again(controller, backend, operation, arm, roll_number)

    report_action(controller, "准备移回中轴线", "规划移中、重抓并摇骰",
                  roll_number=roll_number, dice_value=None)
    return case3.shake_covered_die(controller, backend, f"{operation}-roll{roll_number:02d}", arm)


def main(argv=None):
    return case3.main(argv, case_number=5)


if __name__ == "__main__":
    raise SystemExit(main())
