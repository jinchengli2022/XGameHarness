import sys

from atomic.common import arm_stage_args, call, execute_plan, launch, plan_linear
from atomic.grasp_cup.actions import set_gripper
from .actions import plan_two_joint_shake


def shake(controller, operation, arm):
    centered = call(controller, operation+'-center-plan', 'motion.plan_center_cup', {'arm': arm})['data']
    info = centered['summary']
    print(f"[{operation}] 保持罩骰，移中微抬 {info['transfer_lift_m']*1000:g} mm，目标中线 {info['mouth_target_xy_m']} m，随后落盅", file=sys.stderr, flush=True)
    execute_plan(controller, operation+'-center', centered['plan_id'], execute=True)
    opened = set_gripper(controller, operation+'-open', arm, 'open', execute=True, open_feedback_only=True)

    grasp = call(controller, operation+'-regrasp-plan', 'motion.plan_side_regrasp', {'arm': arm})['data']
    angle = grasp['summary']['heading_error_from_forward_deg']
    print(f"[{operation}] 竖直抬高 → {arm} 臂回零 → 原侧向预抓点 → 直线逼近，"
          f"抓握方位距正前方 {abs(angle):.1f}°", file=sys.stderr, flush=True)
    execute_plan(controller, operation+'-regrasp', grasp['plan_id'], execute=True)
    close = set_gripper(controller, operation+'-close', arm, 'close', execute=True)

    print(f"[{operation}] 重抓完成，上抬 {info['shake_gap_m']*1000:g} mm 后开始摇盅", file=sys.stderr, flush=True)
    lift = plan_linear(controller, operation+'-lift-plan', arm, info['calibration_id'],
                       [0., 0., info['shake_gap_m']])['data']
    execute_plan(controller, operation+'-lift', lift['plan_id'], execute=True)
    plan = plan_two_joint_shake(controller, operation+'-plan', arm)['data']
    motion = plan['summary']['motion']
    amplitudes = motion['amplitudes_deg']
    joint1_amplitude = amplitudes[arm + '_arm_joint1']
    joint5_amplitude = amplitudes[arm + '_arm_joint5']
    print(f"[{operation}] {arm} J1 ±{joint1_amplitude:g}°、J5 ±{joint5_amplitude:g}°，"
          f"{motion['cycles']} 周期，巡航 {motion['actual_cruise_frequency_hz']:.3f} Hz，"
          f"J1 延后 {1000*motion['joint1_command_delay_s']:g} ms", file=sys.stderr, flush=True)
    result = execute_plan(controller, operation+'-shake', plan['plan_id'], execute=True)
    return dict(stage='03_shake_cup', status='completed', completion='coupled_shake_completed',
                operation_id=operation, arm=arm, gripper_open_status=opened['data']['gripper_status'],
                regrasp_close_status=close['data']['gripper_status'], feedback=result['data']['feedback'])


def main():
    args = arm_stage_args(description='阶段 3 先微抬骰盅并沿桌面移中落盅，松爪后抬高、单臂回零并侧向重抓，再用 J1、J5 摇盅。',
                          prompt='持盅臂 left 或 right：', prefix='shake', longest_suffix='-regrasp-plan')
    launch('shake_cup', args)


if __name__ == '__main__':
    main()
