import sys
from atomic.common import arm_stage_args, execute_plan, launch
from .actions import plan_cover


def cover(controller, operation, arm, white_die, *, stage="02_cover_dice"):
    calibration = white_die['calibration_id']
    plan = plan_cover(controller, operation+'-plan', arm, white_die['position_m'], calibration,
                      lift_height_m=controller.job.get('lift_height_m', .10))['data']
    info = plan['summary']
    print(f"[{operation}] 白骰 base_link {info['die_base_m']} m，"
          f"罩骰策略 {info['cover_strategy']}，平移 {1000*info['transfer_distance_m']:g} mm，"
          f"杯口位置与杯轴方向求解，绕杯轴自由旋转，"
          f"关键目标 {info['planned_segment_count']} 个，抬升 {1000*info['cover_lift_height_m']:g} mm，"
          f"目标杯沿间隙 {1000*info['rim_gap_m']:g} mm", file=sys.stderr, flush=True)
    result = execute_plan(controller, operation+'-cover', plan['plan_id'], execute=True)
    return dict(stage=stage, status='completed', completion='cover_motion_completed',
                operation_id=operation, arm=arm, observation_id=white_die['observation_id'], feedback=result['data']['feedback'],
                table=dict(plane=info['table_plane'], die_base_m=info['die_base_m'], calibration_id=calibration))


def main():
    args = arm_stage_args(description='阶段 2 使用阶段 1 的白骰位置，按抬起、骰子上方、罩骰三个目标规划，绕杯轴自由旋转。', prompt='持盅臂 left 或 right：',
                          prefix='cover', longest_suffix='-cover')
    launch('cover_dice', args)


if __name__ == '__main__':
    main()
