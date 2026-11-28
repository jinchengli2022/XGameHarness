import sys
from atomic.common import arm_stage_args, execute_plan, launch
from .actions import plan_cover


def cover(controller, operation, arm, white_die):
    calibration = white_die['calibration_id']
    plan = plan_cover(controller, operation+'-plan', arm, white_die['position_m'], calibration)['data']
    info = plan['summary']
    print(f"[{operation}] 白骰 base_link {info['die_base_m']} m，抛物线拱高 {1000*info['arc_rise_m']:g} mm，目标杯沿间隙 {1000*info['rim_gap_m']:g} mm", file=sys.stderr, flush=True)
    result = execute_plan(controller, operation+'-cover', plan['plan_id'], execute=True)
    return dict(stage='02_cover_dice', status='completed', completion='cover_motion_completed',
                operation_id=operation, arm=arm, observation_id=white_die['observation_id'], feedback=result['data']['feedback'],
                table=dict(plane=info['table_plane'], die_base_m=info['die_base_m'], calibration_id=calibration))


def main():
    args = arm_stage_args(description='阶段 2 使用阶段 1 的白骰位置，持盅沿抛物线罩骰。', prompt='持盅臂 left 或 right：',
                          prefix='cover', longest_suffix='-cover')
    launch('cover_dice', args)


if __name__ == '__main__':
    main()
