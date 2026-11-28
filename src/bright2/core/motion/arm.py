from bright2.core.interfaces import ArmPlanner
from concurrent.futures import ThreadPoolExecutor
import math
import time
import numpy as np
from scipy.interpolate import BPoly
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from bright2.core.frames import xyzrpy_from_pose
from bright2.core.motion.constants import ARM_NAMES, require_arm
from bright2.core.motion.trajectory import prepare_trajectory, stage_timing
from bright2.core.motion.constants import TCP_TARGET_TOLERANCE_M
from bright2.core.motion.constants import TCP_MAX_ORIENTATION_CHANGE_DEG
from bright2.core.motion.trajectory import arrays
import bright2.core.motion.shake as wrist_shake
import bright2.core.motion.orientation as target_orientation

TRANSLATION_KEYS = {'w': (0, 1), 's': (0, -1), 'a': (1, 1),
                    'd': (1, -1), 'r': (2, 1), 'f': (2, -1)}


JOINT_KEYS = {'[': -1, ']': 1}


def validate_steps(step_mm, joint_deg):
    if not math.isfinite(step_mm) or not 1 <= step_mm <= 10:
        raise ValueError('step-mm must be 1..10')
    if not math.isfinite(joint_deg) or not .2 <= joint_deg <= 2:
        raise ValueError('joint-deg must be 0.2..2')


def validate_absolute_target(values):
    if values is None: return None
    point = np.asarray(values, dtype=float)
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError('neutral 目标必须是三个有限的米数')
    return point


def make_absolute_goal(models, base_arm, start, values, orientation='auto', shake_amplitude=None, *, arm='left', opening_direction=None):
    """Explicit selected-arm neutral TCP point; never interpret it as head/base/link6."""
    point = validate_absolute_target(values)
    if point is None: raise ValueError('未设置 neutral TCP 目标 X Y Z')
    kin, tcp = models[require_arm(arm)]; q = np.array([start[n] for n in kin.names])
    reference = base_arm @ kin.fk(q) @ tcp
    desired = reference.copy()
    desired[:3, 3] = (base_arm @ kin.zero @ np.r_[point, 1.])[:3]
    if orientation == 'cup':
        angles, quality = target_orientation.solve(kin, tcp, base_arm, point, q, None,
                                                  cup=True, opening_direction=opening_direction)
        quality['heading_frame'] = 'base_link'
        quality['arm_origin_frame'] = arm+'_arm_base_link'
        desired[:3, :3] = np.array(quality['desired_tcp_base'])[:3, :3]
        orientation_tolerance = target_orientation.ARRIVAL_ORIENTATION_TOLERANCE_DEG
    elif orientation == 'auto':
        amplitude = wrist_shake.DEFAULT_AMPLITUDE_DEG if shake_amplitude is None else shake_amplitude
        angles, quality = target_orientation.solve(kin, tcp, base_arm, point, q, amplitude)
        desired[:3, :3] = np.array(quality['desired_tcp_base'])[:3, :3]
        orientation_tolerance = target_orientation.ARRIVAL_ORIENTATION_TOLERANCE_DEG
    elif orientation == 'keep':
        angles, quality = kin.inverse_tcp(point, tcp, q, TCP_MAX_ORIENTATION_CHANGE_DEG)
        orientation_tolerance = TCP_MAX_ORIENTATION_CHANGE_DEG
    else:
        raise ValueError('target-orientation 必须是 cup、auto 或 keep')
    goal = dict(zip(kin.names, angles.tolist()))
    return goal, {'kind': 'absolute_target', 'arm': arm, 'frame': arm+'_neutral', 'target_point': 'TCP center',
                  'input_xyz_m': point.tolist(), 'offset_m': [0., 0., 0.],
                  'start_tcp_base': reference.tolist(), 'target_tcp_base': desired.tolist(),
                  'ik_endpoint_tcp_base': (base_arm @ kin.fk(angles) @ tcp).tolist(), 'ik': quality,
                  'distance_m': float(np.linalg.norm(desired[:3, 3] - reference[:3, 3])),
                  'orientation_policy': orientation,
                  'target_rpy_base_deg': np.degrees(xyzrpy_from_pose(desired)[3:]).tolist(),
                  'orientation_change_deg': math.degrees(float(Rotation.from_matrix(reference[:3, :3].T @ desired[:3, :3]).magnitude())),
                  'arrival_axis_tilt_limit_deg': wrist_shake.WRIST_AXIS_TILT_LIMIT_DEG if orientation == 'auto' else None,
                  'arrival_tcp_tolerance_m': TCP_TARGET_TOLERANCE_M,
                  'arrival_orientation_limit_deg': orientation_tolerance}


def plan_absolute_target(robot: ArmPlanner, models, base_arm, state, values, orientation='auto', shake_amplitude=None, *, arm='left', opening_direction=None):
    goal, info = checked_compute(robot, lambda: make_absolute_goal(models, base_arm, state, values, orientation,
        shake_amplitude, arm=arm, opening_direction=opening_direction))
    source = robot.plan(require_arm(arm)+'_arm', state, goal)
    metrics = {}
    trajectory = checked_compute(robot, lambda: prepare_trajectory(source, state, goal, models,
        **stage_timing(robot), max_tcp_speed=.02, max_joint_speed=.10, diagnostics=metrics))
    if metrics['duration_s'] > 120. and getattr(robot, 'stage_joint_limits', None) is None:
        raise ValueError('绝对目标轨迹超过 120 秒，拒绝执行')
    end = dict(state); end.update(goal)
    return trajectory, goal, end, dict(info, motion=metrics)


def start_drift(current, start):
    deltas = {name: current[name] - start[name] for name in ARM_NAMES}
    return {'joint_delta_rad': deltas, 'max_abs_delta_rad': max(map(abs, deltas.values()))}


def make_goal(models, base_arm, start, key, joint, step_mm, joint_deg, *, arm='left'):
    """Local IK only: no distant solution branch for a small Cartesian jog."""
    validate_steps(step_mm, joint_deg)
    if joint not in range(1, 7):
        raise ValueError('joint must be 1..6')
    kin, tcp = models[require_arm(arm)]
    q = np.array([start[n] for n in kin.names])
    reference = kin.fk(q) @ tcp
    info = {'arm': arm, 'key': key, 'joint': joint, 'start_tcp_base': (base_arm @ reference).tolist()}
    if key in JOINT_KEYS:
        target = q.copy(); target[joint - 1] += JOINT_KEYS[key] * math.radians(joint_deg)
        info['kind'] = 'joint'
    elif key in TRANSLATION_KEYS:
        axis, direction = TRANSLATION_KEYS[key]
        delta = np.zeros(3); delta[axis] = direction * step_mm / 1000
        desired = reference.copy(); desired[:3, 3] += base_arm[:3, :3].T @ delta
        lower = np.maximum(kin.lower, q - .10)
        upper = np.minimum(kin.upper, q + .10)
        if np.any(upper - lower < 1e-8):
            raise ValueError('当前位置没有局部逆解空间')
        def residual(values):
            pose = kin.fk(values) @ tcp
            return np.r_[100 * (pose[:3, 3] - desired[:3, 3]),
                         Rotation.from_matrix(desired[:3, :3].T @ pose[:3, :3]).as_rotvec()]
        answer = least_squares(residual, np.clip(q, lower + 1e-9, upper - 1e-9),
                               bounds=(lower, upper), max_nfev=150,
                               ftol=1e-10, xtol=1e-10, gtol=1e-10)
        target = answer.x; actual = kin.fk(target) @ tcp
        error = float(np.linalg.norm(actual[:3, 3] - desired[:3, 3]))
        angle = float(Rotation.from_matrix(reference[:3, :3].T @ actual[:3, :3]).magnitude())
        if error > min(.0005, step_mm / 1000 * .1) or angle > math.radians(.5):
            raise ValueError(f'局部逆解不满足平移/朝向要求（{error*1000:.2f} mm / {math.degrees(angle):.2f}°）；可换方向或单关节微调')
        info.update(kind='translation', displacement_base_m=delta.tolist(), ik_error_m=error,
                    ik_orientation_deg=math.degrees(angle))
    else:
        raise ValueError('unsupported motion key')
    if np.any(target < kin.lower) or np.any(target > kin.upper) or not np.isfinite(target).all():
        raise ValueError('目标超出关节限位')
    info['target_tcp_base'] = (base_arm @ kin.fk(target) @ tcp).tolist()
    goal = dict(zip(kin.names, target.tolist())) if key in TRANSLATION_KEYS else {kin.names[joint - 1]: float(target[joint - 1])}
    return goal, info


def inspect_jog(trajectory, models, base_arm, start, info):
    t, q, v, a = arrays(trajectory)
    if t[-1] > 5.:
        raise ValueError('单步规划超过 5 秒；拒绝长时间点动')
    curve = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1))
    initial = np.array([start[n] for n in ARM_NAMES])
    if np.max(abs(curve.c - initial)) > .105:
        raise ValueError('规划绕行超过单步关节范围，拒绝执行')
    kin, tcp = models[require_arm(info.get('arm', 'left'))]
    reference = np.array(info['start_tcp_base'])
    target = np.array(info['target_tcp_base'])
    # Bound each interval to <= 0.005 rad of possible travel; sample TCP path.
    velocity = curve.derivative()
    for i, (lo, hi) in enumerate(zip(t, t[1:])):
        count = max(10, math.ceil(float(np.max(abs(velocity.c[:, i]))) * (hi-lo) / .005))
        if count > 10000:
            raise ValueError('规划采样范围过大')
        for values in curve(np.linspace(lo, hi, count+1)):
            pose = base_arm @ kin.fk(values[[ARM_NAMES.index(n) for n in kin.names]]) @ tcp
            if info['kind'] == 'translation':
                delta = np.array(info['displacement_base_m']); length = np.linalg.norm(delta)
                change = pose[:3, 3] - reference[:3, 3]
                along = float(change @ (delta / length))
                transverse = float(np.linalg.norm(change - along * delta / length))
                angle = float(Rotation.from_matrix(reference[:3, :3].T @ pose[:3, :3]).magnitude())
                if transverse > .001 or not -.0005 <= along <= length + .0005 or angle > math.radians(.75):
                    raise ValueError('规划路径偏离小步直线/保持朝向要求')
            elif np.linalg.norm(pose[:3, 3] - reference[:3, 3]) > .025:
                raise ValueError('单关节点动造成 TCP 位移超过 25 mm；减小 joint-deg')
    if info['kind'] == 'translation' and np.linalg.norm(target[:3, 3] - reference[:3, 3]) < .0005:
        raise ValueError('规划没有产生有效位移')


def checked_compute(robot, function):
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(function)
        while not future.done():
            robot.spin()
        return future.result()


class ArrivalNotReached(RuntimeError):
    def __init__(self, feedback):
        self.feedback = feedback
        if not feedback.get('latest'):
            super().__init__('动作结束但小步到位反馈未确认：没有有效采样；停止，不自动补步')
            return
        latest = feedback['latest']; limits = feedback['limits']
        if feedback['kind'] in ('translation', 'absolute_target'):
            reason = (f"TCP 误差 {latest['tcp_error_m']*1000:.2f} mm（允许 {limits['tcp_error_m']*1000:.2f} mm），"
                      f"朝向误差 {latest['orientation_error_deg']:.2f}°（允许 {limits['orientation_error_deg']:.2f}°）")
        else:
            reason = (f"关节误差 {math.degrees(latest['joint_error_rad']):.2f}°"
                      f"（允许 {math.degrees(limits['joint_error_rad']):.2f}°）")
        super().__init__('动作结束但小步到位反馈未确认：' + reason +
                         f"；最大关节偏差 {latest['worst_joint']} {math.degrees(latest['joint_error_rad']):.2f}°。停止，不自动补步")


def arrival_sample(models, base_arm, goal, info, state):
    kin, tcp = models[require_arm(info.get('arm', 'left'))]; target = np.array(info['target_tcp_base'])
    actual = base_arm @ kin.fk([state[n] for n in kin.names]) @ tcp
    error_vector = actual[:3, 3] - target[:3, 3]
    joint_errors = {n: float(state[n] - goal[n]) for n in goal}
    worst = max(joint_errors, key=lambda n: abs(joint_errors[n]))
    return {'joints': dict(state), 'tcp_base_xyz_m': actual[:3, 3].tolist(),
            'tcp_error_m': float(np.linalg.norm(error_vector)), 'tcp_error_base_m': error_vector.tolist(),
            'observed_delta_base_m': (actual[:3, 3] - np.array(info['start_tcp_base'])[:3, 3]).tolist(),
            'orientation_error_deg': math.degrees(float(Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3]).magnitude())),
            'joint_error_rad': abs(joint_errors[worst]), 'worst_joint': worst,
            'joint_errors_rad': joint_errors}


def wait_arrival(robot, models, base_arm, goal, info, step_mm, joint_deg):
    limits = {'tcp_error_m': min(.002, step_mm / 1000 * .4), 'orientation_error_deg': 1.,
              'joint_error_rad': math.radians(joint_deg * .4), 'timeout_s': 3., 'stable_s': .2}
    if info['kind'] == 'absolute_target':
        limits.update(tcp_error_m=info.get('arrival_tcp_tolerance_m', TCP_TARGET_TOLERANCE_M),
                      orientation_error_deg=info.get('arrival_orientation_limit_deg', TCP_MAX_ORIENTATION_CHANGE_DEG))
        if info.get('arrival_axis_tilt_limit_deg') is not None:
            limits['axis_tilt_deg'] = info['arrival_axis_tilt_limit_deg']
    feedback = {'kind': info['kind'], 'limits': limits, 'latest': None, 'samples': [],
                'measurement': 'joint feedback FK before idle; not external physical measurement'}
    began = time.monotonic(); stable = None; last_saved = -1.
    while time.monotonic() - began < limits['timeout_s']:
        robot.spin(); state = robot.check_body()
        sample = arrival_sample(models, base_arm, goal, info, state)
        axis_limit = info.get('arrival_axis_tilt_limit_deg')
        if axis_limit is not None:
            kin = models[require_arm(info.get('arm', 'left'))][0]
            axis = target_orientation.axis_direction(kin, base_arm, np.array([state[n] for n in kin.names]))
            sample['axis_tilt_deg'] = math.degrees(math.acos(float(np.clip(abs(axis[2]), 0., 1.))))
        now = time.monotonic(); sample['elapsed_s'] = now - began
        feedback['latest'] = sample
        # Keep bounded, timestamped pre-idle evidence even when arrival fails.
        if sample['elapsed_s'] - last_saved >= .05:
            feedback['samples'].append(sample); last_saved = sample['elapsed_s']
        reached = ((sample['tcp_error_m'] <= limits['tcp_error_m'] and
                    sample['orientation_error_deg'] <= limits['orientation_error_deg'])
                   if info['kind'] in ('translation', 'absolute_target') else sample['joint_error_rad'] <= limits['joint_error_rad'])
        if axis_limit is not None: reached = reached and sample['axis_tilt_deg'] <= axis_limit
        if reached:
            if stable is None: stable = now
            if now - stable >= limits['stable_s']:
                return dict(sample, arrival=feedback)
        else:
            stable = None
    raise ArrivalNotReached(feedback)


def plan_step(robot: ArmPlanner, models, base_arm, state, key, joint, args, *, arm='left'):
    goal, info = checked_compute(robot, lambda: make_goal(models, base_arm, state, key, joint, args.step_mm, args.joint_deg, arm=arm))
    source = robot.plan(require_arm(arm)+'_arm', state, goal)
    metrics = {}
    trajectory = checked_compute(robot, lambda: prepare_trajectory(source, state, goal, models,
        **stage_timing(robot), max_tcp_speed=.02, max_joint_speed=.10, diagnostics=metrics))
    checked_compute(robot, lambda: inspect_jog(trajectory, models, base_arm, state, info))
    end = dict(state); end.update(goal)
    return trajectory, goal, end, dict(info, motion=metrics)
