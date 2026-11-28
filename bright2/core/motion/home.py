import math

from bright2.core.motion.constants import ARM_NAMES, HOME_BODY

# Project policy, not a vendor calibration tolerance. Only zero-boundary home
# recovery may use it; ordinary planning retains strict limits.
HOME_ZERO_RECOVERY_RAD = .002
HOME_RECOVERY_DRIFT_RAD = .0002


def home_planning_start(joints, models, diagnostics, *, allow_zero_recovery=False):
    """Keep measured feedback and explicitly record a bounded planner projection."""
    planning = dict(joints)
    diagnostics.update(measured_start=dict(joints), planning_start=planning,
                       recovery_limit_rad=HOME_ZERO_RECOVERY_RAD, recovery_enabled=allow_zero_recovery,
                       recovery=[], violations=[], joint_limits={}, stage='start_validation')
    for side in ('left', 'right'):
        model = models[side][0]
        for name, lower, upper in zip(model.names, model.lower, model.upper):
            value = float(joints[name])
            lower, upper = float(lower), float(upper)
            diagnostics['joint_limits'][name] = dict(lower_rad=lower, upper_rad=upper)
            if not all(math.isfinite(v) for v in (value, lower, upper)) or not lower <= 0 <= upper:
                raise ValueError(f'home invalid joint/model: {name}, measured={value}, limits=[{lower}, {upper}]')
            if lower <= value <= upper:
                continue
            boundary = lower if value < lower else upper
            excess = abs(value - boundary)
            item = dict(joint=name, measured_rad=value, lower_rad=lower, upper_rad=upper,
                        boundary_rad=boundary, excess_rad=excess)
            if allow_zero_recovery and boundary == 0. and excess <= HOME_ZERO_RECOVERY_RAD:
                planning[name] = boundary
                diagnostics['recovery'].append(item)
            else:
                diagnostics['violations'].append(item)
    if diagnostics['violations']:
        details = '; '.join(
            f"{v['joint']}: measured={v['measured_rad']:.6f} rad, "
            f"limits=[{v['lower_rad']:.6f}, {v['upper_rad']:.6f}], "
            f"excess={v['excess_rad']:.6f} rad" for v in diagnostics['violations'])
        policy = (f'only zero-boundary recovery <= {HOME_ZERO_RECOVERY_RAD:.6f} rad is allowed'
                  if allow_zero_recovery else 'zero-boundary recovery is not enabled for this entrypoint')
        raise ValueError(f'home start outside limits: {details}; {policy}; no motion sent')
    return planning


def check_home_recovery_start(current, start, recovery):
    """Recheck fresh feedback immediately before submitting a recovery action."""
    if not recovery:
        return
    for name in ARM_NAMES:
        if not math.isfinite(current[name]) or abs(current[name] - start[name]) > HOME_RECOVERY_DRIFT_RAD:
            raise RuntimeError(f'home recovery start drift: {name}, measured={current[name]:.6f}, '
                               f'planned_feedback={start[name]:.6f}, tolerance={HOME_RECOVERY_DRIFT_RAD:.6f} rad; replan required')
    for item in recovery:
        name = item['joint']
        value = current[name]
        # Do not start farther outside the model than the verified recovery curve.
        if not min(item['lower_rad'], start[name]) <= value <= max(item['upper_rad'], start[name]):
            raise RuntimeError(f'home recovery start worsened: {name}, measured={value:.6f}, '
                               f'planned_feedback={start[name]:.6f}; replan required')

def execute_home(robot, stage, event):
    # Retract at the current body pose before moving lift/head.
    event('arms_home')
    robot.home_start_recovery = stage.get('home_start_recovery', [])
    robot.enable_test()
    robot.execute(stage['trajectory'], stage['start'], stage['goal'])
    robot.idle()
    event('lift_home')
    robot.move_lift()
    event('head_home')
    robot.move_head()
    robot.idle()
    return robot.wait_body(HOME_BODY, {})
