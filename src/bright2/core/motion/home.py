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


def prepare_home(robot,solution,xml,diagnostics=None,*,allow_zero_recovery=False):
    import hashlib
    import time
    import xml.etree.ElementTree as ET
    from bright2.core.kinematics import ArmKinematics
    from bright2.core.frames import rigid
    from bright2.core.motion.trajectory import prepare_trajectory, stage_timing

    diagnostics = {} if diagnostics is None else diagnostics
    deadline=time.monotonic()+5
    while not robot.messages["joints"] and time.monotonic()<deadline:robot.spin()
    joints=robot.check_body()
    names={j.get("name") for j in ET.fromstring(xml).findall("joint")}
    joints={n:v for n,v in joints.items() if n in names}
    models={side:(ArmKinematics(xml,side),rigid(solution["pairs"][side]["robot_mapping_candidate"]["T_link6_tcp_assumed"])) for side in ("left","right")}
    goal={n:0. for n in ARM_NAMES}
    planning_start=home_planning_start(joints,models,diagnostics,allow_zero_recovery=allow_zero_recovery)
    for item in diagnostics['recovery']:
        print(f"零位微小越界恢复：{item['joint']}，反馈={item['measured_rad']:.6f} rad，"
              f"限位=[{item['lower_rad']:.6f}, {item['upper_rad']:.6f}]，"
              f"规划器起点={item['boundary_rad']:.6f}；执行轨迹保留真实起点。", flush=True)
    print("规划：从当前位置双臂回 home，保持头部和升降",flush=True)
    diagnostics['stage']='native_planning'
    try:
        source=robot.plan("dual_arm",planning_start,goal)
    except Exception as exc:
        raise RuntimeError(f'home dual_arm planning rejected: {exc}; '
                           'measured start, projected start and joint-limit recovery are recorded in home.json planning; '
                           '-26 indicates invalid start in the observed vendor planner; no motion sent') from exc
    diagnostics['stage']='trajectory_validation'
    metrics={};trajectory=prepare_trajectory(source,joints,goal,models,diagnostics=metrics,
                                            home_start_recovery=diagnostics['recovery'], **stage_timing(robot))
    diagnostics['stage']='validated'
    end=dict(joints);end.update(goal)
    sequence=[{"label":"both_home","start":joints,"goal":end,"trajectory":trajectory,"motion":metrics,
               "home_start_recovery":diagnostics['recovery']}]
    return sequence,None,{"task":"home_only","robot_model_sha256":hashlib.sha256(xml.encode()).hexdigest()}
