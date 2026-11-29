"""Run the reference J1/J5 trajectory through the foreground held-gripper controller."""
import sys
import numpy as np
from bright2.adapters.ex001.held_shake import Feedback
from bright2.adapters.ex001.gripper import record_gripper_age, record_gripper_drift
from bright2.core.motion import two_joint_shake as reference
from bright2.core.motion.cover import rim_heights


def check_gripper(backend, diagnostics=None):
    grip = backend.gripper
    states = backend.robot.controllers()
    status = states.get(grip.controller)
    reading = grip.state()
    reference = getattr(backend, 'held_close_position', None)
    if diagnostics is not None:
        record_gripper_age(diagnostics, reading)
        if reference is not None:
            diagnostics['delta_from_held_close_rad'] = reading['position_rad'] - reference
    return status


def resume_gripper(backend, plan, event):
    """Send the close target when reactivating the gripper before arm motion."""
    state = check_gripper(backend, event)
    if state == 'active' and not plan.get('resume_gripper'):
        return
    grip = backend.gripper
    print(f'{grip.controller} 执行闭爪命令，当前机械臂保持原位。', file=sys.stderr, flush=True)
    report = {}
    event['gripper_resume'] = report
    grip.execute('c', report)
    record_gripper_drift(report, grip.state(), plan['gripper_start'])
    check_gripper(backend, report)
    from bright2.core.motion.arm import start_drift
    report['arm_start_drift'] = start_drift(backend.current(), plan['start'])


def rim_range(samples):
    """Combine sampled low/high rim estimates for the motion record."""
    low = high = None
    for bottom, top in samples:
        low = bottom if low is None else min(low, bottom)
        high = top if high is None else max(high, top)
    return [low, high] if low is not None else None


def execute(backend, plan, event):
    arm, robot = plan['arm'], backend.robot
    start, summary = plan['start'], plan['summary']
    check_gripper(backend, event)
    moving = reference.moving_names(arm)
    observer = Feedback(robot, backend.gripper, start, moving)
    plane = summary.get('table_plane')
    to_side = np.asarray(summary.get('tcp_to_side_grasp', np.eye(4)))
    kin, tcp = backend.models[arm]
    def monitor(state):
        previous_stamp = observer.last_stamp
        observer(state)
        if plane is not None and observer.last_stamp != previous_stamp:
            pose = backend.base_arm @ kin.fk([state[n] for n in kin.names]) @ tcp
            observer.samples[-1]['rim_height_range_m'] = list(rim_heights(
                pose @ to_side, tcp[:3,:3], plane, summary['grasp_to_center_m'])[:2])
    event['shake_drift'] = observer.drift
    robot.motion_observer = monitor
    try:
        robot.execute(plan['trajectory'], start, {n: start[n] for n in moving}, verify_final_joints=False)
        robot.spin()
        monitor(robot.state())
        feedback = reference.assess(observer.samples, start, arm)
        if plane is not None:
            feedback['rim_height_range_m'] = rim_range(s['rim_height_range_m'] for s in observer.samples)
        feedback.update(observer.drift)
        feedback['cycles_and_return_observed'] = reference.complete(feedback, arm, summary['motion']['cycles'])
        feedback['completion_source'] = 'trajectory_controller'
        event['feedback'] = feedback
    finally:
        robot.motion_observer = None
        event['motion_samples'] = observer.samples
