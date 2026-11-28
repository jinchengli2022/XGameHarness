"""task capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'speech.announce',
  'description': '播报已确认的本轮及总分',
  'implementation': 'not_implemented',
  'effect': 'state',
  'handler': 'placeholder',
  'input_schema': {'type': 'object',
                   'properties': {'episode_id': {'type': 'string',
                                                 'pattern': '[A-Za-z0-9][A-Za-z0-9_-]{0,79}'},
                                  'roll_id': {'type': 'string',
                                              'pattern': '[A-Za-z0-9][A-Za-z0-9_-]{0,79}'}},
                   'required': ['episode_id', 'roll_id'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': '',
  'success_checks': [],
  'limitations': ['未接通任务账本和播报'],
  'validation': 'not_implemented'},
 {'name': 'task.recover',
  'description': '从业务检查点核对现场后恢复',
  'implementation': 'not_implemented',
  'effect': 'state',
  'handler': 'placeholder',
  'input_schema': {'type': 'object',
                   'properties': {'episode_id': {'type': 'string',
                                                 'pattern': '[A-Za-z0-9][A-Za-z0-9_-]{0,79}'}},
                   'required': ['episode_id'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': '',
  'success_checks': [],
  'limitations': ['会话请求查询不等于游戏恢复'],
  'validation': 'not_implemented'}]

from bright2.contracts import ID, SHA, BOOL, MATRIX, POINT, obj, enum, capability


def bounded(lo, hi):
    return {'type': 'number', 'minimum': lo, 'maximum': hi}


PROFILE_SCHEMA = obj({
    'T_cup_tcp': MATRIX, 'mouth_center_cup_m': POINT, 'opening_axis_cup': POINT, 'die_center_die_m': POINT,
    'pregrasp_offset_neutral_m': POINT,
    'cup_inner_radius_m': bounded(.025, .06), 'cup_outer_radius_m': bounded(.026, .075),
    'cup_inner_height_m': bounded(.04, .15), 'die_size_m': bounded(.012, .025),
    'tool_radius_m': bounded(.015, .10), 'lift_m': bounded(.04, .20),
    'margin_m': bounded(.003, .015), 'position_uncertainty_m': bounded(.001, .008),
}, ['T_cup_tcp', 'mouth_center_cup_m', 'opening_axis_cup', 'die_center_die_m', 'pregrasp_offset_neutral_m',
    'cup_inner_radius_m', 'cup_outer_radius_m', 'cup_inner_height_m', 'die_size_m',
    'tool_radius_m', 'lift_m', 'margin_m', 'position_uncertainty_m'])

TASK_ID = obj({'task_id': ID}, ['task_id'])
PLAN_INPUT = obj({'task_id': ID, 'operator': ID, 'scene_unchanged': BOOL}, ['task_id', 'operator', 'scene_unchanged'])
CONFIRM_INPUT = obj({'task_id': ID, 'step': ID, 'operator': ID, 'check': ID, 'passed': BOOL},
                    ['task_id', 'step', 'operator', 'check', 'passed'])
_LIMITS = ['operator-supervised Case 1 only; no autonomous grasp/contact detection',
           'no automatic recovery/replay or motion batching; physical acceptance pending']
CAPABILITIES += [
    capability('task.case1.start', '建立只执行 Case 1 的逐步任务与不可变几何记录', 'state',
        obj({'calibration_id': SHA, 'horizontal_support_confirmed': BOOL, 'cup_observation_id': ID, 'die_observation_id': ID,
             'profile': PROFILE_SCHEMA, 'operator': ID, 'scene_confirmed': BOOL, 'hands_empty': BOOL},
            ['calibration_id', 'horizontal_support_confirmed', 'cup_observation_id', 'die_observation_id', 'profile', 'operator', 'scene_confirmed', 'hands_empty']),
        source='capabilities.task.start_case1', checks=['fresh same-session poses', 'measured geometry/clearances',
              'explicit common level support and empty-hand declarations; no hardware effects'], limitations=_LIMITS),
    capability('task.case1.status', '读取 Case 1 阶段、证据和下一步', 'read', TASK_ID,
        source='capabilities.task.status', checks=['session-local persisted checkpoint'], limitations=_LIMITS),
    capability('task.case1.preview', '只读预检完整 Case 1 路径；不产生可执行计划', 'read', PLAN_INPUT,
        source='capabilities.task.preview', checks=['all nine arm segments plan successfully before first motion',
            'native planning and full sampled spline checks; current arm unchanged'], limitations=_LIMITS),
    capability('task.case1.plan', '只规划下一个 Case 1 原子操作，不执行', 'plan', PLAN_INPUT,
        source='capabilities.task.plan', checks=['previous operator checkpoint', 'fresh scene attestation',
            'one-use plan; native planner and constrained spline checks'], limitations=_LIMITS),
    capability('task.case1.execute', '执行一个已检查的 Case 1 计划，等待人工验收', 'motion',
        obj({'plan_id': ID}, ['plan_id']), source='capabilities.task.execute',
        checks=['single-use session plan', 'fresh start/gripper state', 'live FK path and hold monitoring'], limitations=_LIMITS),
    capability('task.case1.confirm', '记录现场人员对当前步骤的通过或失败确认', 'state', CONFIRM_INPUT,
        source='capabilities.task.confirm', checks=['exact current step/check', 'post-action image and stable feedback',
            'negative result blocks the task'], limitations=_LIMITS),
]


def object_observation(self, observation_id, expected):
    import time
    from bright2.contracts import CapabilityError
    from bright2.adapters.ex001.observation import check_stationary
    record = getattr(self, 'object_observations', {}).get(observation_id)
    if not record or record['object'] != expected:
        raise CapabilityError('OBSERVATION_NOT_FOUND', 'Use a same-session observation_id for '+expected)
    if time.monotonic() > record['expires']:
        raise CapabilityError('OBSERVATION_EXPIRED', 'Acquire a new object observation; never renew old poses')
    data = record['data']
    if data['calibration_id'] != self.calibration_id or not data['depth_verified']:
        raise CapabilityError('POSE_QUALITY_UNVERIFIED', 'Same calibration and depth accepted pose required')
    self.check_calibration(); self.check_calibrated_body(self.current())
    check_stationary(self.current(), record['initial'])
    return data


def save(self):
    from bright2.contracts import atomic_json
    atomic_json(self.work / self.case1['artifact'], self.case1)


def get_task(self, task_id):
    from bright2.contracts import CapabilityError
    task = getattr(self, 'case1', None)
    if not task or task['task_id'] != task_id:
        raise CapabilityError('TASK_NOT_FOUND', 'Use the Case 1 task_id returned in this session')
    return task


def status(self, args):
    import copy
    return copy.deepcopy(get_task(self, args['task_id']))


def start_case1(self, args):
    import time
    import uuid
    import numpy as np
    from bright2.contracts import CapabilityError
    from bright2.core.motion.case1 import build_geometry, vertical_in_neutral, STEPS
    if getattr(self, 'case1', None): raise CapabilityError('TASK_EXISTS', 'One Case 1 task per session; no restart/replay')
    if not args['scene_confirmed'] or not args['hands_empty'] or self.load_may_be_held:
        raise CapabilityError('SCENE_UNCONFIRMED', 'Confirm empty hands, measured geometry and clear workspace')
    if args['calibration_id'] != self.calibration_id:
        raise CapabilityError('CALIBRATION_MISMATCH', 'Use the current session calibration_id')
    if not args['horizontal_support_confirmed']:
        raise CapabilityError('SUPPORT_UNCONFIRMED', 'Confirm cup and die rest on a common surface parallel to base_link XY')
    identity = getattr(self, 'case1_die', None)
    if not identity or identity['observation_id'] != args['die_observation_id']:
        raise CapabilityError('IDENTITY_UNCONFIRMED', 'Select the white die with an explicit operator check')
    cup = object_observation(self, args['cup_observation_id'], 'dice_cup')
    die = object_observation(self, args['die_observation_id'], 'white_die')
    up = vertical_in_neutral(self.base_arm @ self.models['left'][0].zero)
    geometry = build_geometry(cup['object_frames']['left_neutral']['matrix'],
                              die['object_frames']['left_neutral']['matrix'], args['profile'], up)
    # Conservative tool envelope must already clear the plane before any approach motion.
    kin, tcp = self.models['left']; q = self.current()
    neutral_tcp = np.linalg.inv(kin.zero) @ kin.fk([q[n] for n in kin.names]) @ tcp
    from bright2.core.motion.case1 import check_pose
    check_pose(geometry, neutral_tcp, 'pregrasp')
    task_id = 'case1-'+uuid.uuid4().hex
    self.case1 = {'task_id': task_id, 'case': 1, 'mode': 'operator_supervised', 'state': 'ready', 'index': 0,
        'step': STEPS[0][0], 'required_check': STEPS[0][2], 'geometry': geometry,
        'calibration_id': self.calibration_id, 'cup_observation_id': args['cup_observation_id'],
        'die_observation_id': args['die_observation_id'], 'parking_pose_id': 'parking-'+task_id,
        'created_unix_s': time.time(), 'setup_operator': args['operator'], 'identity': identity, 'horizontal_support_confirmed': True,
        'events': [], 'artifact': 'executions/'+task_id+'/task.json', 'task_success': False,
        'verification_source': 'human_operator_plus_robot_feedback', 'autonomous_task_verified': False}
    save(self)
    return status(self, {'task_id': task_id})


def require_ready(self, args):
    from bright2.contracts import CapabilityError
    task = get_task(self, args['task_id'])
    if task['state'] != 'ready':
        raise CapabilityError('TASK_NOT_READY', 'Current task is '+task['state']+'; inspect its checkpoint')
    if not args['scene_unchanged']:
        task['state'] = 'blocked'; save(self)
        raise CapabilityError('SCENE_CHANGED', 'Stop task and reacquire object poses; task poses cannot be silently reused')
    self.check_calibration(); self.check_calibrated_body(self.current())
    return task


def plan(self, args, *, grasp_only=False):
    import uuid
    import numpy as np
    from bright2.contracts import CapabilityError, atomic_json
    from bright2.core.motion.case1 import STEPS, check_pose
    from bright2.core.motion.cartesian import plan_pose
    from bright2.core.motion.arm import require_same_start
    task = require_ready(self, args); step, executor, check = STEPS[task['index']]
    if not task.get('preflight'):
        raise CapabilityError('PREFLIGHT_REQUIRED', 'Run task.case1.preview successfully before any Case 1 motion')
    if grasp_only and executor != 'cup.grasp': raise CapabilityError('WRONG_STAGE', 'Grasp stages already finished')
    geometry = task['geometry']; start = self.current(); grip = self.gripper.state()['position_rad']
    if task['index'] == 0:
        require_same_start(start, task['preflight']['initial_joints'])
    if task.get('checkpoint_joints'):
        require_same_start(start, task['checkpoint_joints'])
        if abs(grip-task['checkpoint_gripper']) > .03:
            raise CapabilityError('GRIPPER_CHANGED', 'Gripper changed since operator checkpoint')
    neutral = self.base_arm @ self.models['left'][0].zero
    base_neutral = neutral
    inverse_neutral = np.linalg.inv(base_neutral)
    plan = {'kind': 'case1.step', 'task_id': task['task_id'], 'step': step, 'executor': executor,
            'task_index': task['index'], 'start': start, 'gripper_start': grip,
            'base_neutral': base_neutral, 'summary': {'step': step, 'required_check': check,
              'executor': executor, 'operator': args['operator'], 'scene_unchanged': True,
              'verification_source': 'human_operator', 'task_success': False}}
    if step in ('open', 'close', 'release'):
        self.check_gripper_command({'command': 'close' if step == 'close' else 'open'})
        plan['gripper_command'] = 'close' if step == 'close' else 'open'
    else:
        target = base_neutral @ np.array(geometry['targets_neutral'][step])
        check_pose_fn = lambda pose: check_pose(geometry, inverse_neutral @ pose, step)
        trajectory, goal, end, info = plan_pose(self.robot, self.models, self.base_arm, start, target,
                                               linear=step != 'pregrasp', pose_check=check_pose_fn)
        plan.update(trajectory=trajectory, goal=goal, end=end, info=info)
        plan['summary'].update(info)
    require_same_start(self.current(), start)
    if abs(self.gripper.state()['position_rad']-grip) > .03:
        raise CapabilityError('GRIPPER_CHANGED', 'Gripper changed while planning')
    artifact = 'plans/'+uuid.uuid4().hex+'.json'; plan['artifact'] = artifact
    exported = {'summary': plan['summary'], 'start': start, 'calibration_id': self.calibration_id,
                'task_id': task['task_id'], 'gripper_start': grip}
    if 'trajectory' in plan:
        from rosidl_runtime_py.convert import message_to_ordereddict
        exported['trajectory'] = message_to_ordereddict(plan['trajectory'])
    atomic_json(self.work / artifact, exported)
    return plan


def preview(self, args):
    import time
    import uuid
    import numpy as np
    from bright2.contracts import CapabilityError, atomic_json
    from bright2.core.motion.case1 import STEPS, check_pose
    from bright2.core.motion.cartesian import plan_pose
    from bright2.core.motion.arm import require_same_start
    from rosidl_runtime_py.convert import message_to_ordereddict
    task = require_ready(self, args)
    if task['index'] != 0:
        raise CapabilityError('WRONG_STAGE', 'Whole-route preview is only allowed before the first operation')
    task.pop('preflight', None); save(self)
    geometry = task['geometry']; initial = self.current(); virtual = dict(initial)
    base_neutral = self.base_arm @ self.models['left'][0].zero
    inverse_neutral = np.linalg.inv(base_neutral); segments = []
    for step, _, _ in STEPS:
        if step not in geometry['targets_neutral']: continue
        target = base_neutral @ np.array(geometry['targets_neutral'][step])
        trajectory, goal, virtual, info = plan_pose(self.robot, self.models, self.base_arm, virtual, target,
            linear=step != 'pregrasp', pose_check=lambda pose: check_pose(geometry, inverse_neutral @ pose, step))
        segments.append({'step': step, 'summary': info, 'trajectory': message_to_ordereddict(trajectory)})
    require_same_start(self.current(), initial)
    artifact = 'plans/preview-'+uuid.uuid4().hex+'.json'
    preflight = {'initial_joints': initial, 'time_unix_s': time.time(), 'operator': args['operator'],
                 'scene_unchanged': True, 'segments': len(segments), 'artifact': artifact,
                 'executable': False, 'note': 'Virtual start states; every real operation must be replanned from feedback'}
    atomic_json(self.work / artifact, dict(preflight, paths=segments))
    task['preflight'] = preflight; save(self)
    return dict(preflight, task_id=task['task_id'], task_success=False)


def check_plan(self, plan):
    from bright2.contracts import CapabilityError
    task = get_task(self, plan['task_id'])
    if task['state'] != 'ready' or task['index'] != plan['task_index']:
        raise CapabilityError('TASK_PLAN_STALE', 'Task checkpoint changed since planning')
    if 'gripper_command' in plan: self.check_gripper_command({'command': plan['gripper_command']})


def execute(self, plan):
    import time
    import uuid
    import numpy as np
    from bright2.contracts import atomic_json
    from bright2.core.motion.case1 import HELD_STEPS, check_pose
    from bright2.core.motion.cartesian import line_check
    from bright2.core.motion.arm import wait_arrival
    from bright2.core.motion.constants import ARM_NAMES
    task = get_task(self, plan['task_id']); task['state'] = 'executing'; save(self)
    event = {'step': plan['step'], 'plan_artifact': plan['artifact'], 'began_unix_s': time.time(),
             'measurement': 'robot feedback; task checks require operator', 'samples': []}
    artifact = 'executions/'+task['task_id']+'/'+uuid.uuid4().hex+'.json'
    try:
        if 'gripper_command' in plan:
            output = self.gripper_command({'command': plan['gripper_command']})
            event['feedback'] = output
            # A completed close ramp with contact is explicitly unresolved until grasp.verify.
            result_status = output.get('result_status', 'succeeded')
        else:
            self.enable(plan['start'])
            kin, tcp = self.models['left']; inverse_neutral = np.linalg.inv(plan['base_neutral'])
            started = np.array(plan['info']['start_tcp_base']); target = np.array(plan['info']['target_tcp_base'])
            last_sample = [0.]
            def monitor(q):
                actual = self.base_arm @ kin.fk([q[n] for n in kin.names]) @ tcp
                if plan['info']['linear']: line_check(actual, started, target, tolerance=.003, angle_deg=1.)
                check_pose(task['geometry'], inverse_neutral @ actual, plan['step'], tolerance=.003)
                if plan['step'] in HELD_STEPS and abs(self.gripper.state()['position_rad']-plan['gripper_start']) > .03:
                    raise RuntimeError('Held gripper drift exceeds 0.03 rad; physical grasp is unconfirmed')
                now = time.monotonic()
                if now-last_sample[0] >= .1:
                    event['samples'].append({'time_unix_s': time.time(), 'tcp_base': actual.tolist()})
                    last_sample[0] = now
            self.robot.fixed_step = {n: plan['start'][n] for n in ARM_NAMES if n not in plan['goal']}
            self.robot.motion_observer = monitor
            self.robot.execute(plan['trajectory'], plan['start'], plan['end'])
            event['feedback'] = wait_arrival(self.robot, self.models, self.base_arm, plan['goal'], plan['info'], 5., 1.)
            result_status = 'succeeded'
        # Save a checkpoint even if the close command ended at contact, never infer grip success.
        self.robot.motion_observer = None; self.robot.fixed_step = None
        task.update(state='awaiting_confirmation', checkpoint_joints=self.current(),
                    checkpoint_gripper=self.gripper.state()['position_rad'])
        event['status'] = 'awaiting_operator'; event['result_status'] = result_status
        task['events'].append({'step': plan['step'], 'execution_artifact': artifact, 'result_status': result_status})
        save(self)
        return {'artifact': artifact, 'task_id': task['task_id'], 'step': plan['step'],
                'required_check': task['required_check'], 'state': task['state'],
                'grasp_confirmed': False, 'task_success': False, 'result_status': result_status,
                'feedback': event.get('feedback', {})}
    except Exception:
        task['state'] = 'blocked'; event['status'] = 'failed_or_unknown'; save(self)
        raise
    finally:
        self.robot.motion_observer = None; self.robot.fixed_step = None
        atomic_json(self.work / artifact, event)


def confirm(self, args, *, grasp_only=False):
    import time
    from bright2.contracts import CapabilityError
    from bright2.core.motion.case1 import STEPS
    from bright2.core.motion.arm import require_same_start
    task = get_task(self, args['task_id'])
    if task['state'] != 'awaiting_confirmation' or args['step'] != task['step'] or args['check'] != task['required_check']:
        raise CapabilityError('CHECKPOINT_MISMATCH', 'Confirm the current executed step and its exact required_check')
    if grasp_only and task['step'] not in ('close', 'lift'):
        raise CapabilityError('WRONG_STAGE', 'grasp.verify is for close/lift checkpoints')
    if not args['passed']:
        task['events'].append(dict(args, source='human_operator', time_unix_s=time.time()))
        task['state'] = 'blocked'; save(self)
        return dict(status(self, args), result_status='rejected', operator_check='failed')
    require_same_start(self.current(), task['checkpoint_joints'])
    if abs(self.gripper.state()['position_rad']-task['checkpoint_gripper']) > .03:
        raise CapabilityError('GRIPPER_CHANGED', 'Gripper drift since executed checkpoint; inspect, do not advance')
    captured = self.capture()
    require_same_start(self.current(), task['checkpoint_joints'])
    if abs(self.gripper.state()['position_rad']-task['checkpoint_gripper']) > .03:
        raise CapabilityError('GRIPPER_CHANGED', 'Gripper changed while capturing checkpoint evidence')
    task['events'].append(dict(args, source='human_operator', time_unix_s=time.time(),
                               image_observation_id=captured['observation_id'], image_artifact=captured['image_artifact']))
    task['index'] += 1
    if task['index'] == len(STEPS):
        task.update(state='complete', step=None, required_check=None, task_success=True)
    else:
        next_step = STEPS[task['index']]
        task.update(state='ready', step=next_step[0], required_check=next_step[2])
    save(self)
    return dict(status(self, args), observation_id=captured['observation_id'], operator_check='passed', result_status='observed')


def read(self, name, args):
    if name == 'task.case1.start': return start_case1(self, args)
    if name == 'task.case1.status': return status(self, args)
    if name == 'task.case1.preview': return preview(self, args)
    if name == 'task.case1.confirm': return confirm(self, args)
    if name == 'grasp.verify': return confirm(self, args, grasp_only=True)
    raise ValueError('Unknown Case 1 read operation')
