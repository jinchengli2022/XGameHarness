"""motion capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'motion.plan_cup',
  'description': '按给定基准点和杯口方向规划抓取，保持可整体归正为夹爪水平、杯口朝下的相对姿态',
  'implementation': 'available',
  'effect': 'plan',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'arm': {'type': 'string', 'enum': ['left', 'right']}, 'position_m': {'type': 'array',
                                                 'description': 'Grasp reference point in the selected neutral frame (stage 1 uses the cup pose origin)',
                                                 'items': {'type': 'number'},
                                                 'minItems': 3,
                                                 'maxItems': 3},
                                  'grasp_policy': {'type': 'string', 'enum': ['radial_insert']},
                                  'opening_direction': {'type': 'array', 'items': {'type': 'number'},
                                      'minItems': 3, 'maxItems': 3,
                                      'description': 'Nonzero axis toward the open mouth, in the SAME frame; normalized internally'},
                                  'frame': {'type': 'string', 'enum': ['left_neutral', 'right_neutral']},
                                  'calibration_id': {'type': 'string', 'pattern': '[a-f0-9]{64}'}},
                   'required': ['arm', 'position_m', 'opening_direction', 'frame', 'calibration_id'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'bright2.core.motion.arm.plan_absolute_target',
  'success_checks': ['existing IK, MoveIt and retiming checks',
                     'single-use plan bound to start state, worker and 60s lifetime'],
  'limitations': ['radial_insert closes 20 mm beyond the supplied grasp reference along the selected approach',
                  'cup +opening axis is fixed opposite gripper +Z; world up is base_link +Z',
                  'prefer downward approach for sideways cups or radial approach within 5 degrees of vertical; search around the opening axis if preferred IK fails',
                  'upright orientation is a geometric reference, not a planned or executed rectification path',
                  'not a straight Cartesian path; table/cup may be absent from collision scene'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'},
 {'name': 'motion.plan_jog',
  'description': '规划所选机械臂一个小步平移或一个关节点动',
  'implementation': 'available',
  'effect': 'plan',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'arm': {'type': 'string', 'enum': ['left', 'right']}, 'key': {'type': 'string', 'enum': ['w', 's', 'a', 'd', 'r', 'f', '[', ']']},
                                  'joint': {'type': 'integer', 'minimum': 1, 'maximum': 6},
                                  'step_mm': {'type': 'number', 'minimum': 1, 'maximum': 10},
                                  'joint_deg': {'type': 'number', 'minimum': 0.2, 'maximum': 2}},
                   'required': ['arm', 'key'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'bright2.core.motion.arm.plan_step',
  'success_checks': ['existing small-step limits and arrival checks'],
  'limitations': ['translation axes are base_link; not camera or measured tabletop axes'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'},
 {'name': 'motion.plan_wrist_shake',
  'description': '规划本次运行所选机械臂 J5 摇动；复用现有共享参数',
  'implementation': 'available',
  'effect': 'plan',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'arm': {'type': 'string', 'enum': ['left', 'right']}, 'amplitude_deg': {'type': 'number', 'minimum': 1, 'maximum': 20},
                                  'frequency_hz': {'type': 'number', 'minimum': 0.2, 'maximum': 1.5},
                                  'cycles': {'type': 'integer', 'minimum': 2, 'maximum': 8}},
                   'required': ['arm'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'bright2.adapters.ex001.held_shake.prepare / bright2.core.motion.shake.prepare_motion',
  'success_checks': ['existing sweep and derivative limits',
                     "execute requires a known held arm",
                     'controller success; cycles, return, gripper and held-joint drift recorded'],
  'limitations': ['grasp not confirmed', 'no tabletop contact control or roll-compliance check'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'},
 {'name': 'motion.plan_home',
  'description': '规划项目 home：双臂零位，再升降和头部',
  'implementation': 'available',
  'effect': 'plan',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'load': {'type': 'string', 'enum': ['empty']}},
                   'required': ['load'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'bright2.core.motion.home.prepare_home / bright2.core.motion.home.execute_home',
  'success_checks': ['existing project-home interfaces and feedback checks', 'caller declares empty hands'],
  'limitations': ['explicit independent home only; not automatic stage exit',
                  'load declaration is not a grasp sensor'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'},
 {'name': 'motion.execute',
  'description': '执行本次运行未过期的 plan_id，检查反馈后返回',
  'implementation': 'available',
  'effect': 'motion',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'plan_id': {'type': 'string', 'pattern': '[A-Za-z0-9][A-Za-z0-9_-]{0,79}'}},
                   'required': ['plan_id'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': True,
  'source': 'bright2.core.motion.arm.wait_arrival / bright2.adapters.ex001.held_shake.execute / bright2.core.motion.home.execute_home',
  'success_checks': ['worker allow_motion and request execute=true',
                     'start and gripper deviations recorded',
                     'plan consumed before effects'],
  'limitations': ['motion success is not task success',
                  'request ID is required; query after transport uncertainty'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'},
 {'name': 'motion.plan_linear',
  'description': '沿 base_link 或所选机械臂 neutral 指定方向保持姿态直线运动',
  'implementation': 'available', 'effect': 'plan', 'handler': 'session',
  'input_schema': {'type': 'object', 'properties': {'arm': {'type': 'string', 'enum': ['left', 'right']},
      'frame': {'type': 'string', 'enum': ['base_link', 'left_neutral', 'right_neutral']},
      'delta_m': {'type': 'array', 'items': {'type': 'number'}, 'minItems': 3, 'maxItems': 3},
      'calibration_id': {'type': 'string', 'pattern': '[a-f0-9]{64}'},
      'interpolate_cartesian': {'type': 'boolean', 'default': True,
                                'description': 'False sends only the displaced endpoint; the native planner chooses the intermediate path'}},
      'required': ['arm', 'frame', 'delta_m', 'calibration_id'], 'additionalProperties': False},
  'requires_session': False, 'requires_execute': False, 'source': 'bright2.core.motion.cartesian.plan_pose',
  'success_checks': ['same-session calibration; explicit displacement frame',
      'fixed-pose local IK and native planner; planned line deviations recorded', 'controller completion; measured path and final TCP errors recorded'],
  'limitations': ['generic fixed-orientation translation; caller assesses grasp and environment from images',
      'no surveyed tabletop or edge check; no force/contact control'],
  'validation': 'offline_tests; physical acceptance pending: docs/STATUS.md'}]

for name, description, properties, source, checks in (
    ('motion.plan_reveal_cup', '持盅同步上抬、沿网页 Y 轴侧移并侧倾',
     {'height_m': {'type': 'number'}, 'tilt_deg': {'type': 'number'},
      'lateral_m': {'type': 'number', 'default': .1,
                    'description': 'Side translation toward the held arm in the dashboard Y direction; negative reverses direction'},
      'calibration_id': {'type': 'string', 'pattern': '[a-f0-9]{64}'}},
     'bright2.core.motion.reveal.reveal', ['controller completion; gripper and pose deviations recorded']),
    ('motion.plan_replace_cup', '按上方、盖回两个目标恢复杯口位置和杯轴方向，绕杯轴自由旋转',
     {'restore_position': {'type': 'boolean', 'default': True,
                           'description': 'False restores the pre-reveal orientation at the current TCP position'},
      'target_position_base_m': {'type': 'array', 'items': {'type': 'number'}, 'minItems': 3, 'maxItems': 3,
                                 'description': 'Optional absolute TCP position in base_link; overrides restore_position while restoring the pre-reveal orientation'},
      'target_die_base_m': {'type': 'array', 'items': {'type': 'number'}, 'minItems': 3, 'maxItems': 3,
                            'description': 'Observed die point in base_link; align the restored cup mouth XY to this point while preserving the pre-reveal cover height and cup-axis direction'},
      'target_cup_center_base_m': {'type': 'array', 'items': {'type': 'number'}, 'minItems': 3, 'maxItems': 3,
                                   'description': 'Optional cup-center target in base_link. Takes precedence over restoration options; plans one native target with current cup-axis direction and free axial rotation, without requiring a saved reveal pose'}},
     'bright2.core.motion.reveal.replace', ['controller completion; final pose deviations recorded']),
    ('motion.plan_cover', '按抬起、骰子上方、罩骰三个目标搬运，绕杯轴自由旋转',
     {'frame': {'type': 'string', 'enum': ['left_neutral', 'right_neutral']},
      'position_m': {'type': 'array', 'items': {'type': 'number'}, 'minItems': 3, 'maxItems': 3},
      'calibration_id': {'type': 'string', 'pattern': '[a-f0-9]{64}'},
      'motion_preference': {'type': 'string', 'enum': ['distance_heading', 'minimize_joint4'],
                            'default': 'distance_heading',
                            'description': 'minimize_joint4 prefers the original heading and penalizes J4 travel when ranking equally accurate IK solutions'},
      'path_style': {'type': 'string', 'enum': ['arc', 'lift_translate_lower'], 'default': 'lift_translate_lower',
                     'description': 'lift_translate_lower supplies only three key targets: raised cup, above the die, and covered die'},
      'lift_height_m': {'type': 'number', 'default': .10,
                        'description': 'Initial cup lift for lift_translate_lower, in meters'},
      'orientation_policy': {'type': 'string', 'enum': ['distance_heading', 'free_cup_axis'],
                             'default': 'free_cup_axis',
                             'description': 'free_cup_axis solves for cup-mouth position and cup-axis direction without prescribing rotation about that axis'},
      'joint4_motion_weight': {'type': 'number', 'default': 1.5,
                               'description': 'J4 squared-travel cost relative to other joints; larger values prefer less J4 motion'}},
     'bright2.core.motion.cover.plan_cover', ['local depth plane and native path; rim and closed-end heights recorded']),
    ('motion.plan_center_cup', '持盅先微抬，再沿桌面移向双臂前向中线并落盅',
     {'forward_distance_m': {'type': 'number',
                             'description': 'Optional signed horizontal cup-mouth distance forward from the arm-base line; omission preserves the current forward position'}},
     'bright2.adapters.ex001.shake_setup.center', ['table-relative placement path; initial gripper position and release rim height recorded']),
    ('motion.plan_side_regrasp', '张爪后竖直抬高、单臂回零，到原预抓点后直线进近', {},
     'bright2.adapters.ex001.shake_setup.regrasp', ['completed open command and native approach path; gripper position and available shake travel recorded']),
    ('motion.plan_two_joint_shake', '规划持盅臂 J1/J5 同向往复并返回起点', {},
     'bright2.core.motion.two_joint_shake.prepare',
     ['vendor joint limits; planner sweep, observed cycles, return and sync error recorded']),
):
    inputs = {'arm': {'type': 'string', 'enum': ['left', 'right']}, **properties}
    required = (['arm'] if name in ('motion.plan_replace_cup', 'motion.plan_center_cup')
                else [key for key, value in inputs.items() if 'default' not in value])
    CAPABILITIES.append(dict(name=name, description=description, implementation='available', effect='plan',
        handler='session', input_schema=dict(type='object', properties=inputs,
            required=required, additionalProperties=False),
        requires_session=False, requires_execute=False, source=source, success_checks=checks,
        limitations=['nominal 93 mm cup and 15 mm die; no grasp or tabletop contact sensing'],
        validation=('not run; user requested no validation' if name in (
            'motion.plan_reveal_cup', 'motion.plan_replace_cup', 'motion.plan_center_cup')
            else 'offline tests; physical acceptance pending: docs/STATUS.md')))


def plan(self, name, args):
    from types import SimpleNamespace
    import uuid
    import bright2.core.motion.arm as arm
    import bright2.adapters.ex001.held_shake as keyboard_shake
    import bright2.core.motion.shake as wrist_shake
    from bright2.core.motion.constants import ARM_NAMES
    from bright2.core.motion.constants import HOME_BODY
    from bright2.core.motion.home import prepare_home
    from bright2.core.motion.home import execute_home
    from bright2.core.motion.geometry import base_to_arm
    from bright2.contracts import CapabilityError
    from bright2.contracts import atomic_json
    self.check_calibration()
    side = 'both' if name == 'motion.plan_home' else args['arm']
    if side != 'both':
        if 'frame' in args and args['frame'] not in ('base_link', side+'_neutral'):
            raise CapabilityError('ARM_FRAME_MISMATCH', 'frame must match the selected arm')
        self.select_arm(side)
    start = self.current()
    grip_at_plan = self.gripper.state()
    if name == "motion.plan_linear":
        import numpy as np
        from bright2.core.motion.cartesian import plan_pose
        if args['calibration_id'] != self.calibration_id:
            raise CapabilityError('CALIBRATION_MISMATCH', 'Use this session calibration_id')
        self.check_calibrated_body(start)
        kin, tcp = self.models[self.selected_arm]
        initial = self.base_arm @ kin.fk([start[n] for n in kin.names]) @ tcp
        target = initial.copy()
        frame_base = np.eye(4) if args['frame'] == 'base_link' else self.base_arm @ kin.zero
        delta = np.asarray(args['delta_m'])
        if not np.isfinite(delta).all() or np.linalg.norm(delta) < .000001:
            raise CapabilityError('INVALID_INPUT', 'Linear displacement must be finite and nonzero')
        target[:3, 3] += frame_base[:3, :3] @ delta
        interpolate = args.get('interpolate_cartesian', True)
        trajectory, goal, end, info = plan_pose(
            self.robot, self.models, self.base_arm, start, target, arm=side, linear=interpolate)
        info.update(frame=args['frame'], displacement_m=args['delta_m'], interpolate_cartesian=interpolate)
    elif name in ('motion.plan_cover', 'motion.plan_center_cup', 'motion.plan_two_joint_shake'):
        import numpy as np
        from bright2.adapters.ex001 import coupled_shake, tabletop
        from bright2.core.motion import cover, two_joint_shake
        origin_offset = getattr(self, 'grasp_origin_offset_m', None)
        # Older held-cup records used the body center as the radial grasp reference.
        center_offset = 0. if origin_offset is None else cover.HALF_HEIGHT - origin_offset
        tcp_to_side = getattr(self, 'tcp_to_side_grasp', None)
        grip_drift = {}
        grip_state = coupled_shake.check_gripper(self, grip_drift)
        self.check_calibrated_body(start)
        self.base_arm = base_to_arm(self.xml, side, start)
        if name == 'motion.plan_cover':
            kin, _ = self.models[side]
            if args['calibration_id'] != self.calibration_id:
                raise CapabilityError('CALIBRATION_MISMATCH', '本次骰子定位和机械臂标定不一致')
            die = (self.base_arm @ kin.zero @ np.r_[args['position_m'], 1.])[:3]
            plane = tabletop.measure(self, start, die)
            trajectory, goal, end, info = cover.plan_cover(self.robot, self.models, self.base_arm,
                start, side, plane, die, self.limits, center_offset, tcp_to_side=tcp_to_side,
                motion_preference=args.get('motion_preference', 'distance_heading'),
                path_style=args.get('path_style', 'lift_translate_lower'), lift_height_m=args.get('lift_height_m', .10),
                orientation_policy=args.get('orientation_policy', 'free_cup_axis'),
                joint4_motion_weight=args.get('joint4_motion_weight', 1.5))
        elif name == 'motion.plan_center_cup':
            from bright2.adapters.ex001.shake_setup import center
            trajectory, goal, end, info = center(
                self, start, center_offset, forward_distance_m=args.get('forward_distance_m'))
            info['calibration_id'] = self.calibration_id
        else:
            delay_s = two_joint_shake.DEFAULT_JOINT1_DELAY_MS/1000 if side == 'left' else 0.
            trajectory, info = two_joint_shake.prepare(self.robot, self.models, self.base_arm,
                start, self.limits, side, 1.3, 3, delay_s)
            placed = getattr(self, 'centered_cup', None)
            if placed is not None and placed['arm'] == side:
                plane = placed['plane']
                from bright2.core.motion.cartesian import sample_poses
                rotation = self.models[side][1][:3, :3]
                def sweep_heights():
                    poses = sample_poses(trajectory, self.models, self.base_arm, arm=side)
                    to_side = np.eye(4) if tcp_to_side is None else np.asarray(tcp_to_side)
                    return coupled_shake.rim_range(cover.rim_heights(p @ to_side, rotation, plane, center_offset)[:2] for p in poses)
                info['planned_rim_height_range_m'] = arm.checked_compute(self.robot, sweep_heights)
                info['table_plane'] = plane
            goal, end = start, start
        if tcp_to_side is not None:
            info['tcp_to_side_grasp'] = tcp_to_side
        info['grasp_to_center_m'] = center_offset
        info['gripper_controller_at_plan'] = grip_state
        info['held_close_drift'] = grip_drift
    elif name in ('motion.plan_reveal_cup', 'motion.plan_replace_cup'):
        from bright2.adapters.ex001.coupled_shake import check_gripper
        from bright2.core.motion import reveal
        grip_drift = {}
        grip_state = check_gripper(self, grip_drift)
        self.check_calibrated_body(start)
        self.base_arm = base_to_arm(self.xml, side, start)
        if name == 'motion.plan_reveal_cup':
            if args['calibration_id'] != self.calibration_id:
                raise CapabilityError('CALIBRATION_MISMATCH', 'Use this session calibration_id')
            trajectory, goal, end, info = reveal.reveal(self, start, args['height_m'], args['tilt_deg'], args.get('lateral_m', .1))
        elif args.get('target_cup_center_base_m') is not None:
            trajectory, goal, end, info = reveal.place_center(self, start, args['target_cup_center_base_m'])
        else:
            saved = getattr(self, 'revealed_cup', None)
            if saved is None or saved['arm'] != side:
                raise CapabilityError('MISSING_REVEAL_POSE', '本次运行尚无该臂的提盅前位姿')
            trajectory, goal, end, info = reveal.replace(
                self, start, restore_position=args.get('restore_position', True),
                target_position_base_m=args.get('target_position_base_m'),
                target_die_base_m=args.get('target_die_base_m'))
        info.update(gripper_controller_at_plan=grip_state, held_close_drift=grip_drift)
    elif name == 'motion.plan_side_regrasp':
        from bright2.adapters.ex001.shake_setup import regrasp
        self.check_calibrated_body(start)
        self.base_arm = base_to_arm(self.xml, side, start)
        trajectory, goal, end, info = regrasp(self, start)
    elif name == "motion.plan_cup":
        self.base_arm = base_to_arm(self.xml, side, start)
        if args["calibration_id"] != self.calibration_id:
            raise CapabilityError("CALIBRATION_MISMATCH", "Use this session's calibration_id")
        self.check_calibrated_body(start)
        radial = args.get("grasp_policy") == "radial_insert"
        if radial:
            from bright2.core.motion.radial_cup import plan_radial_cup
            trajectory, goal, end, info = plan_radial_cup(self.robot, self.models, self.base_arm,
                start, args["position_m"], args['opening_direction'], side, getattr(self, "report_grasp", None))
        else:
            trajectory, goal, end, info = arm.plan_absolute_target(self.robot, self.models, self.base_arm,
                start, args["position_m"], orientation="cup", arm=side, opening_direction=args['opening_direction'])
        from scipy.spatial.transform import Rotation
        import numpy as np
        kin = self.models[side][0]
        target_neutral = np.linalg.inv(self.base_arm @ kin.zero) @ np.asarray(info['target_tcp_base'])
        info['move_target_input'] = dict(arm=side, frame=side+'_neutral',
            position_m=target_neutral[:3, 3].tolist() if radial else args['position_m'],
            quaternion_xyzw=Rotation.from_matrix(target_neutral[:3,:3]).as_quat().tolist(),
            calibration_id=self.calibration_id)
        neutral_base = np.linalg.inv(self.base_arm @ kin.zero)
        upright = neutral_base @ np.asarray(info['ik']['upright_reference_tcp_base'])
        info['input_opening_direction'] = list(args['opening_direction'])
        info['position_semantics'] = 'grasp_reference' if radial else 'cup_body_center'
        info['upright_reference'] = dict(arm=side, frame=side+'_neutral',
            quaternion_xyzw=Rotation.from_matrix(upright[:3,:3]).as_quat().tolist(),
            opening_direction=(neutral_base[:3,:3] @ np.array([0.,0.,-1.])).tolist(),
            calibration_id=self.calibration_id, orientation_only=True, path_planned=False)
    elif name == "motion.plan_jog":
        parameters = SimpleNamespace(step_mm=args.get("step_mm", 5.), joint_deg=args.get("joint_deg", 1.))
        trajectory, goal, end, info = arm.plan_step(self.robot, self.models, self.base_arm, start,
            args["key"], args.get("joint", 5), parameters, arm=side)
        info["jog_parameters"] = vars(parameters)
    elif name == "motion.plan_wrist_shake":
        trajectory, info = keyboard_shake.prepare(self.robot, self.models, self.base_arm, start, self.limits,
            args.get("amplitude_deg", wrist_shake.DEFAULT_AMPLITUDE_DEG),
            args.get("frequency_hz", wrist_shake.DEFAULT_FREQUENCY_HZ),
            args.get("cycles", wrist_shake.DEFAULT_CYCLES), arm.checked_compute, arm=side)
        goal, end = start, start
    elif name == "motion.plan_home":
        sequence, _, _ = prepare_home(self.robot, self.solution, self.xml)
        self.robot.verify_home_interfaces()
        stage = sequence[0]
        trajectory, start, end, goal = stage["trajectory"], stage["start"], stage["goal"], stage["goal"]
        info = {"kind": "project_home", "motion": stage.get("motion"), "home_body": HOME_BODY,
                "load_may_be_held": self.load_may_be_held, "home_on_session_exit": False}
    else:
        raise CapabilityError("UNKNOWN_CAPABILITY", "Unsupported motion plan")
    info["arm"] = side
    info['gripper_feedback_at_plan'] = grip_at_plan
    self.robot.spin()
    info['post_plan_start_drift'] = arm.start_drift(self.robot.check_body(), start)
    from rosidl_runtime_py.convert import message_to_ordereddict
    artifact = "plans/" + uuid.uuid4().hex + ".json"
    atomic_json(self.work / artifact, {"capability": name, "summary": info,
        "trajectory": message_to_ordereddict(trajectory), "start": start, "goal": goal,
        "calibration_id": self.calibration_id, "robot_model_id": self.model_id, "joint_limits_id": self.limits_id})
    return {"kind": name, "arm": side, "trajectory": trajectory, "start": start, "goal": goal, "end": end,
            "summary": info, "gripper_start": grip_at_plan['position_rad'], "artifact": artifact}

def check_plan(self, plan):
    from types import SimpleNamespace
    import uuid
    import bright2.core.motion.arm as arm
    import bright2.adapters.ex001.held_shake as keyboard_shake
    import bright2.core.motion.shake as wrist_shake
    from bright2.core.motion.constants import ARM_NAMES
    from bright2.core.motion.constants import HOME_BODY
    from bright2.core.motion.home import prepare_home
    from bright2.core.motion.home import execute_home
    from bright2.core.motion.geometry import base_to_arm
    from bright2.contracts import CapabilityError
    from bright2.contracts import atomic_json
    self.require_plan_arm(plan)
    self.check_calibration()
    self.robot.spin()
    plan['pre_execution_drift'] = arm.start_drift(self.robot.check_body(), plan['start'])
    from bright2.adapters.ex001.gripper import record_gripper_drift
    record_gripper_drift(plan['pre_execution_drift'], self.gripper.state(), plan['gripper_start'])
    if plan['kind'] in ('motion.plan_cover', 'motion.plan_center_cup', 'motion.plan_two_joint_shake',
                         'motion.plan_reveal_cup', 'motion.plan_replace_cup'):
        from bright2.adapters.ex001.coupled_shake import check_gripper
        state = check_gripper(self, plan['pre_execution_drift'])
        plan['resume_gripper'] = state == 'inactive' or plan['summary']['gripper_controller_at_plan'] == 'inactive'
    if plan['kind'] == 'motion.plan_side_regrasp':
        from bright2.adapters.ex001.shake_setup import observe_open_command
        observe_open_command(self, plan['pre_execution_drift'].setdefault('open_gripper', {}))
    if plan["kind"] == "motion.plan_wrist_shake":
        keyboard_shake.require_closed_session(self.robot, self.gripper)

def execute(self, plan):
    self.require_plan_arm(plan)
    from types import SimpleNamespace
    import uuid
    import bright2.core.motion.arm as arm
    import bright2.adapters.ex001.held_shake as keyboard_shake
    import bright2.core.motion.shake as wrist_shake
    from bright2.core.motion.constants import ARM_NAMES
    from bright2.core.motion.constants import HOME_BODY
    from bright2.core.motion.home import prepare_home
    from bright2.core.motion.home import execute_home
    from bright2.core.motion.geometry import base_to_arm
    from bright2.contracts import CapabilityError
    from bright2.contracts import atomic_json
    from bright2.adapters.ex001.gripper import record_gripper_drift
    event = {"arm": plan["arm"], "kind": plan["kind"], "plan_artifact": plan["artifact"],
             "pre_execution_drift": plan.get("pre_execution_drift")}
    self.robot.execution_start_drift = None
    self.robot.execution_tracking = None
    artifact = "executions/" + uuid.uuid4().hex + ".json"
    try:
        if plan["kind"] == "motion.plan_home":
            self.enabled = True
            self.robot.guard = False
            self.robot.stationary_arm_hold = None
            def home_event(stage):
                event["stage"] = stage
                atomic_json(self.work / artifact, event)
            stage = {"trajectory": plan["trajectory"], "start": plan["start"], "goal": plan["end"]}
            feedback = execute_home(self.robot, stage, home_event)
            self.robot.active = False
            self.robot.body_hold = None
            self.robot.stationary_arm_hold = {n: feedback[n] for n in ARM_NAMES if not n.startswith(self.selected_arm+"_")}
            self.base_arm = base_to_arm(self.xml, self.selected_arm, feedback)
            self.robot.guard = True
            event["feedback"] = {"final_joints": feedback}
        else:
            event['after_enable_start_drift'] = self.enable(plan["start"], mode=29)
            if plan['kind'] in ('motion.plan_cover', 'motion.plan_center_cup', 'motion.plan_two_joint_shake',
                                 'motion.plan_reveal_cup', 'motion.plan_replace_cup'):
                from bright2.adapters.ex001.coupled_shake import resume_gripper
                resume_gripper(self, plan, event)
            if plan["kind"] == "motion.plan_two_joint_shake":
                from bright2.adapters.ex001.coupled_shake import execute as execute_coupled
                execute_coupled(self, plan, event)
            elif plan["kind"] == "motion.plan_wrist_shake":
                keyboard_shake.execute(self.robot, self.gripper, plan["trajectory"], plan["start"], plan["summary"], event)
            else:
                final_goal = {n: plan['end'][n] for n in plan['goal']}
                self.robot.fixed_step = {n: plan["start"][n] for n in ARM_NAMES if n not in final_goal}
                try:
                    if plan['kind'] == 'motion.plan_linear':
                        import numpy as np
                        from bright2.core.motion.cartesian import LineMeasurements
                        kin, tcp = self.models[self.selected_arm]
                        summary = plan['summary']
                        line = LineMeasurements(np.array(summary['start_tcp_base']), np.array(summary['target_tcp_base']))
                        event['feedback'] = {'line_measurements': line.report}

                        def monitor(q):
                            if self.load_may_be_held:
                                record_gripper_drift(event, self.gripper.state(), plan['gripper_start'])
                            actual = self.base_arm @ kin.fk([q[n] for n in kin.names]) @ tcp
                            line.observe(actual)

                        self.robot.motion_observer = monitor
                        self.robot.execute(plan['trajectory'], plan['start'], final_goal, verify_final_joints=False)
                        self.robot.motion_observer = None
                        final_state = self.current()
                        monitor(final_state)
                        final_sample = arm.arrival_sample(self.models, self.base_arm, plan['goal'], summary, final_state)
                        event['feedback'].update(final_sample, completion_source='trajectory_controller')
                    elif plan['kind'] in ('motion.plan_reveal_cup', 'motion.plan_replace_cup'):
                        summary = plan['summary']
                        self.robot.motion_observer = lambda state: record_gripper_drift(
                            event, self.gripper.state(), plan['gripper_start'])
                        self.robot.execute(plan['trajectory'], plan['start'], final_goal, verify_final_joints=False)
                        final_state = self.current()
                        record_gripper_drift(event, self.gripper.state(), plan['gripper_start'])
                        event['feedback'] = arm.arrival_sample(
                            self.models, self.base_arm, plan['goal'], summary, final_state)
                        event['feedback']['completion_source'] = 'trajectory_controller'
                        if plan['kind'] == 'motion.plan_reveal_cup':
                            self.revealed_cup = dict(arm=plan['arm'],
                                restore_tcp_base=summary['restore_tcp_base'])
                        else:
                            self.revealed_cup = None
                    elif plan['kind'] == 'motion.plan_center_cup':
                        from bright2.adapters.ex001.shake_setup import execute_center
                        execute_center(self, plan, event)
                    elif plan['kind'] == 'motion.plan_side_regrasp':
                        from bright2.adapters.ex001.shake_setup import observe_open_command
                        opening = {}
                        event['feedback'] = {'open_gripper': opening}
                        self.robot.motion_observer = lambda state: observe_open_command(self, opening)
                        self.robot.execute(plan['trajectory'], plan['start'], final_goal, verify_final_joints=False)
                        event['feedback']['completion_source'] = 'trajectory_controller'
                    elif plan['kind'] == 'motion.plan_cover':
                        from bright2.core.motion.cover import record_closed_end, cover_measurements
                        kin, tcp = self.models[self.selected_arm]
                        import numpy as np
                        plane, die = plan['summary']['table_plane'], plan['summary']['die_base_m']
                        center_offset = plan['summary']['grasp_to_center_m']
                        to_side = np.asarray(plan['summary'].get('tcp_to_side_grasp', np.eye(4)))
                        feedback = event['feedback'] = {}
                        def pose_at(q):
                            return self.base_arm @ kin.fk([q[n] for n in kin.names]) @ tcp @ to_side
                        def monitor_cover(q):
                            record_gripper_drift(event, self.gripper.state(), plan['gripper_start'])
                            record_closed_end(feedback, pose_at(q), tcp[:3, :3], plane, center_offset)
                        self.robot.motion_observer = monitor_cover
                        self.robot.execute(plan["trajectory"], plan["start"], final_goal, verify_final_joints=False)
                        final = pose_at(self.current())
                        record_closed_end(feedback, final, tcp[:3, :3], plane, center_offset)
                        feedback.update(cover_measurements(final, tcp[:3, :3], plane, die, center_offset),
                                        completion_source='trajectory_controller')
                    elif plan["kind"] == "motion.plan_cup" and plan["summary"].get("grasp_policy") == "radial_insert":
                        self.robot.execute(plan["trajectory"], plan["start"], plan["end"], verify_final_joints=False)
                        event["feedback"] = {"completion_source": "trajectory_controller"}
                    else:
                        self.robot.execute(plan["trajectory"], plan["start"], final_goal)
                        parameters = plan["summary"].get("jog_parameters", {"step_mm": 5., "joint_deg": 1.})
                        event["feedback"] = arm.wait_arrival(self.robot, self.models, self.base_arm,
                            plan["goal"], plan["summary"], parameters["step_mm"], parameters["joint_deg"])
                except arm.ArrivalNotReached as exc:
                    event["feedback"] = exc.feedback
                    raise
                finally:
                    self.robot.fixed_step = None
                    self.robot.motion_observer = None
        self.refresh_state()
        event["status"] = "motion_complete"
    except Exception as exc:
        event.update(status="failed", error=str(exc))
        raise
    finally:
        if self.robot.execution_start_drift is not None:
            event['controller_start_drift'] = self.robot.execution_start_drift
        if self.robot.execution_tracking is not None:
            event.setdefault('feedback', {})['controller_tracking'] = self.robot.execution_tracking
        atomic_json(self.work / artifact, event)
    feedback = event.get("feedback", {})
    return {"arm": plan["arm"], "artifact": artifact, "motion_complete": True, "task_success": None,
            "grasp_confirmed": False, "feedback": {k: v for k, v in feedback.items() if k not in ("arrival", "samples")}}


CAPABILITIES.append({
    'name': 'motion.move_target', 'description': '直接平滑发送所选臂 TCP 目标，另一臂保持；不调用 IK/MoveIt',
    'implementation': 'available', 'effect': 'motion', 'handler': 'session',
    'input_schema': {'type': 'object', 'properties': {
        'arm': {'type': 'string', 'enum': ['left','right']},
        'frame': {'type': 'string', 'enum': ['left_neutral','right_neutral']},
        'position_m': {'type': 'array', 'items': {'type': 'number'}, 'minItems': 3, 'maxItems': 3},
        'quaternion_xyzw': {'type': 'array', 'items': {'type': 'number'}, 'minItems': 4, 'maxItems': 4},
        'speed_m_s': {'type': 'number', 'minimum': .001, 'maximum': .05},
        'calibration_id': {'type': 'string', 'pattern': '[a-f0-9]{64}'}},
        'required': ['arm','frame','position_m','quaternion_xyzw','calibration_id'], 'additionalProperties': False},
    'requires_session': False, 'requires_execute': True,
    'source': 'bright2.capabilities.motion.move_target / bright2.adapters.ex001.direct.run',
    'success_checks': ['same calibration and matched arm/frame', 'paired neutral link6 commands with TCP compensation',
                       'fresh feedback arrival within 10 mm and 3 degrees; request deduplication'],
    'limitations': ['no offline IK, reachability or collision path planning',
                    'command interpolation is not a guarantee of actual straight-line tracking',
                    'zero TCP offset; does not open/close gripper; grasp_confirmed=false'],
    'validation': 'offline tests and read-only interface inspection; physical acceptance pending: docs/STATUS.md'})


def prepare_direct(self, args):
    import numpy as np
    from bright2.contracts import CapabilityError
    from bright2.adapters.ex001.direct import verify, feedback
    from bright2.core.motion.geometry import base_to_arm
    from bright2.core.motion.direct import PoseRamp, target_pose, command_pose, pose_error
    if args['frame'] != args['arm']+'_neutral':
        raise CapabilityError('ARM_FRAME_MISMATCH', 'frame must match arm')
    self.check_calibration()
    if args['calibration_id'] != self.calibration_id:
        raise CapabilityError('CALIBRATION_MISMATCH', 'Use this session calibration_id')
    self.select_arm(args['arm'])
    interface = verify(self.robot)
    start = self.current()
    self.check_calibrated_body(start)
    commands = {}
    for side in ('left','right'):
        commands[side] = feedback(self.robot, side)
        kin = self.models[side][0]
        error = pose_error(commands[side], kin.neutral_pose([start[n] for n in kin.names]))
        if error['position_error_m'] > .003 or error['orientation_error_deg'] > 1.:
            raise CapabilityError('FRAME_MISMATCH', 'End-pose feedback differs from neutral link6 FK')
    kin, tcp = self.models[args['arm']]
    base_neutral = base_to_arm(self.xml, args['arm'], start) @ kin.zero
    initial = base_neutral @ commands[args['arm']] @ tcp
    target = target_pose(base_neutral, args['position_m'], args['quaternion_xyzw'])
    ramp = PoseRamp(initial, target, args.get('speed_m_s', .02))
    return dict(arm=args['arm'], start=start, commands=commands, ramp=ramp,
                tcp=tcp, base_neutral=base_neutral, target_command=command_pose(target,base_neutral,tcp),
                gripper_start=self.gripper.state()['position_rad'],
                summary=dict(interface, arm=args['arm'], frame=args['frame'], input_xyz_m=args['position_m'],
                    offset_m=[0.,0.,0.], quaternion_xyzw=args['quaternion_xyzw'], duration_s=ramp.duration,
                    speed_m_s=args.get('speed_m_s',.02), start_tcp_base=initial.tolist(), target_tcp_base=target.tolist()))


def move_target(self, prepared):
    import uuid
    from bright2.contracts import atomic_json
    from bright2.adapters.ex001.direct import run
    artifact = 'executions/'+uuid.uuid4().hex+'.json'
    event = dict(kind='motion.move_target', summary=prepared['summary'], status='started')
    atomic_json(self.work / artifact, event)
    try:
        feedback = run(self, prepared, event)
        event['status'] = 'motion_complete'
        self.refresh_state()
        return dict(arm=prepared['arm'], artifact=artifact, summary=prepared['summary'], feedback=feedback,
                    motion_complete=True, task_success=None, grasp_confirmed=False)
    except Exception as exc:
        event.update(status='failed', error=str(exc))
        raise
    finally:
        atomic_json(self.work / artifact, event)
