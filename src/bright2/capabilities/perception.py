"""perception capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'perception.locate_object',
  'description': '通过 PoseBridge 读取骰盅位姿或白骰可见表面三维点，并转换到双臂 neutral',
  'implementation': 'available',
  'effect': 'read',
  'handler': 'perception',
  'input_schema': {'type': 'object',
                   'properties': {'object': {'type': 'string', 'enum': ['dice_cup', 'white_die']},
                                  'require_depth': {'type': 'boolean'}},
                   'required': ['object'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': 'bright2.adapters.posebridge.client.request_pose / bright2.adapters.ex001.observation.match_capture',
  'success_checks': ['new timestamped observation',
                     'stationary body and arms',
                     'calibration fingerprints',
                     'object/frame/rigid pose or finite depth center',
                     'require_depth defaults true: pose_validation.status=accepted'],
  'limitations': ['object pose is not a grasp target',
                  'white_die center has no orientation and is not the geometric center',
                  'cup matrix origin follows cup_origin_offset_from_base_m; do not add offset twice',
                  'no pip-count result',
                  'physical accuracy not certified',
                  'requires lift=0.40, head pitch=0.24/yaw=0',
                  'observation expires; no motion authorization'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'}]

CAPABILITIES.append({
    'name': 'perception.recognize_dice',
    'description': '识别同一次运行采集的头部图像中的白骰顶面点数及二维位置',
    'implementation': 'available',
    'effect': 'read',
    'handler': 'dice_recognition',
    'input_schema': {
        'type': 'object',
        'properties': {
            'observation_id': {'type': 'string', 'pattern': 'o-[a-f0-9]{32}'},
            'include_annotated': {'type': 'boolean'},
        },
        'required': ['observation_id'],
        'additionalProperties': False,
    },
    'requires_session': False,
    'requires_execute': False,
    'source': 'bright2.adapters.dice_recognition.request_dice',
    'success_checks': ['captured JPEG from the same run', 'valid dice recognition response'],
    'limitations': ['head-camera image only', '2D image coordinates', 'uncertain pips remain null'],
    'validation': 'read-only HTTP integration: docs/STATUS.md',
})


def finish_observation(self, context, response):
    import time
    from types import SimpleNamespace
    import numpy as np
    from bright2.adapters.posebridge.validation import convert_object
    from bright2.adapters.posebridge.validation import validate_result
    from bright2.adapters.ex001.observation import check_age
    from bright2.adapters.ex001.observation import check_stationary
    from bright2.adapters.ex001.observation import match_capture
    from bright2.contracts import CapabilityError
    from bright2.contracts import atomic_json
    self.robot.spin()
    if time.monotonic() > context["expires"]:
        raise CapabilityError("OBSERVATION_EXPIRED", "Request a new observation")
    check_stationary(self.robot.check_body(), context["initial"])
    self.check_calibration()
    expected = {"dice_cup": "骰盅", "white_die": "白色大骰子"}[context["object"]]
    settings = context["settings"]
    pose = validate_result(response, settings, expected_object=expected)
    if pose is None:
        raise CapabilityError("NO_VALID_POSE", "PoseBridge did not return an estimated pose",
                              data={"observation_status": response["status"], "request_id": response["request_id"]})
    quality = response.get("pose_validation")
    depth_verified = isinstance(quality, dict) and quality.get("status") == "accepted"
    if context["require_depth"] and not depth_verified:
        raise CapabilityError("POSE_QUALITY_UNVERIFIED", "Depth-supported accepted pose required; no motion target produced",
                              data={"request_id": response["request_id"], "pose_validation": quality})
    monitor = SimpleNamespace(messages=self.robot.messages, initial=context["initial"])
    capture = match_capture(monitor, response, self.solution, settings, context["initial_stamp"])
    age = check_age(capture, settings)
    data = convert_object(response, settings, self.solution, expected_object=expected)
    data.update(observation_id=context["token"], request_id=response["request_id"],
                timestamp_ms=response["timestamp_ms"], observation_age_s=age,
                calibration_id=self.calibration_id, depth_verified=depth_verified,
                pose_validation=quality, motion_authorized=False, frame_id=response["frame_id"])
    atomic_json(self.work / "observations" / context["token"] / "pose.json", data)
    if not hasattr(self, 'object_observations'):
        self.object_observations = {}
    self.object_observations[context['token']] = {
        'data': data, 'object': context['object'], 'initial': dict(context['initial']),
        'expires': time.monotonic() + max(0., settings['max_pose_age_s']-age)}
    return data

def read(self, name, args):
    import time
    import uuid
    import numpy as np
    from bright2.core.frames import rigid
    from bright2.adapters.posebridge.settings import validate_posebridge
    from bright2.contracts import BOOL
    from bright2.contracts import ID
    from bright2.contracts import enum
    from bright2.contracts import obj
    from bright2.contracts import CapabilityError
    from bright2.contracts import validate
    if name == '_perception.begin':
        validate(args, obj({'object': enum('dice_cup', 'white_die'), 'require_depth': BOOL, 'settings': {'type': 'object', 'additionalProperties': True}}, ['object', 'require_depth', 'settings']))
        settings = validate_posebridge(args['settings'])
        settings['target_offset_object_m'] = None
        self.check_calibration()
        initial = self.current()
        self.check_calibrated_body(initial)
        snap = self.fresh_snapshot()
        token = 'o-' + uuid.uuid4().hex
        self.observation = {'token': token, 'initial': initial, 'initial_stamp': snap['stamp'], 'settings': settings, 'object': args['object'], 'require_depth': args['require_depth'], 'expires': time.monotonic() + settings['timeout_s'] + 45}
        return {'observation_token': token, 'calibration_id': self.calibration_id}
    if name in ('_perception.abort', '_perception.finish'):
        schema = obj({'token': ID, 'response': {'type': 'object', 'additionalProperties': True}}, ['token'])
        validate(args, schema)
        if not self.observation or self.observation['token'] != args['token']:
            raise CapabilityError('OBSERVATION_INVALID', 'Observation lease expired, failed or belongs to another request')
        (context, self.observation) = (self.observation, None)
        if name == '_perception.abort':
            return {'aborted': True}
        if 'response' not in args:
            raise CapabilityError('INVALID_INPUT', 'Missing response')
        return self.finish_observation(context, args['response'])
    raise CapabilityError("UNKNOWN_CAPABILITY", "Unsupported observation operation")
