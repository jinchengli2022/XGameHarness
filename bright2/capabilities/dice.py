"""dice capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'dice.read_top_face',
  'description': '读取静止白骰朝上点数',
  'implementation': 'not_implemented',
  'effect': 'read',
  'handler': 'placeholder',
  'input_schema': {'type': 'object',
                   'properties': {'observation_id': {'type': 'string',
                                                     'pattern': '[A-Za-z0-9][A-Za-z0-9_-]{0,79}'}},
                   'required': ['observation_id'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': '',
  'success_checks': [],
  'limitations': ['位姿响应没有点数接口；缺多帧一致性检查'],
  'validation': 'not_implemented'},
 {'name': 'roll.verify',
  'description': '核验整轮投掷合规',
  'implementation': 'not_implemented',
  'effect': 'read',
  'handler': 'placeholder',
  'input_schema': {'type': 'object',
                   'properties': {'roll_id': {'type': 'string', 'pattern': '[A-Za-z0-9][A-Za-z0-9_-]{0,79}'}},
                   'required': ['roll_id'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': '',
  'success_checks': [],
  'limitations': ['缺贴桌和未飞出等过程证据'],
  'validation': 'not_implemented'}]

# The Case 1 target selector deliberately records an explicit human identity check.
from bright2.contracts import ID, BOOL, obj, capability
CAPABILITIES.append(capability('dice.select_white', '登记新鲜白骰定位与现场人工身份确认', 'state',
    obj({'observation_id': ID, 'operator': ID, 'white_confirmed': BOOL},
        ['observation_id', 'operator', 'white_confirmed']), source='capabilities.dice.select_white',
    checks=['fresh same-session white_die observation', 'explicit operator identity attestation'],
    limitations=['human identity evidence; no autonomous colour classifier', 'Case 1 single white die only']))


def select_white(self, args):
    from bright2.capabilities.task import object_observation
    from bright2.contracts import CapabilityError, atomic_json
    if getattr(self, 'case1', None): raise CapabilityError('TASK_ACTIVE', 'Target is immutable for this Case 1 session')
    if not args['white_confirmed']: raise CapabilityError('IDENTITY_UNCONFIRMED', 'Operator must identify the white die')
    observed = object_observation(self, args['observation_id'], 'white_die')
    data = dict(observation_id=args['observation_id'], operator=args['operator'], identity_source='human_operator',
                calibration_id=self.calibration_id, object='white_die', white_confirmed=True)
    self.case1_die = data
    artifact = 'observations/'+args['observation_id']+'/identity.json'
    atomic_json(self.work / artifact, data)
    return dict(data, artifact=artifact)
