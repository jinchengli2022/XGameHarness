"""Case 1 cup operations consume reviewed session plans, one stage per call."""
from bright2.contracts import ID, obj, capability
from bright2.capabilities.task import PLAN_INPUT, CONFIRM_INPUT

LIMITATIONS = ['operator-supervised Case 1 only; explicit human checkpoints',
              'one stage per call, not an automatic composite motion', 'physical acceptance pending']
CAPABILITIES = [capability('cup.plan_grasp', '规划 Case 1 下一个抓盅阶段', 'plan', PLAN_INPUT,
    source='capabilities.task.plan', checks=['current grasp stage', 'session one-use plan'], limitations=LIMITATIONS)]
for name, description in [('cup.grasp', '执行一个抓盅阶段'), ('cup.cover_die', '执行一个移到白骰上方/罩骰阶段'),
                          ('cup.reveal', '执行沿桌面法线垂直揭盅'), ('cup.place', '执行一个回位/放置/释放/撤离阶段')]:
    CAPABILITIES.append(capability(name, description, 'motion', obj({'plan_id': ID}, ['plan_id']),
        source='capabilities.task.execute', checks=['plan executor matches current task stage',
            'live FK constraints; operator verifies physical outcome'], limitations=LIMITATIONS))
CAPABILITIES.append(capability('grasp.verify', '记录闭合/提起后的现场人工抓稳确认', 'state', CONFIRM_INPUT,
    source='capabilities.task.confirm', checks=['matching close/lift checkpoint', 'fresh image and stable feedback'],
    limitations=['human_operator evidence; no automatic grip sensor', 'does not change gripper.command semantics']))
CAPABILITIES += [{'name': 'cup.upright',
  'description': '扶正侧倒骰盅',
  'implementation': 'not_implemented',
  'effect': 'motion',
  'handler': 'placeholder',
  'input_schema': {'type': 'object',
                   'properties': {'observation_id': {'type': 'string',
                                                     'pattern': '[A-Za-z0-9][A-Za-z0-9_-]{0,79}'}},
                   'required': ['observation_id'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': True,
  'source': '',
  'success_checks': [],
  'limitations': ['缺重定向技能及杯口朝向检查'],
  'validation': 'not_implemented'},
 {'name': 'cup.shake_on_table',
  'description': '贴桌往复摇骰至少两次',
  'implementation': 'not_implemented',
  'effect': 'motion',
  'handler': 'placeholder',
  'input_schema': {'type': 'object',
                   'properties': {'roll_id': {'type': 'string', 'pattern': '[A-Za-z0-9][A-Za-z0-9_-]{0,79}'},
                                  'cycles': {'type': 'integer', 'minimum': 2, 'maximum': 8}},
                   'required': ['roll_id', 'cycles'],
                   'additionalProperties': False},
  'requires_session': False,
  'requires_execute': True,
  'source': '',
  'success_checks': [],
  'limitations': ['摇动内核已有；贴桌、负载和投掷合规未验收'],
  'validation': 'not_implemented'}]
