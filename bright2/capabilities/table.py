"""table capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'table.estimate',
  'description': '获取可供任务使用的桌面法线和有效边界',
  'implementation': 'not_implemented',
  'effect': 'read',
  'handler': 'placeholder',
  'input_schema': {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False},
  'requires_session': False,
  'requires_execute': False,
  'source': '',
  'success_checks': [],
  'limitations': ['已有 ArUco 测量，尚未接入任务几何及边界验收'],
  'validation': 'not_implemented'}]
