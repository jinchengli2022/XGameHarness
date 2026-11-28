"""frames capability contracts and implementations; imports stay side-effect free."""

CAPABILITIES = [{'name': 'frames.transform',
  'description': '在当前会话同一候选标定中换算三维点或位姿',
  'implementation': 'available',
  'effect': 'read',
  'handler': 'session',
  'input_schema': {'type': 'object',
                   'properties': {'from_frame': {'type': 'string',
                                                 'enum': ['head_camera',
                                                          'left_neutral',
                                                          'right_neutral']},
                                  'to_frame': {'type': 'string',
                                               'enum': ['head_camera', 'left_neutral', 'right_neutral']},
                                  'point_m': {'type': 'array',
                                              'items': {'type': 'number'},
                                              'minItems': 3,
                                              'maxItems': 3},
                                  'pose': {'type': 'array',
                                           'items': {'type': 'array',
                                                     'items': {'type': 'number'},
                                                     'minItems': 4,
                                                     'maxItems': 4},
                                           'minItems': 4,
                                           'maxItems': 4},
                                  'calibration_id': {'type': 'string', 'pattern': '[a-f0-9]{64}'}},
                   'required': ['from_frame', 'to_frame', 'calibration_id'],
                   'additionalProperties': False},
  'requires_session': True,
  'requires_execute': False,
  'source': 'coordinate_frames.rigid / calibration/head-camera-pairs-20261127.json',
  'success_checks': ['exactly one of point_m/pose',
                     'matching calibration_id',
                     'fixed calibrated body pose'],
  'limitations': ['geometry only; does not establish object freshness or motion feasibility',
                  'no legacy FrameSnapshot mixing'],
  'validation': 'existing_kernel; adapter evidence and limits: docs/STATUS.md'}]

def transform(self, args):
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
    if ('point_m' in args) == ('pose' in args):
        raise CapabilityError('INVALID_INPUT', 'Provide exactly one of point_m and pose')
    self.check_calibration()
    self.check_calibrated_body(self.current())
    if args['calibration_id'] != self.calibration_id:
        raise CapabilityError('CALIBRATION_MISMATCH', "Use this session's calibration_id")
    frames = {'head_camera': np.eye(4)}
    frames.update({s + '_neutral': rigid(self.solution['pairs'][s]['robot_mapping_candidate']['T_head_neutral_candidate']) for s in ('left', 'right')})
    matrix = np.linalg.inv(frames[args['to_frame']]) @ frames[args['from_frame']]
    value = {'point_m': (matrix @ np.r_[args['point_m'], 1.0])[:3].tolist()} if 'point_m' in args else {'pose': (matrix @ rigid(args['pose'])).tolist()}
    return dict(value, from_frame=args['from_frame'], to_frame=args['to_frame'], calibration_id=self.calibration_id, motion_authorized=False)
