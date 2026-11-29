"""Locate the scored die in its saved RGB-D frame, then cover that position."""
import time
import uuid

from bright2.contracts import CapabilityError, atomic_json, loads, result


def capture_scored_frame(controller, request_id):
    from types import SimpleNamespace
    from bright2.adapters.ex001.observation import match_capture

    backend = controller.backend
    initial = backend.current()
    backend.check_calibration()
    backend.check_calibrated_body(initial)
    initial_stamp = backend.fresh_snapshot()['stamp']
    oid = 'o-' + uuid.uuid4().hex
    if controller.publish:
        controller.publish(dict(step='observation.capture', phase='running', request=request_id))
    meta = controller.host('dice.capture_rgbd', monitor=backend, observation_id=oid)
    capture = match_capture(
        SimpleNamespace(messages=backend.robot.messages, initial=initial),
        meta, backend.solution, controller.job['settings'], initial_stamp,
    )
    data = dict(
        observation_id=oid, timestamp_s=meta['timestamp_ms'] / 1000.,
        frame_id=meta['frame_id'], calibration_id=backend.calibration_id,
        camera=capture['camera'], joints=capture['joints'], skew_ms=capture['skew_ms'],
        capture_joint_deltas=capture['joint_deltas'],
        image_artifact=f'observations/{oid}/head.jpg',
        rgbd_artifact=f'observations/{oid}/rgbd.json',
        depth_artifact=f'observations/{oid}/depth.png' if 'depth' in meta else None,
        source='posebridge_rgbd_capture', motion_authorized=False,
    )
    atomic_json(backend.work / 'observations' / oid / 'observation.json', data)
    if not hasattr(backend, 'captured_images'):
        backend.captured_images = {}
    backend.captured_images[oid] = dict(captured_at=time.monotonic(), data=data)
    reply = result(dict(request_id=request_id, capability='observation.capture'), 'observed', data=data)
    atomic_json(backend.work / 'requests' / (request_id + '.json'), reply)
    if controller.publish:
        controller.publish(dict(step='observation.capture', phase='observed', request=request_id,
                                details=dict(observation_id=oid)))
    return reply


def depth_center(folder, segmentation):
    """Back-project saved depth samples inside the SAM mask into RGB coordinates."""
    import cv2
    import numpy as np
    from scipy.spatial.transform import Rotation

    meta = loads((folder / 'rgbd.json').read_bytes())
    with np.load(folder / segmentation, allow_pickle=False) as output:
        logits = output['pred_masks'][0, 0]
        score = float(output['scores'].reshape(-1)[0])
    mask = cv2.resize(logits, (meta['width'], meta['height']), interpolation=cv2.INTER_LINEAR) > 0
    rows, cols = np.nonzero(mask)
    if not len(rows):
        raise CapabilityError('DICE_MASK_EMPTY', '读点原图没有返回骰子掩码')
    if 'depth' not in meta:
        raise CapabilityError('DICE_FRAME_DEPTH_MISSING', '读点原图没有配对深度，不能生成三维位置')
    depth = cv2.imread(str(folder / 'depth.png'), cv2.IMREAD_UNCHANGED)
    if depth is None:
        raise CapabilityError('DICE_FRAME_DEPTH_MISSING', '读点原图的深度文件无法读取')
    depth_meta = meta['depth']
    ys, xs = np.nonzero(depth)
    if not len(ys):
        raise CapabilityError('DICE_FRAME_DEPTH_EMPTY', '读点原图的深度没有有效测量')
    pixels = np.column_stack((xs, ys)).astype(float)
    rays = cv2.undistortPoints(pixels.reshape(-1, 1, 2),
        np.asarray(depth_meta['k']).reshape(3, 3), np.asarray(depth_meta['d'])).reshape(-1, 2)
    points = np.column_stack((rays, np.ones(len(rays)))) * (depth[ys, xs, None] * .001)
    points = points @ Rotation.from_quat(depth_meta['rotation_xyzw']).as_matrix().T
    points += depth_meta['translation_m']
    points = points[points[:, 2] > 0]
    if not len(points):
        raise CapabilityError('DICE_FRAME_DEPTH_EMPTY', '读点原图的深度没有相机前方的点')
    projected, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3),
        np.asarray(meta['k']).reshape(3, 3), np.asarray(meta['d']))
    projected = projected.reshape(-1, 2)
    integer = np.rint(projected).astype(int)
    inside = ((integer[:, 0] >= 0) & (integer[:, 0] < meta['width']) &
              (integer[:, 1] >= 0) & (integer[:, 1] < meta['height']))
    points, projected, integer = points[inside], projected[inside], integer[inside]
    covered = mask[integer[:, 1], integer[:, 0]]
    points, projected, integer = points[covered], projected[covered], integer[covered]
    if not len(points):
        raise CapabilityError('DICE_MASK_DEPTH_EMPTY', '骰子掩码内没有同帧深度点')
    # Multiple depth samples can project to one RGB pixel; retain its front surface.
    pixel_ids = integer[:, 1] * meta['width'] + integer[:, 0]
    order = np.lexsort((points[:, 2], pixel_ids))
    _, first = np.unique(pixel_ids[order], return_index=True)
    visible = order[first]
    points, projected, integer = points[visible], projected[visible], integer[visible]
    center_pixel = np.array([cols.mean(), rows.mean()])
    nearest = np.argmin(np.sum((projected - center_pixel) ** 2, axis=1))
    return points[nearest], integer[nearest].tolist(), score


def locate_scored_die(controller, request_id, observation_id, *, bbox=None):
    import cv2
    import numpy as np
    from bright2.adapters.ex001.observation import checked_compute
    from bright2.core.frames import rigid

    backend = controller.backend
    folder = backend.work / 'observations' / observation_id
    capture = loads((folder / 'observation.json').read_bytes())
    attempts = []
    for label, prompt in (('white', 'white dice'), ('dice', 'dice')):
        if controller.publish:
            controller.publish(dict(step='perception.locate_scored_die', phase='running', request=request_id,
                                    current_action='用读点原图定位白骰' if label == 'white' else '用骰子提示词重试同一张图',
                                    next_action='根据识别位置盖回骰盅'))
        try:
            artifact = controller.host('dice.segment_saved', monitor=backend,
                observation_id=observation_id, prompt=prompt, label=label, bbox=bbox)
            point, pixel, score = checked_compute(backend.robot,
                lambda: depth_center(folder, artifact['segmentation_file']))
        except (CapabilityError, OSError, ValueError, KeyError, TypeError, cv2.error) as exc:
            attempts.append(dict(prompt=prompt, status='failed',
                                 error=dict(code=getattr(exc, 'code', 'DICE_POSE_FAILED'), message=str(exc))))
            continue
        frames = {'head_camera': {'xyz_m': point.tolist()}}
        for side in ('left', 'right'):
            mapping = backend.solution['pairs'][side]['robot_mapping_candidate']
            neutral = np.linalg.inv(rigid(mapping['T_head_neutral_candidate'])) @ np.r_[point, 1.]
            frames[side + '_neutral'] = {'xyz_m': neutral[:3].tolist()}
        attempts.append(dict(prompt=prompt, status='observed', detection_score=score))
        data = dict(observation_id=observation_id, request_id=request_id,
                    timestamp_ms=capture['timestamp_s'] * 1000., calibration_id=capture['calibration_id'],
                    frame_id=capture['frame_id'], object_frames=frames, center_camera_m=point.tolist(),
                    center_pixel=pixel, orientation_available=False, position_semantics='visible_surface_sample',
                    prompt=prompt, pose_attempts=attempts, image_artifact=capture['image_artifact'],
                    depth_artifact=capture['depth_artifact'], source='scored_frame_sam3_depth')
        reply = result(dict(request_id=request_id, capability='perception.locate_scored_die'), 'observed', data=data)
        atomic_json(backend.work / 'requests' / (request_id + '.json'), reply)
        if controller.publish:
            controller.publish(dict(step='perception.locate_scored_die', phase='observed', request=request_id,
                                    details=dict(observation_id=observation_id, prompt=prompt),
                                    current_action='已从读点原图定位白骰', next_action='根据识别位置盖回骰盅'))
        return data
    error = CapabilityError('SCORED_DIE_POSE_FAILED', '白色骰子和骰子提示词均未取得读点原图中的三维位置',
                            data=dict(observation_id=observation_id, pose_attempts=attempts))
    from bright2.contracts import failure
    atomic_json(backend.work / 'requests' / (request_id + '.json'),
                failure(dict(request_id=request_id, capability='perception.locate_scored_die'), error))
    raise error


def replace_over_scored_die(controller, request_id, arm, observation_id, *, bbox=None, pose=None):
    import numpy as np
    from atomic.reveal_and_read_dice.lift_cup import replace_cup
    from bright2.core.motion.geometry import base_to_arm

    if pose is None:
        pose = locate_scored_die(controller, request_id + '-cover-die', observation_id, bbox=bbox)
    backend = controller.backend
    kin, _ = backend.models[arm]
    point = np.r_[pose['object_frames'][arm + '_neutral']['xyz_m'], 1.]
    die_base = (base_to_arm(backend.xml, arm, backend.current()) @ kin.zero @ point)[:3]
    replaced = replace_cup(controller, request_id, arm, execute=True,
                           target_die_base_m=die_base.tolist())
    return replaced, pose
