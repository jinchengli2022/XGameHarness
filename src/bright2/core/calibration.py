"""Shared calibration math and capture validation; no CLI or robot side effects."""
import json
import numpy as np
import math



MARKER_POINTS = np.array([[-.025,.025,0],[.025,.025,0],[.025,-.025,0],[-.025,-.025,0]])

def estimate_marker(corners, k, d, model):
    import cv2
    corners = np.asarray(corners, dtype=np.float64).reshape(4,1,2)
    if model == "fisheye":
        normalized = cv2.fisheye.undistortPoints(corners,k,d.reshape(4,1))
    elif model == "pinhole":
        normalized = cv2.undistortPoints(corners,k,d)
    else:
        raise ValueError("unsupported lens model")
    result = cv2.solvePnPGeneric(MARKER_POINTS,normalized,np.eye(3),None,flags=cv2.SOLVEPNP_IPPE_SQUARE)
    candidates = []
    for rvec,tvec in zip(result[1],result[2]):
        r = cv2.Rodrigues(rvec)[0]
        t = tvec.reshape(3)
        points = MARKER_POINTS @ r.T + t
        if (points[:,2] <= 0).any() or np.dot(r[:,2],t) >= 0:
            continue
        predicted = project(points,k,d,model)
        error = float(np.sqrt(np.mean(np.sum((predicted-corners.reshape(4,2))**2,axis=1))))
        candidates.append((error,transform(r,t)))
    if not candidates:
        raise ValueError("no positive-depth front-facing pose")
    return sorted(candidates,key=lambda item:item[0])

def pose_delta(a,b):
    import cv2
    return {"translation_mm":float(np.linalg.norm(a[:3,3]-b[:3,3])*1000),
            "rotation_deg":float(np.rad2deg(np.linalg.norm(cv2.Rodrigues(a[:3,:3].T@b[:3,:3])[0])))}

def detect(image):
    import cv2
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),params)
    corners,ids,_ = detector.detectMarkers(image)
    indices = [] if ids is None else np.flatnonzero(ids.flatten()==0)
    if len(indices)!=1:
        raise ValueError("exactly one ID 0 marker must be independently detected")
    return corners[int(indices[0])].reshape(4,2).astype(float)

def model(view):
    return np.array(view["K"],dtype=float),np.array(view["D"],dtype=float),view["model"]

def projection_error(camera_marker,corners,view):
    p = MARKER_POINTS @ camera_marker[:3,:3].T + camera_marker[:3,3]
    predicted = project(p,*model(view))
    if predicted is None:
        raise ValueError("marker projected behind camera")
    return float(np.sqrt(np.mean(np.sum((predicted-corners)**2,axis=1)))),predicted




def save_json(path, data):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    temporary.replace(path)

def pose_difference(a, b):
    distance = math.sqrt(sum((a[i][3] - b[i][3]) ** 2 for i in range(3)))
    # trace(Ra.T Rb) is the Frobenius inner product.
    cosine = (sum(a[i][j] * b[i][j] for i in range(3) for j in range(3)) - 1) / 2
    return distance, math.degrees(math.acos(max(-1., min(1., cosine))))

def assess(data, reference, previous_stamps):
    """Accept each camera pair separately; reject incompatible static setups."""
    reasons = []
    views = data['views']
    stamps = {name: view['image_stamp'] for name, view in views.items()}
    if not all(math.isfinite(value) for value in stamps.values()):
        reasons.append('图像时间戳无效')
    if previous_stamps and any(stamps[n] <= previous_stamps[n] for n in stamps):
        reasons.append('图像时间戳未更新')
    skews = [v['skew_ms'] for v in views.values()] + list(data['image_state_skews_ms'].values())
    if any(not math.isfinite(v) or v < 0 or v > 80 for v in skews):
        reasons.append('图像/机械臂时间差超过 80 ms 或无效')
    joint_skews = {name: abs(state['stamp'] - data['stamp']) * 1000
                   for name, state in data['robot_configuration'].items()}
    if any(not math.isfinite(v) or v > 200 for v in joint_skews.values()):
        reasons.append('头部/升降反馈不够新鲜（超过 200 ms）')
    if reference:
        if data['source_sha256'] != reference['source_sha256']:
            reasons.append('标定文件发生变化')
        for name in ('head', 'left', 'right'):
            if any(views[name][k] != reference['views'][name][k] for k in ('K', 'D', 'model')):
                reasons.append(f'{name} 相机内参发生变化')
        for side in ('left', 'right'):
            distance, angle = pose_difference(data['T_head_frame'][side + '_link6'],
                                              reference['T_head_frame'][side + '_link6'])
            if not math.isfinite(distance + angle) or distance > .002 or angle > .5:
                reasons.append(f'{side} 臂相对本轮起点发生变化（>2 mm 或 >0.5°）')
        for name, tolerance in (('head', math.radians(.2)), ('lift', .001)):
            now = data['robot_configuration'][name]
            old = reference['robot_configuration'][name]
            if now['names'] != old['names'] or len(now['position']) != len(old['position']):
                reasons.append(f'{name} 反馈格式发生变化')
            elif any(not math.isfinite(x - y) or abs(x - y) > tolerance
                     for x, y in zip(now['position'], old['position'])):
                reasons.append(f'{name} 相对本轮起点发生变化')
    visible = {name: bool(views[name]['marker_id_0_detected']) for name in ('head', 'left', 'right')}
    if visible['head']:
        errors = data.get('marker', {}).get('candidate_errors_px', [])
        if not errors or not math.isfinite(errors[0]) or errors[0] > 1.5:
            reasons.append('头部标记姿态拟合误差过大或缺失')
    valid = {side: not reasons and visible['head'] and visible[side] for side in ('left', 'right')}
    return {'visible': visible, 'valid_pairs': valid, 'reasons': reasons,
            'joint_skews_ms': joint_skews}, stamps

def totals(session):
    result = {role: {side: 0 for side in ('left', 'right')} for role in ('fit', 'validation')}
    for position in session['positions']:
        if position.get('excluded') or position['status'] != 'complete':
            continue
        for side in ('left', 'right'):
            if position['valid_counts'][side] >= session['min_valid']:
                result[position['role']][side] += 1
    return result

def project(points,k,d,model):
    import cv2
    points=np.asarray(points,dtype=np.float64).reshape(-1,1,3)
    if (points[:,:,2]<=0).any():
        return None
    if model=="fisheye":
        return cv2.fisheye.projectPoints(points,np.zeros(3),np.zeros(3),k,d.reshape(4,1))[0].reshape(-1,2)
    return cv2.projectPoints(points,np.zeros(3),np.zeros(3),k,d)[0].reshape(-1,2)

def transform(rotation=None, translation=None):
    result = np.eye(4)
    if rotation is not None:
        result[:3, :3] = rotation
    if translation is not None:
        result[:3, 3] = translation
    return result

def mean_pose(poses):
    u, _, vt = np.linalg.svd(np.mean([p[:3, :3] for p in poses], axis=0))
    rotation = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    return transform(rotation, np.mean([p[:3, 3] for p in poses], axis=0))

def quaternion_pose(position, quaternion):
    q = np.asarray(quaternion, dtype=float)
    if not np.isfinite(q).all() or np.linalg.norm(q) < 1e-8:
        raise ValueError("invalid state quaternion")
    x, y, z, w = q / np.linalg.norm(q)
    rotation = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])
    if not np.isfinite(position).all():
        raise ValueError("invalid state position")
    return transform(rotation, position)

def fit_marker(corners, k, distortion, size):
    import cv2
    half = size / 2
    points = np.array([[-half, half, 0], [half, half, 0],
                       [half, -half, 0], [-half, -half, 0]], dtype=np.float64)
    result = cv2.solvePnPGeneric(points, corners, k, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    candidates = []
    for rvec, tvec in zip(result[1], result[2]):
        rotation = cv2.Rodrigues(rvec)[0]
        pose = transform(rotation, tvec.reshape(3))
        camera_points = points @ rotation.T + tvec.reshape(3)
        if camera_points[:, 2].min() <= 0 or np.dot(rotation[:, 2], tvec.reshape(3)) >= 0:
            continue
        projection = cv2.projectPoints(points, rvec, tvec, k, distortion)[0].reshape(4, 2)
        error = float(np.sqrt(np.mean(np.sum((projection-corners)**2, axis=1))))
        candidates.append((error, pose))
    if not candidates:
        raise ValueError("no positive-depth, front-facing marker solution")
    candidates.sort(key=lambda item: item[0])
    return candidates[0][1], [item[0] for item in candidates]


def validate_urdf_model(solution, xml):
    """A frozen transform belongs to exactly one robot_description."""
    import hashlib
    if solution.get('status') == 'urdf_fixed_camera':
        if hashlib.sha256(xml.encode()).hexdigest() != solution['robot_model_sha256']:
            raise ValueError('URDF changed; run tools/calibration/update_urdf.sh again')


def validate_fixed_body(solution, state):
    """Check only movable ancestors of the head camera and arm bases, not arms."""
    for name, joint in solution['fixed_body'].items():
        value = state.get(name)
        tolerance = .001 if joint['type'] == 'prismatic' else math.radians(.2)
        if value is None or not math.isfinite(value) or abs(value - joint['position']) > tolerance:
            raise ValueError(f'{name} differs from URDF snapshot; run tools/calibration/update_urdf.sh again')


def build_urdf_calibration(xml, joints, camera, tcp_xyz, tcp_sha256):
    """T_head_neutral = inv(T_base_optical) @ T_base_arm @ FK_arm(0).

    Neutral is the zero-angle link6 frame used by EX001 feedback, NOT arm base.
    The gripper centre is supplied by the manufacturer's TCP file separately.
    """
    import hashlib
    from bright2.core.motion.geometry import base_to_frame, frame_chain
    from bright2.core.kinematics import ArmKinematics
    from bright2.core.frames import rigid
    head = camera['frame_id']
    if head != 'camera_head_front_color_optical_frame':
        raise ValueError('expected head RGB optical frame, not camera housing/depth frame')
    k = np.asarray(camera['K'], dtype=float)
    if (k.shape != (3, 3) or not np.isfinite(k).all() or k[0, 0] <= 0 or k[1, 1] <= 0
            or not np.isfinite(camera['D']).all() or camera['width'] <= 0 or camera['height'] <= 0
            or camera['distortion_model'] not in ('plumb_bob', 'rational_polynomial')):
        raise ValueError('invalid head CameraInfo')
    frames = [head, 'left_arm_base_link', 'right_arm_base_link']
    fixed_body = {}
    for frame in frames:
        for joint in frame_chain(xml, frame):
            if joint.get('type') != 'fixed':
                name = joint.get('name')
                if joint.find('mimic') is not None:
                    raise ValueError('mimic body joints are unsupported')
                fixed_body[name] = {'type': joint.get('type'), 'position': float(joints[name])}
    head_pose = base_to_frame(xml, head, joints)
    offset = np.asarray(tcp_xyz, dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError('invalid gripper TCP')
    tcp = np.eye(4); tcp[:3, 3] = offset
    pairs = {}
    for side in ('left', 'right'):
        neutral = base_to_frame(xml, side + '_arm_base_link', joints) @ ArmKinematics(xml, side).zero
        pairs[side] = {'robot_mapping_candidate': {
            'T_head_neutral_candidate': rigid(np.linalg.inv(head_pose) @ neutral).tolist(),
            'T_link6_tcp_assumed': tcp.tolist()}}
    solution = {'schema_version': 1, 'status': 'urdf_fixed_camera', 'source': 'robot_description',
                'robot_model_sha256': hashlib.sha256(xml.encode()).hexdigest(),
                'camera_frame': head, 'fixed_body': fixed_body,
                'T_base_head': head_pose.tolist(), 'pairs': pairs,
                'reference_snapshot': {'source_sha256': {'gripper_tcp.yaml': tcp_sha256},
                    'views': {'head': camera}, 'joints': dict(joints)},
                'limitations': ['Nominal URDF geometry; physical accuracy has not been measured.',
                    'Legacy matrix field names retained for existing coordinate consumers.',
                    'TCP centre comes from gripper_tcp.yaml, not a URDF fingertip link.']}
    validate_fixed_body(solution, joints)
    return solution
