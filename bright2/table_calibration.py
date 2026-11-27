"""Read-only ArUco table survey. No publishers, motion services or API calls.

T_A_B maps coordinates in B into A. Saved arm transforms reproduce the vendor
projection utility; they are provisional until TCP/hand-eye checks are passed.
"""
import argparse
from collections import deque
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import time

import numpy as np


def transform(rotation=None, translation=None):
    result = np.eye(4)
    if rotation is not None:
        result[:3, :3] = rotation
    if translation is not None:
        result[:3, 3] = translation
    return result


def table_from_marker(camera_from_marker, height):
    # Marker is +height above the physical table. Table origin is directly
    # below marker center along -marker Z; axes remain marker-aligned.
    return camera_from_marker @ transform(translation=[0, 0, -height])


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


def capture(settings):
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
    from geometry_msgs.msg import PoseStamped

    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, settings["dictionary"])), params)
    images = deque(maxlen=60)
    poses = {side: deque(maxlen=300) for side in ("left", "right")}
    info, joints = {}, {}
    stamp = lambda msg: msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    def arm(side, msg):
        p, q = msg.pose.position, msg.pose.orientation
        poses[side].append((stamp(msg), quaternion_pose([p.x,p.y,p.z],[q.x,q.y,q.z,q.w]), msg.header.frame_id))
    def state(name, msg):
        joints[name] = {"stamp": stamp(msg), "names": list(msg.name), "position": list(msg.position)}
    rclpy.init()
    node = rclpy.create_node("bright2_table_readonly")
    subscriptions = [
        node.create_subscription(CompressedImage, "/camera_head_front/color/image_raw/compressed",
                                 lambda msg: images.append(msg), qos_profile_sensor_data),
        node.create_subscription(CameraInfo, "/camera_head_front/color/camera_info",
                                 lambda msg: info.update(msg=msg), qos_profile_sensor_data),
    ]
    for side in poses:
        subscriptions.append(node.create_subscription(PoseStamped, f"/{side}_arm/end_pose",
                             lambda msg, side=side: arm(side,msg), qos_profile_sensor_data))
    for name in ("head", "lift"):
        subscriptions.append(node.create_subscription(JointState, f"/{name}/joint_states",
                             lambda msg, name=name: state(name,msg), qos_profile_sensor_data))
    samples = []
    deadline, last_sample = time.monotonic()+25, -1.0
    try:
        while len(samples) < settings["samples"] and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            if not images or not info or not all(poses.values()) or set(joints) != {"head","lift"}:
                continue
            msg = images.popleft()
            image_stamp = stamp(msg)
            if image_stamp-last_sample < .08:
                continue
            matched = {side: min(values, key=lambda value: abs(value[0]-image_stamp))
                       for side, values in poses.items()}
            if max(abs(value[0]-image_stamp) for value in matched.values()) > .08:
                continue
            if any(matched[side][2] != f"{side}_arm_neutral" for side in poses):
                raise ValueError("unexpected arm feedback frame")
            camera_info = info["msg"]
            image = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
            if image is None or image.shape[:2] != (camera_info.height,camera_info.width):
                raise ValueError("image dimensions do not match CameraInfo")
            if camera_info.header.frame_id != msg.header.frame_id:
                raise ValueError("image and CameraInfo optical frames disagree")
            k = np.array(camera_info.k,dtype=float).reshape(3,3)
            distortion = np.array(camera_info.d,dtype=float)
            corners, ids, _ = detector.detectMarkers(image)
            matches = [] if ids is None else np.flatnonzero(ids.flatten()==settings["marker_id"])
            if len(matches) != 1:
                continue
            marker_corners = corners[int(matches[0])].reshape(4,2).astype(float)
            try:
                camera_from_marker, errors = fit_marker(marker_corners,k,distortion,settings["marker_size_m"])
            except ValueError:
                continue
            if errors[0] > 1.5:
                continue
            samples.append({"stamp":image_stamp,"T_camera_marker":camera_from_marker,
                            "errors_px":errors,"arms":matched,"joints":dict(joints),
                            "corners":marker_corners})
            last_sample = image_stamp
        if len(samples) < settings["samples"]:
            raise RuntimeError(f"only {len(samples)}/{settings['samples']} valid synchronized samples; no calibration saved")
        return samples, image, k, distortion, camera_info.header.frame_id
    finally:
        node.destroy_node()
        rclpy.shutdown()


def analyze(samples, settings, calibration_root):
    import cv2
    import yaml
    files = [calibration_root / name for name in ("merged_calibration.yaml", "gripper_tcp.yaml")]
    source_bytes = [path.read_bytes() for path in files]
    merged = yaml.safe_load(source_bytes[0])["transform"]
    offset = yaml.safe_load(source_bytes[1])["tcp_offset"]
    tcp = transform(translation=[offset[axis] for axis in "xyz"])
    camera_marker = mean_pose([s["T_camera_marker"] for s in samples])
    camera_table = table_from_marker(camera_marker,settings["marker_height_above_table_m"])
    table_camera = np.linalg.inv(camera_table)
    positions = np.array([s["T_camera_marker"][:3,3] for s in samples])
    angles = [np.linalg.norm(cv2.Rodrigues(camera_marker[:3,:3].T@s["T_camera_marker"][:3,:3])[0])
              for s in samples]
    report = {"schema_version":1, "created_at_utc":datetime.now(timezone.utc).isoformat(),
              "status":"draft_read_only", "motion_authorized":False,
              "settings":settings, "transform_convention":"T_A_B maps coordinates in B to A",
              "axes":"X: decoded marker right; Y: decoded marker top; Z: out of printed face; table origin 5 mm below marker center",
              "T_camera_marker":camera_marker.tolist(),"T_camera_table":camera_table.tolist(),
              "T_table_camera":table_camera.tolist(),
              "source_sha256":{str(p):hashlib.sha256(b).hexdigest() for p,b in zip(files,source_bytes)},
              "quality":{"samples":len(samples),"first_stamp":samples[0]["stamp"],"last_stamp":samples[-1]["stamp"],
                         "translation_std_mm":(positions.std(axis=0)*1000).tolist(),
                         "max_rotation_deviation_deg":float(np.rad2deg(max(angles))),
                         "reprojection_rmse_px_mean":float(np.mean([s["errors_px"][0] for s in samples])),
                         "reprojection_rmse_px_max":max(s["errors_px"][0] for s in samples),
                         "candidate_errors_px":[s["errors_px"] for s in samples]},
              "robot_configuration":{"first":samples[0]["joints"],"last":samples[-1]["joints"]},
              "marker_observations":[{"stamp":s["stamp"],"corners_px":s["corners"].tolist(),
                                      "T_camera_marker":s["T_camera_marker"].tolist(),
                                      "T_neutral_link6":{side:s["arms"][side][1].tolist() for side in ("left","right")}}
                                     for s in samples],
              "arms":{},
              "limitations":["single 50 mm marker; repeatability is not absolute accuracy",
                             "marker face assumed parallel to tabletop, at measured 5 mm height",
                             "legacy hand-eye/TCP chain requires visual and physical validation",
                             "fixed head/lift/base assumption; do not reuse after robot/table/marker changes"]}
    for side, suffix in (("left","L"),("right","R")):
        # Exactly the vendor offline_tcp_projection.py chain; do not trust the
        # misleading matrix names or mix it with inverse external_params.yaml.
        camera_neutral = np.linalg.inv(np.array(merged[f"M_{side}_to_head"])) @ np.array(merged[f"M_gripper_to_cam{suffix}"])
        camera_tcp_samples = [camera_neutral@s["arms"][side][1]@tcp for s in samples]
        camera_tcp = mean_pose(camera_tcp_samples)
        table_tcp = table_camera@camera_tcp
        report["arms"][side] = {
            "T_camera_neutral":camera_neutral.tolist(),
            "T_neutral_table":(np.linalg.inv(camera_neutral)@camera_table).tolist(),
            "T_table_tcp_observed":table_tcp.tolist(),"T_camera_tcp_observed":camera_tcp.tolist(),
            "tcp_position_table_m":table_tcp[:3,3].tolist(),
            "state_position_std_mm":(np.std([s["arms"][side][1][:3,3] for s in samples],axis=0)*1000).tolist(),
            "max_image_state_skew_ms":max(abs(s["stamp"]-s["arms"][side][0])*1000 for s in samples)}
    return report


def draw(image, report, k, distortion, output):
    import cv2
    def project(points, pose):
        return cv2.projectPoints(np.array(points,dtype=float),cv2.Rodrigues(pose[:3,:3])[0],
                                 pose[:3,3],k,distortion)[0].reshape(-1,2)
    table = np.array(report["T_camera_table"])
    # Analysis overlay only: 5 cm grid on the physical table, positive axis arrows.
    for a in np.arange(-.25,.251,.05):
        for line in ([[a,-.2,0],[a,.25,0]],[[-.25,a,0],[.25,a,0]]):
            points = project(line,table).round().astype(int)
            cv2.line(image,tuple(points[0]),tuple(points[1]),(95,145,145),1,cv2.LINE_AA)
    p = project([[0,0,0],[.10,0,0],[0,.15,0],[0,0,.10]],table).round().astype(int)
    for index,color,label in ((1,(0,0,255),"X +100mm"),(2,(0,200,0),"Y +150mm"),(3,(255,80,0),"Z +100mm")):
        cv2.arrowedLine(image,tuple(p[0]),tuple(p[index]),color,3,cv2.LINE_AA,tipLength=.15)
        cv2.putText(image,label,tuple(p[index]+[4,-4]),cv2.FONT_HERSHEY_SIMPLEX,.55,color,2,cv2.LINE_AA)
    for side,color in (("left",(0,255,255)),("right",(255,0,255))):
        pose = np.array(report["arms"][side]["T_camera_tcp_observed"])
        point = project([[0,0,0]],pose)[0].round().astype(int)
        cv2.drawMarker(image,tuple(point),color,cv2.MARKER_CROSS,22,2)
        label_position = point+([8,-10] if side=="left" else [-235,-10])
        cv2.putText(image,side+" TCP (unverified)",tuple(label_position),cv2.FONT_HERSHEY_SIMPLEX,.5,color,2,cv2.LINE_AA)
    cv2.putText(image,"READ ONLY / DRAFT | ArUco 4x4 ID 0 | 50mm | height 5mm | grid 50mm",(16,28),
                cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),2,cv2.LINE_AA)
    if not cv2.imwrite(str(output),image):
        raise RuntimeError("failed to write projection image")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--settings-json",required=True)
    parser.add_argument("--output",type=Path,required=True)
    args = parser.parse_args()
    settings = json.loads(args.settings_json)
    if (settings.get("dictionary")!="DICT_4X4_50" or settings.get("marker_id")!=0
            or settings.get("marker_size_m")!=.05 or settings.get("marker_height_above_table_m")!=.005
            or type(settings.get("samples")) is not int or not 20<=settings["samples"]<=100):
        raise ValueError("this initial survey requires the reviewed ID 0 / 50mm / 5mm settings")
    args.output.mkdir(parents=True,exist_ok=False)
    print("Read-only capture: no motion publishers/services or cloud requests.",flush=True)
    samples,image,k,d,frame = capture(settings)
    import cv2
    cv2.imwrite(str(args.output/"head.jpg"),image)
    report = analyze(samples,settings,Path("/opt/xr/config/calibration"))
    report["camera"]={"frame_id":frame,"K":k.tolist(),"D":d.tolist(),"width":image.shape[1],"height":image.shape[0]}
    (args.output/"table_calibration.json").write_text(json.dumps(report,indent=2)+"\n")
    draw(image.copy(),report,k,d,args.output/"projection.jpg")
    print(json.dumps({"output":str(args.output),"status":report["status"],"quality":report["quality"],
                      "tcp_table_m":{s:a["tcp_position_table_m"] for s,a in report["arms"].items()}},indent=2))


if __name__=="__main__":
    main()
