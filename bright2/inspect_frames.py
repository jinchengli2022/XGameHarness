"""Read-only synchronized camera/frame snapshot and cross-view projection."""
import argparse
from collections import deque
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import time

import numpy as np

from .coordinate_frames import FrameSnapshot, pose_from_xyzrpy, xyzrpy_from_pose
from .table_calibration import fit_marker, quaternion_pose


def capture():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, CameraInfo, JointState
    from geometry_msgs.msg import PoseStamped
    images = {name:deque(maxlen=20) for name in ("head","left","right")}
    states = {name:deque(maxlen=300) for name in ("left","right")}
    info,joints={},{}
    stamp=lambda msg:msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    rclpy.init()
    node=rclpy.create_node("bright2_frame_inspection_readonly")
    subscriptions=[]
    def arm(side,msg):
        if msg.header.frame_id!=f"{side}_arm_neutral":
            return
        p,q=msg.pose.position,msg.pose.orientation
        states[side].append((stamp(msg),quaternion_pose([p.x,p.y,p.z],[q.x,q.y,q.z,q.w])))
    def joint(name,msg):
        joints[name]={"names":list(msg.name),"position":list(msg.position),"stamp":stamp(msg)}
    topics={"head":"/camera_head_front/color/image_raw/compressed",
            "left":"/camera1/usb_cam1/image_raw/image_compressed",
            "right":"/camera3/usb_cam3/image_raw/image_compressed"}
    for name,topic in topics.items():
        subscriptions.append(node.create_subscription(CompressedImage,topic,
                             lambda msg,name=name:images[name].append((stamp(msg),msg)),qos_profile_sensor_data))
    subscriptions.append(node.create_subscription(CameraInfo,"/camera_head_front/color/camera_info",
                         lambda msg:info.update(msg=msg),qos_profile_sensor_data))
    for side in states:
        subscriptions.append(node.create_subscription(PoseStamped,f"/{side}_arm/end_pose",
                             lambda msg,side=side:arm(side,msg),qos_profile_sensor_data))
    for name in ("head","lift"):
        subscriptions.append(node.create_subscription(JointState,f"/{name}/joint_states",
                             lambda msg,name=name:joint(name,msg),qos_profile_sensor_data))
    deadline=time.monotonic()+15
    try:
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.02)
            if not all(images.values()) or not all(states.values()) or not info or len(joints)!=2:
                continue
            target=images["head"][-1][0]
            matched_images={name:min(q,key=lambda item:abs(item[0]-target)) for name,q in images.items()}
            matched_states={name:min(q,key=lambda item:abs(item[0]-target)) for name,q in states.items()}
            if max(abs(item[0]-target) for item in [*matched_images.values(),*matched_states.values()])>.08:
                continue
            return target,matched_images,matched_states,info["msg"],joints
        raise RuntimeError("no synchronized three-camera/arm snapshot within 15 seconds")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def project(points,k,d,model):
    import cv2
    points=np.asarray(points,dtype=np.float64).reshape(-1,1,3)
    if (points[:,:,2]<=0).any():
        return None
    if model=="fisheye":
        return cv2.fisheye.projectPoints(points,np.zeros(3),np.zeros(3),k,d.reshape(4,1))[0].reshape(-1,2)
    return cv2.projectPoints(points,np.zeros(3),np.zeros(3),k,d)[0].reshape(-1,2)


def main():
    import cv2
    import yaml
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--from-frame",default="head_camera")
    parser.add_argument("--to-frame",default="right_neutral")
    values=parser.add_mutually_exclusive_group()
    values.add_argument("--point",type=float,nargs=3,metavar=("X","Y","Z"))
    values.add_argument("--xyzrpy",type=float,nargs=6,metavar=("X","Y","Z","ROLL","PITCH","YAW"))
    args=parser.parse_args()
    root=Path("/opt/xr/config/calibration")
    sources={name:(root/name).read_bytes() for name in ("merged_calibration.yaml","gripper_tcp.yaml","joint/joint_intrinsics.yaml")}
    merged=yaml.safe_load(sources["merged_calibration.yaml"])["transform"]
    offset=yaml.safe_load(sources["gripper_tcp.yaml"])["tcp_offset"]
    intrinsics=yaml.safe_load(sources["joint/joint_intrinsics.yaml"])["topic list"]
    stamp,images,states,head_info,joints=capture()
    snapshot=FrameSnapshot(merged,[offset[axis] for axis in "xyz"],
                           {name:state[1] for name,state in states.items()},
                           {name:state[0] for name,state in states.items()},stamp)
    args.output.mkdir(parents=True,exist_ok=False)
    report={"status":"unverified_geometry_only","motion_authorized":False,
            "created_at_utc":datetime.now(timezone.utc).isoformat(),"stamp":stamp,
            "transform_convention":"T_head_frame maps named-frame coordinates into head optical coordinates",
            "T_head_frame":snapshot.as_dict(),"robot_configuration":joints,
            "source_sha256":{name:hashlib.sha256(data).hexdigest() for name,data in sources.items()},
            "image_state_skews_ms":{name:abs(state[0]-stamp)*1000 for name,state in states.items()},
            "views":{},"cross_view_validation":"pending",
            "limitations":["fixed head/arm bases assumed; historical extrinsics/TCP are not physically validated",
                           "no inverse kinematics, collision checks, motion planning or execution in this tool",
                           "image pixels require depth or known-size object geometry before 3D conversion"]}
    if args.point is not None:
        result=snapshot.transform_point(args.point,args.from_frame,args.to_frame,timestamp=stamp)
        report["query"]={"from":args.from_frame,"to":args.to_frame,"xyz_m":result.tolist()}
    if args.xyzrpy is not None:
        result=snapshot.transform_pose(pose_from_xyzrpy(args.xyzrpy),args.from_frame,args.to_frame,timestamp=stamp)
        report["query"]={"from":args.from_frame,"to":args.to_frame,"xyzrpy_m_rad":xyzrpy_from_pose(result),"T":result.tolist()}
    params=cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
    detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),params)
    decoded,models,observed={},{},{}
    for name,(_,msg) in images.items():
        image=cv2.imdecode(np.frombuffer(bytes(msg.data),np.uint8),cv2.IMREAD_COLOR)
        decoded[name]=image
        if name=="head":
            k=np.array(head_info.k,dtype=float).reshape(3,3);d=np.array(head_info.d,dtype=float)
            size=(head_info.height,head_info.width);model="pinhole"
            if msg.header.frame_id!=head_info.header.frame_id:
                raise ValueError("head image/CameraInfo frame mismatch")
        else:
            cfg=intrinsics[f"/calibration/intrinsic/{name}_gripper_camera"]
            if cfg["lens_model"]!="fisheye_opencv":
                raise ValueError("unreviewed wrist camera lens model")
            k=np.array(cfg["camera_matrix"],dtype=float);d=np.array(cfg["dist_coeffs"],dtype=float)
            size=(cfg["image_height"],cfg["image_width"]);model="fisheye"
        if image is None or image.shape[:2]!=size:
            raise ValueError(f"{name} image dimensions do not match calibrated intrinsics")
        models[name]=(k,d,model)
        corners,ids,_=detector.detectMarkers(image)
        selected=[] if ids is None else np.flatnonzero(ids.flatten()==0)
        observed[name]=corners[int(selected[0])].reshape(4,2).astype(float) if len(selected)==1 else None
        report["views"][name]={"image_stamp":images[name][0],"skew_ms":abs(images[name][0]-stamp)*1000,
                               "marker_id_0_detected":observed[name] is not None,
                               "observed_corners_px":None if observed[name] is None else observed[name].tolist(),
                               "K":k.tolist(),"D":d.tolist(),"model":model}
        cv2.imwrite(str(args.output/f"{name}.jpg"),image)
    if observed["head"] is not None:
        k,d,_=models["head"]
        head_marker,errors=fit_marker(observed["head"],k,d,.05)
        report["marker"]={"id":0,"size_m":.05,"T_head_marker":head_marker.tolist(),"candidate_errors_px":errors}
        marker_points=np.array([[-.025,.025,0],[.025,.025,0],[.025,-.025,0],[-.025,-.025,0]])
        points_head=marker_points@head_marker[:3,:3].T+head_marker[:3,3]
        for name,image in decoded.items():
            k,d,model=models[name]
            points_cam=np.array([snapshot.transform_point(p,"head_camera",f"{name}_camera",timestamp=stamp) for p in points_head])
            projected=project(points_cam,k,d,model)
            entry=report["views"][name]
            entry["predicted_corners_px"]=None if projected is None else projected.tolist()
            entry["predicted_center_camera_m"]=snapshot.transform_point(head_marker[:3,3],"head_camera",f"{name}_camera",timestamp=stamp).tolist()
            if projected is not None:
                cv2.polylines(image,[projected.round().astype(np.int32)],True,(255,255,0),2,cv2.LINE_AA)
            if observed[name] is not None:
                cv2.polylines(image,[observed[name].round().astype(np.int32)],True,(0,255,0),2,cv2.LINE_AA)
                if projected is not None:
                    entry["cross_view_corner_rmse_px"]=float(np.sqrt(np.mean(np.sum((projected-observed[name])**2,axis=1))))
            cv2.putText(image,f"{name}: cyan=predicted green=detected | UNVERIFIED",(8,24),cv2.FONT_HERSHEY_SIMPLEX,.48,(255,255,255),1,cv2.LINE_AA)
            cv2.imwrite(str(args.output/f"{name}_projection.jpg"),image)
    (args.output/"frames.json").write_text(json.dumps(report,indent=2)+"\n")
    summary={"status":report["status"],"query":report.get("query"),
             "views":{name:{key:value for key,value in entry.items() if key in
                      ("marker_id_0_detected","cross_view_corner_rmse_px","predicted_center_camera_m")}
                      for name,entry in report["views"].items()}}
    print(json.dumps(summary,ensure_ascii=False,indent=2))


if __name__=="__main__":
    main()
