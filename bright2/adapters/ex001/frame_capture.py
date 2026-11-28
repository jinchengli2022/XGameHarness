from collections import deque
import time
import numpy as np
from bright2.core.calibration import quaternion_pose

def capture():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from sensor_msgs.msg import CameraInfo
    from sensor_msgs.msg import JointState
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


from bright2.core.calibration import project
