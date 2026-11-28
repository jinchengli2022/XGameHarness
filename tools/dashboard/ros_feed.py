"""Stream robot description and joint feedback to the attached dashboard process."""
import json
import os
import select
import sys
import time

import rclpy
from protocol.msg import ModeControllerEnabledStatus
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def main():
    rclpy.init()
    node = rclpy.create_node("harness_workspace_observer", enable_rosout=False, start_parameter_services=False)
    latest = {}
    def joints(message):
        stamp = message.header.stamp
        latest["joints"] = dict(zip(message.name, message.position))
        latest["stamp"] = stamp.sec + stamp.nanosec * 1e-9
    def mode(message):
        latest["mode"] = int(message.mode)
        latest["ready"] = bool(message.ready)
    node.create_subscription(JointState, "/joint_states", joints, qos_profile_sensor_data)
    node.create_subscription(ModeControllerEnabledStatus, "/realtime_controller_manager/mode_controller_enabled_status", mode, 10)
    client = node.create_client(GetParameters, "/robot_state_publisher/get_parameters")
    def emit(packet):
        print(json.dumps(packet, separators=(",", ":"), allow_nan=False), flush=True)
    pipe = select.poll()
    pipe.register(0, select.POLLIN | select.POLLHUP | select.POLLERR)
    future = None
    loaded = False
    last = 0
    emitted = -1
    try:
        while rclpy.ok():
            if pipe.poll(0) and not os.read(0, 1):
                break
            rclpy.spin_once(node, timeout_sec=.08)
            if not loaded and future is None and client.service_is_ready():
                request = GetParameters.Request()
                request.names = ["robot_description"]
                future = client.call_async(request)
            if future is not None and future.done():
                xml = future.result().values[0].string_value
                emit({"urdf": xml})
                loaded = True
                future = None
            now = time.monotonic()
            if loaded and now-last >= .075 and latest.get("stamp", -1) != emitted:
                emit(latest)
                emitted = latest["stamp"]
                last = now
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
