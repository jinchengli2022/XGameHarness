"""One-shot URDF calibration reader. Subscriptions and GetParameters only."""
import argparse
import hashlib
import json
from pathlib import Path
import time

from bright2.core.calibration import build_urdf_calibration, validate_fixed_body


def capture(output, timeout=20.):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rcl_interfaces.srv import GetParameters
    from sensor_msgs.msg import JointState, CameraInfo
    import yaml

    rclpy.init()
    node = rclpy.create_node('bright2_update_urdf_calibration')
    messages = {}
    def receive(name, message):
        messages[name] = (time.monotonic(), message)
    subscriptions = [node.create_subscription(kind, topic,
        lambda msg, key=key: receive(key, msg), qos_profile_sensor_data)
        for key, kind, topic in (
            ('joints', JointState, '/joint_states'),
            ('info', CameraInfo, '/camera_head_front/color/camera_info'))]
    try:
        client = node.create_client(GetParameters, '/robot_state_publisher/get_parameters')
        if not client.wait_for_service(timeout_sec=5.):
            raise RuntimeError('robot_description service unavailable')
        request = GetParameters.Request(); request.names = ['robot_description']
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            if future.done() and all(key in messages for key in ('joints', 'info')):
                break
        else:
            raise TimeoutError('missing fresh URDF/joint state/CameraInfo')
        xml = future.result().values[0].string_value
        tcp_path = Path('/opt/xr/config/calibration/gripper_tcp.yaml')
        tcp_raw = tcp_path.read_bytes()
        tcp = yaml.safe_load(tcp_raw)['tcp_offset']
        first = None
        sample_count = 0
        stable_until = time.monotonic() + .8
        while time.monotonic() < stable_until:
            rclpy.spin_once(node, timeout_sec=.02)
            now = time.monotonic()
            if any(now - messages[key][0] > .3 for key in ('joints', 'info')):
                raise RuntimeError('stale joint state/CameraInfo')
            msg = messages['joints'][1]; info = messages['info'][1]
            joints = dict(zip(msg.name, msg.position))
            camera = {'frame_id': info.header.frame_id, 'width': int(info.width),
                      'height': int(info.height), 'K': [list(info.k[i:i+3]) for i in (0, 3, 6)], 'D': list(info.d),
                      'distortion_model': info.distortion_model, 'model': 'pinhole'}
            if first is None:
                first = build_urdf_calibration(xml, joints, camera,
                    [tcp[key] for key in ('x', 'y', 'z')],
                    hashlib.sha256(tcp_raw).hexdigest())
            validate_fixed_body(first, joints)
            if camera != first['reference_snapshot']['views']['head']:
                raise RuntimeError('CameraInfo changed during capture')
            sample_count += 1
        # Verify the description and TCP were not replaced during acquisition.
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        if not future.done() or future.result().values[0].string_value != xml:
            raise RuntimeError('robot_description changed during capture')
        if tcp_path.read_bytes() != tcp_raw:
            raise RuntimeError('gripper TCP changed during capture')
        first.update(created_unix_s=time.time(), stability_samples=sample_count,
                     hardware_commands_sent=False)
        output.mkdir(parents=True, exist_ok=False)
        (output / 'robot.urdf').write_text(xml)
        (output / 'solution.json').write_text(json.dumps(first, indent=2, allow_nan=False) + '\n')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    capture(parser.parse_args().output)
