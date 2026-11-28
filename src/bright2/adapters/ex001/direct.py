"""EX001 paired pose_cmd adapter. Does not modify installed controllers."""
import time
import numpy as np
from scipy.spatial.transform import Rotation
from bright2.adapters.ex001.gripper import record_gripper_drift
from bright2.core.calibration import quaternion_pose
from bright2.core.motion.direct import command_pose, pose_error

CONTROLLER = 'dual_arm_cartesian_controller'
MODE = 6


def verify(robot):
    from rcl_interfaces.srv import GetParameters
    from protocol.msg import EnumControllerMode
    if EnumControllerMode.CONTROLLER_MODE_END_CONTROL_INFERENCE != MODE:
        raise RuntimeError('EX001 Cartesian mode enum changed')
    names = ['base_frame_id', 'left_ee_frame_id', 'right_ee_frame_id', 'is_use_relative_pose_command']
    request = GetParameters.Request(); request.names = names
    reply = robot.call(GetParameters, '/'+CONTROLLER+'/get_parameters', request)
    values = reply.values
    if (len(values) != 4 or [v.type for v in values] != [4,4,4,1]
            or [v.string_value for v in values[:3]] != ['base_link','left_arm_link6','right_arm_link6']
            or values[3].bool_value):
        raise RuntimeError('Unsupported Cartesian controller frame/relative-command configuration')
    if robot.controllers().get(CONTROLLER) not in ('active', 'inactive'):
        raise RuntimeError('EX001 dual Cartesian controller unavailable')
    topics = dict(robot.node.get_topic_names_and_types())
    for side in ('left', 'right'):
        if 'geometry_msgs/msg/PoseStamped' not in topics.get('/'+side+'_arm_cartesian_controller/pose_cmd', []):
            raise RuntimeError('Missing Cartesian command topic: '+side)
    return {'controller': CONTROLLER, 'mode': MODE, 'command_frame': 'arm_neutral', 'command_point': 'link6'}


def feedback(robot, side):
    if not robot.messages[side]:
        raise RuntimeError('Missing '+side+' end_pose')
    received, message = robot.messages[side][-1]
    if not 0 <= time.monotonic()-received <= .3:
        raise RuntimeError('Stale '+side+' end_pose')
    if message.header.frame_id != side+'_arm_neutral':
        raise RuntimeError('Unexpected '+side+' feedback frame')
    p, q = message.pose.position, message.pose.orientation
    return quaternion_pose([p.x,p.y,p.z], [q.x,q.y,q.z,q.w])


class PoseStream:
    """Publish both sides from the session spin; retain final holds between calls."""
    def __init__(self, robot, commands):
        from geometry_msgs.msg import PoseStamped
        self.robot = robot
        self.commands = {s: p.copy() for s,p in commands.items()}
        self.publishers = {s: robot.node.create_publisher(PoseStamped, '/'+s+'_arm_cartesian_controller/pose_cmd', 1)
                           for s in ('left','right')}
        self.last_sent = None

    def publish(self, force=False):
        from geometry_msgs.msg import PoseStamped
        now = time.monotonic()
        if not force and self.last_sent is not None and now-self.last_sent < .02:
            return
        stamp = self.robot.node.get_clock().now().to_msg()
        for side, pose in self.commands.items():
            message = PoseStamped(); message.header.stamp = stamp
            # Same wire convention as the installed EX001 ArmIO: empty header;
            # controller maps neutral link6 commands into its model base.
            p, q = message.pose.position, message.pose.orientation
            p.x, p.y, p.z = map(float, pose[:3, 3])
            q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(pose[:3, :3]).as_quat())
            self.publishers[side].publish(message)
        self.last_sent = now

    def close(self):
        for publisher in self.publishers.values():
            self.robot.node.destroy_publisher(publisher)


def run(backend, prepared, event):
    robot = backend.robot; side = prepared['arm']
    if side != backend.selected_arm:
        raise RuntimeError("Selected arm changed before direct execution")
    stream = getattr(robot, 'pose_stream', None)
    if stream is None:
        stream = PoseStream(robot, prepared['commands'])
        robot.pose_stream = stream
    else:
        stream.commands = {s: p.copy() for s,p in prepared['commands'].items()}
    # Seed both targets before switching, then keep publishing during service waits.
    stream.publish(force=True)
    backend.enable(prepared['start'], mode=MODE)
    if robot.controllers().get(CONTROLLER) != 'active':
        raise RuntimeError('Cartesian controller did not activate')
    ramp = prepared['ramp']; began = time.monotonic(); stable = None
    while True:
        elapsed = time.monotonic()-began
        stream.commands[side] = command_pose(ramp.at(elapsed), prepared['base_neutral'], prepared['tcp'])
        robot.spin(.01)
        robot.check_body()
        current = feedback(robot, side)
        actual = prepared['base_neutral'] @ current @ prepared['tcp']
        error = pose_error(actual, ramp.target)
        event['feedback'] = dict(error, elapsed_s=elapsed)
        if backend.load_may_be_held:
            record_gripper_drift(event, backend.gripper.state(), prepared['gripper_start'])
        if elapsed >= ramp.duration:
            if error['position_error_m'] <= .010 and error['orientation_error_deg'] <= 3.:
                stable = time.monotonic() if stable is None else stable
                if time.monotonic()-stable >= .2:
                    stream.commands[side] = prepared['target_command']
                    stream.publish(force=True)
                    return event['feedback']
            else:
                stable = None
            if elapsed > ramp.duration+5.:
                raise RuntimeError('Direct target not reached: '+str(error))
