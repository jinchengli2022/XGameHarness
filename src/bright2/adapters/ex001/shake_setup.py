"""Use the current arm feedback and depth cloud for stage 3 positioning."""
import math

import numpy as np

from bright2.adapters.ex001 import tabletop
from bright2.adapters.ex001.gripper import CLOSED_POSITION, OPEN_POSITION, record_gripper_drift, record_gripper_target
from bright2.core.motion import cover, shake_setup
from bright2.core.motion.geometry import base_to_arm
from bright2.core.motion.arm import checked_compute


def current_pose(backend, state):
    kin, tcp = backend.models[backend.selected_arm]
    return backend.base_arm @ kin.fk([state[n] for n in kin.names]) @ tcp


def layout(backend, state, mouth):
    bases = [base_to_arm(backend.xml, side, state) for side in ('left', 'right')]
    return shake_setup.centerline(*bases, mouth)


def center(backend, start, offset):
    closed = {}
    record_gripper_target(closed, backend.gripper.state(), CLOSED_POSITION)
    side = backend.selected_arm
    _, tcp = backend.models[side]
    pose = current_pose(backend, start)
    tcp_to_side = getattr(backend, 'tcp_to_side_grasp', None)
    side_pose = pose if tcp_to_side is None else pose @ tcp_to_side
    _, mouth, _ = cover.cup_geometry(side_pose, tcp[:3, :3], offset)
    target, forward = layout(backend, start, mouth)
    points = tabletop.read_base_points(backend, start)
    table = getattr(backend, 'cover_table', None)
    height_samples = []
    if table:
        measured = tabletop.verify_height(points, mouth, table)
        height_samples.append(dict(xy_base_m=mouth[:2].tolist(), **measured))
        plane = np.array(table['plane'], dtype=float)
        if measured['height_delta_m'] is not None:
            plane[2] += measured['height_delta_m']
    else:
        plane = np.asarray(tabletop.fit_table(points, mouth))

    # Record the available local depth along the slide, including the destination.
    distance = np.linalg.norm(target[:2]-mouth[:2])
    for u in np.linspace(0., 1., max(1, math.ceil(distance/tabletop.INNER_RADIUS_M))+1)[1:]:
        sample = mouth + u*(target-mouth)
        sample[2] = plane[:2] @ sample[:2] + plane[2]
        patch = dict(plane=plane, die_base_m=sample, cover_operation='center')
        measured = tabletop.verify_height(points, sample, patch)
        height_samples.append(dict(xy_base_m=sample[:2].tolist(), **measured))
    trajectory, goal, end, info = shake_setup.plan_center(
        backend.robot, backend.models, backend.base_arm, start, side, plane, target, offset, tcp_to_side)
    # Preview the later side approach and report available joint travel.
    kin, tcp = backend.models[side]
    seed = np.array([end[n] for n in kin.names])
    seated = current_pose(backend, end)
    _, preview = checked_compute(backend.robot, lambda: shake_setup.choose_regrasp(
        kin, tcp, backend.base_arm, seed, seated, forward, tcp_to_side))
    if table:
        info['starting_cover'] = cover.cover_measurements(side_pose, tcp[:3,:3], plane, table['die_base_m'], offset)
    info['gripper_before_center'] = closed
    info['regrasp_preview'] = preview
    info['expected_heading_error_deg'] = preview['heading_error_from_forward_deg']
    info['forward_base'] = forward.tolist()
    info['table_height_samples'] = height_samples
    return trajectory, goal, end, info


def observe_open_command(backend, report):
    grip = backend.gripper
    if grip.pending or grip.last_completed_key != 'o':
        raise ValueError('侧向重抓需要同侧夹爪已完成张开命令')
    record_gripper_target(report, grip.state(), OPEN_POSITION)


def regrasp(backend, start):
    opening = {}
    observe_open_command(backend, opening)
    side = backend.selected_arm
    kin, tcp = backend.models[side]
    placed = getattr(backend, 'centered_cup', None)
    if placed is None or placed['arm'] != side:
        raise ValueError('重抓需要本次落盅时记录的杯位')
    seated = placed['tcp_base']
    _, forward = layout(backend, start, seated[:3, 3])
    seed = np.array([start[n] for n in kin.names])
    tcp_to_side = placed.get('tcp_to_side_grasp')
    segments, candidate = checked_compute(backend.robot, lambda: shake_setup.choose_regrasp(
        kin, tcp, backend.base_arm, seed, seated, forward, tcp_to_side))
    trajectory, goal, end, info = shake_setup.plan_segments(
        backend.robot, backend.models, backend.base_arm, start, side, segments)
    info['open_gripper'] = opening
    info['regrasp_candidate'] = candidate
    info['heading_error_from_forward_deg'] = candidate['heading_error_from_forward_deg']
    return trajectory, goal, end, info


def execute_center(backend, plan, event):
    arm = plan['arm']
    _, tcp = backend.models[arm]
    info = plan['summary']
    def monitor(state):
        record_gripper_drift(event, backend.gripper.state(), plan['gripper_start'])
    backend.robot.motion_observer = monitor
    if plan['trajectory'].points:
        final_goal = {n: plan['end'][n] for n in plan['goal']}
        backend.robot.execute(plan['trajectory'], plan['start'], final_goal, verify_final_joints=False)
    final = backend.current()
    final_pose = current_pose(backend, final)
    tcp_to_side = info.get('tcp_to_side_grasp')
    side_pose = final_pose if tcp_to_side is None else final_pose @ tcp_to_side
    low, high, _ = cover.rim_heights(side_pose, tcp[:3,:3], info['table_plane'], info['grasp_to_center_m'])
    backend.centered_cup = dict(arm=arm, tcp_base=final_pose, plane=info['table_plane'], tcp_to_side_grasp=tcp_to_side)
    event['feedback'] = dict(rim_height_range_m=[low, high], support_source='joint_feedback_and_depth_plane')
