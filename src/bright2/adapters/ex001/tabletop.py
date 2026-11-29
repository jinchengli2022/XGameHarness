"""Measure the local supporting plane in base_link from a fresh head depth cloud."""
import time

import numpy as np
from bright2.adapters.ex001.observation import observation_joint_deltas
from bright2.core.motion.geometry import base_to_frame


INNER_RADIUS_M = .055
OUTER_RADIUS_M = .12
HEIGHT_TOLERANCE_M = .003


def fit_table(points, reference):
    # Use a ring outside the die or cup. XY centering avoids ill-conditioned fits.
    relative = points - reference
    radius = np.linalg.norm(relative[:, :2], axis=1)
    ring = relative[np.isfinite(relative).all(axis=1) & (radius > INNER_RADIUS_M) & (radius < OUTER_RADIUS_M)]
    design = np.column_stack((ring[:, :2], np.ones(len(ring))))
    coefficients, _, rank, _ = np.linalg.lstsq(design, ring[:, 2], rcond=None)
    if rank < 3:
        raise ValueError("桌面平面无法求解：局部深度没有三个不共线的位置")
    # Refine with the existing residual filter only when the subset defines a plane.
    mask = abs(ring[:, 2] - np.median(ring[:, 2])) < .004
    for _ in range(3):
        refined, _, rank, _ = np.linalg.lstsq(design[mask], ring[mask, 2], rcond=None)
        if rank < 3:
            break
        coefficients = refined
        mask = abs(design @ coefficients - ring[:, 2]) < HEIGHT_TOLERANCE_M
    a, b, c = coefficients
    return [float(a), float(b), float(reference[2] + c - a*reference[0] - b*reference[1])]


def verify_height(points, mouth, table):
    """Compare visible patches against a known slope. Do not fit a plane to a sliver."""
    plane = np.asarray(table['plane'], dtype=float)
    die = np.asarray(table['die_base_m'], dtype=float)
    if plane.shape != (3,) or die.shape != (3,) or not np.isfinite([plane, die]).all():
        raise ValueError('阶段 2 桌面记录无效')
    # Only compare the sampled neighbourhood of the die and points outside
    # the current cup. Never select points by their agreement with predicted Z.
    xy = points[:, :2]
    from_die = np.linalg.norm(xy-die[:2], axis=1)
    from_mouth = np.linalg.norm(xy-mouth[:2], axis=1)
    ring = points[np.isfinite(points).all(axis=1) & (from_die < OUTER_RADIUS_M)
                  & (from_die > INNER_RADIUS_M) & (from_mouth > INNER_RADIUS_M)
                  & (from_mouth < OUTER_RADIUS_M)]
    # Equal weight per 15 mm cell avoids letting a single dense patch decide.
    cells = np.floor((ring[:, :2]-die[:2])/.015).astype(int)
    _, indices, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    residuals = ring[:, 2] - (ring[:, :2] @ plane[:2] + plane[2])
    groups = np.split(residuals[np.argsort(indices.ravel())], np.cumsum(counts)[:-1])
    heights = np.array([np.median(group) for group in groups if group.size])
    shift = float(np.median(heights)) if heights.size else None
    agreeing = int(np.count_nonzero(abs(heights) <= HEIGHT_TOLERANCE_M))
    return dict(source='depth_comparison', cover_operation=table['cover_operation'],
                height_delta_m=shift, visible_cells=len(heights), agreeing_cells=agreeing)


def read_base_points(backend, start):
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import read_points_numpy
    robot = backend.robot
    clouds = []
    sub = robot.node.create_subscription(PointCloud2, '/camera_head_front/depth/points',
                                         clouds.append, qos_profile_sensor_data)
    try:
        until = time.monotonic() + 5.
        while not clouds and time.monotonic() < until:
            robot.spin()
        if not clouds:
            raise ValueError("未收到头部深度点云")
        cloud = clouds[-1]
        if cloud.header.frame_id != 'camera_head_front_depth_optical_frame':
            raise ValueError("头部深度点云坐标系不匹配")
        observation_joint_deltas(robot.check_body(), start)
        transform = base_to_frame(backend.xml, cloud.header.frame_id, start)
        optical = read_points_numpy(cloud, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
        return optical @ transform[:3, :3].T + transform[:3, 3]
    finally:
        robot.node.destroy_subscription(sub)


def measure(backend, start, reference):
    return fit_table(read_base_points(backend, start), reference)
