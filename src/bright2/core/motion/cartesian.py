"""Bounded Cartesian segments through the native planner, checked after retiming.

The spline is sampled at <=0.003 rad joint travel intervals. This is a numerical
path check, not a continuous-time collision or contact certificate.
"""
import copy
import math
import numpy as np
from scipy.interpolate import BPoly
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from bright2.core.frames import rigid
from bright2.core.motion.arm import checked_compute
from bright2.core.motion.constants import ARM_NAMES, require_arm
from bright2.core.motion.trajectory import prepare_trajectory, stage_timing
from bright2.core.motion.trajectory import arrays


def solve_pose(kin, tcp, target, seed, *, local=True, position_errors=None):
    target = rigid(target); seed = np.asarray(seed, dtype=float)
    lower = np.maximum(kin.lower, seed-.25) if local else kin.lower
    upper = np.minimum(kin.upper, seed+.25) if local else kin.upper
    if np.any(upper-lower < 1e-7): raise ValueError("No local IK space")
    def residual(q):
        pose = kin.fk(q) @ tcp
        return np.r_[100*(pose[:3, 3]-target[:3, 3]),
                     2*Rotation.from_matrix(target[:3, :3].T @ pose[:3, :3]).as_rotvec()]
    solved = least_squares(residual, np.clip(seed, lower+1e-9, upper-1e-9),
                           bounds=(lower, upper), max_nfev=300, ftol=1e-10, xtol=1e-10, gtol=1e-10)
    if position_errors is not None:
        position_errors.append(float(np.linalg.norm(solved.fun[:3]) / 100))
    return solved.x


class LineMeasurements:
    """Measure TCP motion along a directed segment in the base frame."""
    def __init__(self, start, target):
        self.origin = start[:3, 3]
        self.rotation = target[:3, :3]
        delta = target[:3, 3] - self.origin
        self.length = float(np.linalg.norm(delta))
        self.direction = delta / self.length if self.length else np.zeros(3)
        initial_angle = Rotation.from_matrix(self.rotation.T @ start[:3, :3]).magnitude()
        self.report = {'start_xyz_m': self.origin.tolist(), 'target_xyz_m': target[:3, 3].tolist(),
                       'length_m': self.length, 'start_orientation_error_deg': math.degrees(initial_angle),
                       'sample_count': 0}

    def observe(self, pose):
        offset = pose[:3, 3] - self.origin
        along = float(offset @ self.direction)
        previous_peak = self.report.get('max_along_m', along)
        angle = Rotation.from_matrix(self.rotation.T @ pose[:3, :3]).magnitude()
        for name, value in (
            ('max_lateral_error_m', float(np.linalg.norm(offset - along*self.direction))),
            ('max_before_start_m', -along), ('max_past_end_m', along - self.length),
            ('max_backtrack_m', previous_peak - along), ('max_orientation_error_deg', math.degrees(angle)),
        ):
            self.report[name] = max(self.report.get(name, 0.), value)
        self.report.update(last_along_m=along, max_along_m=max(previous_peak, along))
        self.report['sample_count'] += 1


def sample_poses(trajectory, models, base_arm, *, arm='left'):
    t, q, v, a = arrays(trajectory)
    curve = BPoly.from_derivatives(t, np.stack((q, v, a), axis=1)); speed = curve.derivative()
    kin, tcp = models[require_arm(arm)]
    for i, (lo, hi) in enumerate(zip(t, t[1:])):
        count = max(10, math.ceil(float(np.max(abs(speed.c[:, i])))*(hi-lo)/.003))
        if count > 10000: raise ValueError("Excessively coarse Cartesian trajectory")
        for values in curve(np.linspace(lo, hi, count+1)):
            yield base_arm @ kin.fk(values[[ARM_NAMES.index(n) for n in kin.names]]) @ tcp


def inspect(trajectory, models, base_arm, start_pose, target, *, linear, pose_check=None, arm='left'):
    count = 0
    line = LineMeasurements(start_pose, target) if linear else None
    for pose in sample_poses(trajectory, models, base_arm, arm=arm):
        count += 1
        if line is not None:
            line.observe(pose)
        if pose_check is not None: pose_check(pose)
    return count, line.report if line is not None else None


def plan_pose(robot, models, base_arm, start, target_base, *, linear=True, pose_check=None, arm='left'):
    kin, tcp = models[require_arm(arm)]; target = rigid(target_base)
    seed = np.array([start[n] for n in kin.names]); initial = base_arm @ kin.fk(seed) @ tcp
    length = float(np.linalg.norm(target[:3, 3]-initial[:3, 3]))
    if length > .65: raise ValueError("Cartesian operation exceeds 650 mm; review staging")
    count = max(1, math.ceil(length/.01)) if linear else 1
    state = dict(start); output = None; elapsed = .2; samples = 0
    planner_segments = {}
    ik_errors = []
    waypoint_lines = []
    for i in range(1, count+1):
        desired = target.copy()
        desired[:3, 3] = initial[:3, 3]+(target[:3, 3]-initial[:3, 3])*(i/count)
        angles = checked_compute(robot, lambda: solve_pose(
            kin, tcp, np.linalg.inv(base_arm) @ desired, seed, local=linear, position_errors=ik_errors))
        goal = dict(zip(kin.names, angles.tolist()))
        source = robot.plan(arm+'_arm', state, goal)
        trajectory = checked_compute(robot, lambda: prepare_trajectory(
            source, state, goal, models, **stage_timing(robot), max_tcp_speed=.01, max_joint_speed=.08,
            segment_diagnostics=planner_segments))
        # Inspect each native result and the final stitched spline. No guessed joint interpolation.
        segment_start = base_arm @ kin.fk(seed) @ tcp
        sample_count, line = checked_compute(robot, lambda: inspect(
            trajectory, models, base_arm, segment_start, desired, linear=linear, pose_check=pose_check, arm=arm))
        samples += sample_count
        if line is not None:
            waypoint_lines.append(line)
        if output is None:
            output = copy.deepcopy(trajectory); output.points = []
        t0 = trajectory.points[0].time_from_start
        origin = t0.sec+t0.nanosec*1e-9
        for j, point in enumerate(trajectory.points):
            if output.points and j == 0: continue
            p = copy.deepcopy(point); stamp = point.time_from_start
            ns = round((elapsed+stamp.sec+stamp.nanosec*1e-9-origin)*1e9)
            p.time_from_start.sec = ns//1000000000; p.time_from_start.nanosec = ns%1000000000
            output.points.append(p)
        endtime = output.points[-1].time_from_start; elapsed = endtime.sec+endtime.nanosec*1e-9
        if elapsed > 240 and getattr(robot, "stage_joint_limits", None) is None: raise ValueError("Cartesian operation exceeds 240 seconds")
        state.update(zip(trajectory.joint_names, trajectory.points[-1].positions))
        seed = np.array([state[n] for n in kin.names])
    sample_count, full_line = checked_compute(robot, lambda: inspect(
        output, models, base_arm, initial, target, linear=linear, pose_check=pose_check, arm=arm))
    samples += sample_count
    if full_line is not None:
        full_line['waypoints'] = waypoint_lines
    bounded = getattr(robot, "stage_joint_limits", None) is None or getattr(robot, "debug_speed", False)
    return output, goal, state, {"arm": arm, "kind": "absolute_target", "start_tcp_base": initial.tolist(),
        "target_tcp_base": target.tolist(), "linear": linear, "path_samples": samples,
        "planned_lines": [full_line] if full_line is not None else [],
        "ik_position_errors_m": ik_errors, **planner_segments,
        "duration_s": elapsed, "tcp_speed_limit_m_s": .01 if bounded else None,
        "joint_speed_limit_rad_s": .08 if bounded else None,
        "path_measurement": "sampled spline FK; native planning scene may omit external obstacles"}
