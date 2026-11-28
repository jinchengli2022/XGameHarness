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
from bright2.core.motion.trajectory import prepare_trajectory
from bright2.core.motion.trajectory import arrays


def solve_pose(kin, tcp, target, seed, *, local=True):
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
    error = residual(solved.x)
    if np.linalg.norm(error[:3])/100 > .0003 or np.linalg.norm(error[3:])/2 > math.radians(.3):
        raise ValueError("No pose-constrained local IK; no orientation relaxation or distant-branch fallback")
    return solved.x


def line_check(actual, start, target, *, tolerance=.001, angle_deg=.75):
    delta = target[:3, 3]-start[:3, 3]; length = np.linalg.norm(delta)
    offset = actual[:3, 3]-start[:3, 3]
    if length < 1e-6:
        if np.linalg.norm(offset) > tolerance: raise ValueError("Stationary TCP drift")
        along = 0.
    else:
        direction = delta/length; along = float(offset @ direction)
        if np.linalg.norm(offset-along*direction) > tolerance or not -tolerance <= along <= length+tolerance:
            raise ValueError("TCP leaves constrained line segment")
    angle = Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3]).magnitude()
    if angle > math.radians(angle_deg): raise ValueError("TCP orientation leaves fixed-pose constraint")
    return along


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
    count = 0; previous = -math.inf
    for pose in sample_poses(trajectory, models, base_arm, arm=arm):
        count += 1
        if linear:
            along = line_check(pose, start_pose, target)
            if along < previous-.001: raise ValueError("Cartesian planner backtracks")
            previous = max(previous, along)
        if pose_check is not None: pose_check(pose)
    return count


def plan_pose(robot, models, base_arm, start, target_base, *, linear=True, pose_check=None, arm='left'):
    kin, tcp = models[require_arm(arm)]; target = rigid(target_base)
    seed = np.array([start[n] for n in kin.names]); initial = base_arm @ kin.fk(seed) @ tcp
    length = float(np.linalg.norm(target[:3, 3]-initial[:3, 3]))
    if length > .65: raise ValueError("Cartesian operation exceeds 650 mm; review staging")
    if linear and Rotation.from_matrix(initial[:3, :3].T @ target[:3, :3]).magnitude() > math.radians(.75):
        raise ValueError("Fixed orientation target differs from current TCP")
    count = max(1, math.ceil(length/.01)) if linear else 1
    state = dict(start); output = None; elapsed = .2; samples = 0
    for i in range(1, count+1):
        desired = target.copy()
        desired[:3, 3] = initial[:3, 3]+(target[:3, 3]-initial[:3, 3])*(i/count)
        angles = checked_compute(robot, lambda: solve_pose(kin, tcp, np.linalg.inv(base_arm) @ desired, seed, local=linear))
        goal = dict(zip(kin.names, angles.tolist()))
        source = robot.plan(arm+'_arm', state, goal)
        trajectory = checked_compute(robot, lambda: prepare_trajectory(
            source, state, goal, models, max_tcp_speed=.01, max_joint_speed=.08))
        # Inspect each native result and the final stitched spline. No guessed joint interpolation.
        segment_start = base_arm @ kin.fk(seed) @ tcp
        samples += checked_compute(robot, lambda: inspect(trajectory, models, base_arm, segment_start, desired,
                                                         linear=linear, pose_check=pose_check, arm=arm))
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
        if elapsed > 240: raise ValueError("Cartesian operation exceeds 240 seconds")
        state.update(goal); seed = angles
    samples += checked_compute(robot, lambda: inspect(output, models, base_arm, initial, target, linear=linear, pose_check=pose_check, arm=arm))
    return output, goal, state, {"arm": arm, "kind": "absolute_target", "start_tcp_base": initial.tolist(),
        "target_tcp_base": target.tolist(), "arrival_orientation_limit_deg": .75,
        "arrival_tcp_tolerance_m": .002, "linear": linear, "path_samples": samples,
        "duration_s": elapsed, "tcp_speed_limit_m_s": .01, "joint_speed_limit_rad_s": .08,
        "path_measurement": "sampled spline FK; native planning scene may omit external obstacles"}
