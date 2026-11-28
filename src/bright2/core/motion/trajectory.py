"""Retain planner derivatives and uniformly slow its quintic spline.

Bernstein convex-hull bounds cover joint position, velocity and acceleration
between knots. TCP speed uses dense Jacobian sampling plus a 10% margin; it is
an offline estimate, not a certified continuous-time Cartesian bound.
"""
import math
import numpy as np
from scipy.interpolate import BPoly
from bright2.core.motion.constants import ARM_NAMES
from bright2.core.motion.home import HOME_ZERO_RECOVERY_RAD

MAX_TCP_SPEED=.10
MAX_JOINT_SPEED=.50
MAX_JOINT_ACCELERATION=.50
PLANNER_VELOCITY_SCALE=.20
PLANNER_ACCELERATION_SCALE=.10
SPEED_MARGIN=1.10


def stage_timing(robot):
    return dict(manufacturer_limits=getattr(robot, "stage_joint_limits", None),
                debug_speed=getattr(robot, "debug_speed", False))


def vendor_joint_limits(models, configured):
    velocity, acceleration = [], []
    for name in ARM_NAMES:
        side = name.split('_')[0]
        kin = models[side][0]
        entry = configured[name]
        speed = float(kin.velocity[kin.names.index(name)])
        if entry.get('has_velocity_limits'):
            configured_speed = float(entry['max_velocity'])
            if not math.isfinite(configured_speed) or configured_speed <= 0:
                raise ValueError('invalid manufacturer velocity limit: '+name)
            speed = min(speed, configured_speed)
        accel = float(entry['max_acceleration']) if entry.get('has_acceleration_limits') else math.inf
        if not math.isfinite(speed) or speed <= 0 or not accel > 0 or (
                entry.get('has_acceleration_limits') and not math.isfinite(accel)):
            raise ValueError('invalid manufacturer joint limits: '+name)
        velocity.append(speed)
        acceleration.append(accel)
    return np.array(velocity), np.array(acceleration)


def retime(times,positions,velocities,accelerations,models,
           max_tcp_speed=MAX_TCP_SPEED,max_joint_speed=MAX_JOINT_SPEED,
           max_joint_acceleration=MAX_JOINT_ACCELERATION,home_start_recovery=None,manufacturer_limits=None,debug_speed=False):
    limits=np.array([max_tcp_speed,max_joint_speed,max_joint_acceleration],dtype=float)
    if not np.isfinite(limits).all() or (limits<=0).any():raise ValueError('invalid motion limits')
    times=np.asarray(times,dtype=float)
    q=np.asarray(positions,dtype=float);v=np.array(velocities,dtype=float,copy=True);a=np.array(accelerations,dtype=float,copy=True)
    if times.ndim!=1 or len(times)<2 or not np.isfinite(times).all() or times[0]<0 or (np.diff(times)<=0).any():
        raise ValueError('invalid trajectory timing')
    if any(x.shape!=(len(times),12) or not np.isfinite(x).all() for x in (q,v,a)):
        raise ValueError('missing or invalid planner position/velocity/acceleration')
    # Rest-to-rest endpoints; interior planner derivatives remain intact.
    v[[0,-1]]=0.;a[[0,-1]]=0.
    times=times-times[0]
    curve=BPoly.from_derivatives(times,np.stack((q,v,a),axis=1))
    velocity=curve.derivative();acceleration=curve.derivative(2)
    lower=np.concatenate([models[s][0].lower for s in ('left','right')])
    upper=np.concatenate([models[s][0].upper for s in ('left','right')])
    joint_limits=np.minimum(max_joint_speed,np.concatenate([models[s][0].velocity for s in ('left','right')]))
    if not np.isfinite(joint_limits).all() or (joint_limits<=0).any():raise ValueError('invalid model velocity limits')
    # Polynomial values lie in their Bernstein control-point convex hull.
    first_lower, first_upper = lower.copy(), upper.copy()
    seen = set()
    for item in home_start_recovery or []:
        name = item['joint']
        if name in seen or name not in ARM_NAMES:
            raise ValueError('invalid home recovery joint: ' + name)
        seen.add(name)
        i = ARM_NAMES.index(name)
        measured = q[0, i]
        below, above = measured < lower[i], measured > upper[i]
        boundary = lower[i] if below else upper[i]
        if (not (below or above) or boundary != 0. or
                abs(measured - boundary) > HOME_ZERO_RECOVERY_RAD or
                item['measured_rad'] != measured or item['boundary_rad'] != boundary or
                item['lower_rad'] != lower[i] or item['upper_rad'] != upper[i]):
            raise ValueError('invalid zero-boundary home recovery: ' + name)
        # Only the first segment may be outside the normal limits. Its
        # Bernstein derivative coefficients must all point into the valid range.
        inward = np.diff(curve.c[:, 0, i]) * (1. if below else -1.)
        if (inward < -1e-12).any() or not lower[i] <= q[1, i] <= upper[i]:
            raise ValueError('home recovery must enter limits monotonically in first segment: ' + name)
        first_lower[i] = min(lower[i], measured)
        first_upper[i] = max(upper[i], measured)
    if ((curve.c[:, 0, :]<first_lower-1e-6).any() or
            (curve.c[:, 0, :]>first_upper+1e-6).any() or
            (curve.c[:, 1:, :]<lower-1e-6).any() or (curve.c[:, 1:, :]>upper+1e-6).any()):
        raise ValueError('smooth trajectory joint limit violation')
    if (curve.c<np.minimum(q[:-1],q[1:])-1e-6).any() or (curve.c>np.maximum(q[:-1],q[1:])+1e-6).any():
        raise ValueError('planner derivatives would overshoot segment joint positions')
    v_bound=np.max(np.abs(velocity.c),axis=(0,1))
    a_bound=np.max(np.abs(acceleration.c),axis=(0,1))
    tcp_peak={s:0. for s in ('left','right')}
    sample_count=0
    for i,(t0,t1) in enumerate(zip(times,times[1:])):
        # At least 10 samples per segment, and <= 0.01 rad joint travel per
        # sample interval based on the full segment derivative bound.
        travel=float(np.max(np.abs(velocity.c[:,i,:])))*(t1-t0)
        count=max(10,math.ceil(travel/.01))
        if count>10000:raise ValueError('invalid or excessively coarse planned segment')
        grid=np.linspace(t0,t1,count+1)
        qs=curve(grid);vs=velocity(grid);sample_count+=len(grid)
        for side,sl in (('left',slice(0,6)),('right',slice(6,12))):
            kin,tcp=models[side]
            if not np.any(vs[:,sl]):continue
            for angles,speed in zip(qs[:,sl],vs[:,sl]):
                tcp_peak[side]=max(tcp_peak[side],float(np.linalg.norm(kin.tcp_jacobian(angles,tcp)@speed)))
    scale = 1.
    if manufacturer_limits is None or debug_speed:
        scale=max(1.,SPEED_MARGIN*float(np.max(v_bound/joint_limits)),
                  math.sqrt(SPEED_MARGIN*float(np.max(a_bound))/max_joint_acceleration),
                  SPEED_MARGIN*max(tcp_peak.values())/max_tcp_speed)
    if manufacturer_limits is not None:
        speeds, accelerations = vendor_joint_limits(models, manufacturer_limits)
        scale = max(scale, float(np.max(v_bound/speeds)), math.sqrt(float(np.max(a_bound/accelerations))))
    # Uniform time scaling preserves the polynomial shape and C2 continuity.
    result=(times*scale+.2,q,v/scale,a/(scale*scale))
    diagnostics={'interpolation':'quintic','time_scale':scale,'duration_s':float(result[0][-1]),
                 'tcp_speed_limit_m_s':max_tcp_speed,'joint_speed_limit_rad_s':max_joint_speed,
                 'joint_acceleration_limit_rad_s2':max_joint_acceleration,
                 'joint_speed_bound_rad_s':float(np.max(v_bound))/scale,
                 'joint_acceleration_bound_rad_s2':float(np.max(a_bound))/(scale*scale),
                 'sampled_tcp_peak_m_s':{s:p/scale for s,p in tcp_peak.items()},
                 'tcp_sample_count':sample_count,'speed_margin':SPEED_MARGIN,
                 'nonzero_velocity_waypoints':int(np.count_nonzero(np.any(np.abs(v[1:-1])>1e-8,axis=1)))}
    if debug_speed:
        diagnostics['timing_source'] = 'debug_harness_and_vendor_limits'
    elif manufacturer_limits is not None:
        diagnostics.update(timing_source='vendor_plan_and_joint_limits', tcp_speed_limit_m_s=None,
                           joint_speed_limit_rad_s=None, joint_acceleration_limit_rad_s2=None, speed_margin=1.)
    return (*result,diagnostics)


def arrays(trajectory):
    return (np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in trajectory.points]),
            *[np.array([getattr(p, field) for p in trajectory.points], dtype=float)
              for field in ('positions', 'velocities', 'accelerations')])

def prepare_trajectory(source,start,goal,models,max_tcp_speed=MAX_TCP_SPEED,
                       max_joint_speed=MAX_JOINT_SPEED,diagnostics=None,home_start_recovery=None,manufacturer_limits=None,debug_speed=False,
                       segment_diagnostics=None):
    from trajectory_msgs.msg import JointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    if len(source.joint_names)!=len(set(source.joint_names)) or not set(source.joint_names)<=set(ARM_NAMES):
        raise RuntimeError('planner returned unexpected joint names')
    if not set(goal)<=set(source.joint_names):raise RuntimeError('planner omitted commanded joints')
    output=JointTrajectory();output.joint_names=ARM_NAMES
    samples=[];times=[];velocities=[];accelerations=[]
    inactive = [n for n in source.joint_names if n not in goal]
    peak_position = peak_velocity = peak_acceleration = 0.
    for p in source.points:
        if len(p.positions)!=len(source.joint_names) or not np.isfinite(p.positions).all():raise RuntimeError('invalid planned point')
        if any(len(values)!=len(source.joint_names) or not np.isfinite(values).all()
               for values in (p.velocities,p.accelerations)):
            raise RuntimeError('planner must supply finite velocities and accelerations')
        q=dict(start);q.update(zip(source.joint_names,p.positions))
        v=dict(zip(source.joint_names,p.velocities));a=dict(zip(source.joint_names,p.accelerations))
        # Measure the raw planner output before building the commanded joint subset.
        for n in inactive:
            peak_position = max(peak_position, abs(q[n]-start[n]))
            peak_velocity = max(peak_velocity, abs(v[n]))
            peak_acceleration = max(peak_acceleration, abs(a[n]))
            q[n], v[n], a[n] = start[n], 0., 0.
        samples.append(np.array([q[n] for n in ARM_NAMES]))
        velocities.append([v.get(n,0.) for n in ARM_NAMES]);accelerations.append([a.get(n,0.) for n in ARM_NAMES])
        times.append(p.time_from_start.sec+p.time_from_start.nanosec*1e-9)
    if len(samples)<2 or any(b<=a for a,b in zip(times,times[1:])):raise RuntimeError('invalid trajectory timing')
    # Measure the native endpoints before anchoring the command to the requested start.
    first = dict(zip(source.joint_names, source.points[0].positions))
    last = dict(zip(source.joint_names, source.points[-1].positions))
    endpoints = {
        'start_delta_rad': {name: float(value - start[name]) for name, value in first.items()},
        'goal_delta_rad': {name: float(last[name] - value) for name, value in goal.items()},
    }
    # Begin at the requested resting pose; never insert an unverified 0.2 s move.
    samples[0]=np.array([start[n] for n in ARM_NAMES])
    times,samples,velocities,accelerations,metrics=retime(times,samples,velocities,accelerations,models,
        max_tcp_speed=max_tcp_speed,max_joint_speed=max_joint_speed,max_joint_acceleration=MAX_JOINT_ACCELERATION,
        home_start_recovery=home_start_recovery, manufacturer_limits=manufacturer_limits, debug_speed=debug_speed)
    inactive_motion = dict(reported_joints=inactive, point_count=len(samples), max_position_delta_rad=peak_position,
                           max_velocity_rad_s=peak_velocity, max_acceleration_rad_s2=peak_acceleration)
    if segment_diagnostics is not None:
        segment_diagnostics.setdefault('inactive_planner_motion', []).append(inactive_motion)
        segment_diagnostics.setdefault('native_endpoints', []).append(endpoints)
    if diagnostics is not None:
        diagnostics.update(metrics, inactive_planner_motion=inactive_motion, native_endpoints=[endpoints])
    print(f"轨迹预计 {metrics['duration_s']:.1f} 秒；中间点连续通过，末端停稳。",flush=True)
    for q,t,v,a in zip(samples,times,velocities,accelerations):
        p=JointTrajectoryPoint();p.positions=q.tolist()
        p.velocities=v.tolist();p.accelerations=a.tolist()
        ns=round(float(t)*1e9);p.time_from_start.sec=ns//1000000000;p.time_from_start.nanosec=ns%1000000000
        output.points.append(p)
    return output
