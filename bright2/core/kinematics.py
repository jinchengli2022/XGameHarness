"""URDF arm kinematics for offline reach planning; no ROS or command publishers."""
import math
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from bright2.core.frames import rigid
from bright2.core.frames import pose_from_xyzrpy


class InverseKinematicsError(ValueError):
    def __init__(self,diagnostics):
        self.diagnostics=diagnostics
        super().__init__('无合格逆解；最佳候选位置误差 '
            f"{diagnostics['position_error_m']*1000:.2f} mm，朝向误差 "
            f"{math.degrees(diagnostics['rotation_error_rad']):.2f}° "
            f"(允许 {diagnostics['orientation_limit_deg']:.2f}°)；未生成运动命令")


class ArmKinematics:
    def __init__(self, xml, side):
        if side not in ('left','right'):raise ValueError('invalid arm')
        tree=ET.fromstring(xml)
        joints={j.find('child').get('link'):j for j in tree.findall('joint')}
        chain=[];link=side+'_arm_link6';base=side+'_arm_base_link'
        while link!=base:
            if link not in joints:raise ValueError('missing arm chain')
            j=joints[link];chain.append(j);link=j.find('parent').get('link')
        self.chain=[];self.names=[];self.lower=[];self.upper=[];self.velocity=[]
        for j in reversed(chain):
            origin=j.find('origin')
            xyz=[float(v) for v in (origin.get('xyz','0 0 0') if origin is not None else '0 0 0').split()]
            rpy=[float(v) for v in (origin.get('rpy','0 0 0') if origin is not None else '0 0 0').split()]
            kind=j.get('type');index=None;axis=None
            if kind!='fixed':
                if kind!='revolute':raise ValueError('expected bounded revolute arm joints')
                index=len(self.names);self.names.append(j.get('name'))
                axis=np.array([float(v) for v in j.find('axis').get('xyz').split()])
                if not np.isclose(np.linalg.norm(axis),1):raise ValueError('invalid joint axis')
                limit=j.find('limit');self.lower.append(float(limit.get('lower')));self.upper.append(float(limit.get('upper')))
                self.velocity.append(float(limit.get('velocity','nan')))
            self.chain.append((pose_from_xyzrpy(xyz+rpy),axis,index))
        if self.names!=[f'{side}_arm_joint{i}' for i in range(1,7)]:raise ValueError('unexpected joint ordering')
        self.lower=np.array(self.lower);self.upper=np.array(self.upper)
        self.velocity=np.array(self.velocity)
        if not np.isfinite(self.velocity).all() or (self.velocity<=0).any():raise ValueError('invalid URDF joint velocity limits')
        # Intersection with the reviewed EX001 client command limits.
        self.lower=np.maximum(self.lower,[-2.792,0.,-3.14,-1.57,-1.4,-1.745])
        self.upper=np.minimum(self.upper,[2.792,3.44,0.,1.57,1.4,1.745])
        self.zero=self.fk(np.zeros(6))

    def fk(self,q):
        q=np.asarray(q,dtype=float)
        if q.shape!=(6,) or not np.isfinite(q).all():raise ValueError('invalid six joint angles')
        pose=np.eye(4)
        for origin,axis,index in self.chain:
            pose=pose@origin
            if index is not None:
                rotation=np.eye(4);rotation[:3,:3]=Rotation.from_rotvec(axis*q[index]).as_matrix();pose=pose@rotation
        return pose

    def neutral_pose(self,q):
        return np.linalg.inv(self.zero)@self.fk(q)

    def tcp_jacobian(self,q,tcp):
        """TCP translational Jacobian in the arm base, for trajectory speed checks."""
        q=np.asarray(q,dtype=float)
        if q.shape!=(6,) or not np.isfinite(q).all():raise ValueError('invalid six joint angles')
        pose=np.eye(4);origins=[];axes=[]
        for origin,axis,index in self.chain:
            pose=pose@origin
            if index is not None:
                origins.append(pose[:3,3].copy());axes.append(pose[:3,:3]@axis)
                rotation=np.eye(4);rotation[:3,:3]=Rotation.from_rotvec(axis*q[index]).as_matrix();pose=pose@rotation
        point=(pose@tcp)[:3,3]
        return np.array([np.cross(axis,point-origin) for axis,origin in zip(axes,origins)]).T

    def inverse(self,neutral_target,seed):
        target=self.zero@rigid(neutral_target)
        return self._solve(target,seed,np.eye(4),10.,.5)

    def inverse_tcp(self,neutral_xyz,link_tcp,seed,max_orientation_change_deg=10.):
        """Prioritize the TCP center, with a hard cap on orientation change."""
        point=np.asarray(neutral_xyz,dtype=float);tool=rigid(link_tcp)
        if point.shape!=(3,) or not np.isfinite(point).all():raise ValueError('invalid TCP target')
        if not math.isfinite(max_orientation_change_deg) or not 0<max_orientation_change_deg<=10.:
            raise ValueError('orientation change limit must be within (0, 10] degrees')
        target=self.fk(seed)@tool
        target[:3,3]=(self.zero@np.r_[point,1.])[:3]
        return self._solve(target,seed,tool,100.,max_orientation_change_deg,prefer_orientation=True)

    def _solve(self,target,seed,tool,position_weight,orientation_limit_deg,prefer_orientation=False):
        def residual(q):
            pose=self.fk(q)@tool
            return np.r_[(pose[:3,3]-target[:3,3])*position_weight,
                         Rotation.from_matrix(target[:3,:3].T@pose[:3,:3]).as_rotvec()]
        seeds=[np.clip(seed,self.lower+1e-7,self.upper-1e-7)]
        rng=np.random.default_rng(929)
        seeds += [rng.uniform(self.lower+.01,self.upper-.01) for _ in range(15)]
        solutions=[];best=None
        for start in seeds:
            answer=least_squares(residual,start,bounds=(self.lower,self.upper),max_nfev=300,
                                 ftol=1e-10,xtol=1e-10,gtol=1e-10)
            pose=self.fk(answer.x)@tool
            error=np.linalg.norm(pose[:3,3]-target[:3,3])
            angle=np.linalg.norm(Rotation.from_matrix(target[:3,:3].T@pose[:3,:3]).as_rotvec())
            score=float(np.linalg.norm(residual(answer.x)))
            if best is None or score<best['residual_norm']:
                best={'residual_norm':score,'position_error_m':float(error),'rotation_error_rad':float(angle),
                      'orientation_limit_deg':orientation_limit_deg,
                      'joints':answer.x.tolist(),'near_limits':[n for n,v,lo,hi in zip(self.names,answer.x,self.lower,self.upper)
                          if min(v-lo,hi-v)<.01]}
            if error<.001 and angle<=math.radians(orientation_limit_deg):
                solutions.append((np.linalg.norm(answer.x-seed),answer.x,error,angle))
                if len(solutions)>=3 and (not prefer_orientation or angle<1e-6):break
        if not solutions:raise InverseKinematicsError(best)
        _,q,error,angle=min(solutions,key=(lambda s:(round(s[3],4),s[0])) if prefer_orientation else (lambda s:s[0]))
        return q,{'position_error_m':float(error),'rotation_error_rad':float(angle)}


def target_link6(mapping,head_xyz,current_neutral_link):
    """Zero-offset TCP point, retaining the current tool orientation."""
    point=np.asarray(head_xyz,dtype=float)
    if point.shape!=(3,) or not np.isfinite(point).all():raise ValueError('invalid target xyz')
    head_neutral=rigid(mapping['T_head_neutral_candidate'])
    link_tcp=rigid(mapping['T_link6_tcp_assumed'])
    neutral_tcp=rigid(current_neutral_link)@link_tcp
    neutral_tcp[:3,3]=(np.linalg.inv(head_neutral)@np.r_[point,1])[:3]
    return neutral_tcp@np.linalg.inv(link_tcp)


def target_tcp_point(mapping,head_xyz):
    point=np.asarray(head_xyz,dtype=float)
    if point.shape!=(3,) or not np.isfinite(point).all():raise ValueError('invalid target xyz')
    return (np.linalg.inv(rigid(mapping['T_head_neutral_candidate']))@np.r_[point,1.])[:3]
