import unittest
import numpy as np
from scipy.interpolate import BPoly

from bright2.core.kinematics import ArmKinematics
from bright2.core.frames import pose_from_xyzrpy
from bright2.core.motion.trajectory import retime
from tests.unit.test_robot_motion import urdf


class SmoothTrajectoryTests(unittest.TestCase):
    def setUp(self):
        self.models={s:(ArmKinematics(urdf(s),s),np.eye(4)) for s in ('left','right')}

    def test_tcp_jacobian_matches_finite_difference(self):
        kin=self.models['left'][0]
        q=np.array([.2,.3,-.4,.2,-.1,.1])
        tcp=pose_from_xyzrpy([.214,0,-.006,0,0,0])
        measured=kin.tcp_jacobian(q,tcp)
        numerical=[]
        for i in range(6):
            step=np.zeros(6);step[i]=1e-6
            numerical.append(((kin.fk(q+step)@tcp)[:3,3]-(kin.fk(q-step)@tcp)[:3,3])/(2e-6))
        np.testing.assert_allclose(measured,np.array(numerical).T,atol=1e-9)

    def test_pass_through_continuity_rest_endpoints_and_limits(self):
        q=np.zeros((3,12));q[:,0]=[0.,.2,.4]
        v=np.zeros_like(q);v[1,0]=1.;a=np.zeros_like(q)
        raw_times=np.array([0.,.2,.4])
        t,q,vout,aout,info=retime(raw_times,q,v,a,self.models)
        self.assertGreater(vout[1,0],0.)
        np.testing.assert_equal(vout[[0,-1]],0.)
        np.testing.assert_equal(aout[[0,-1]],0.)
        curve=BPoly.from_derivatives(t,np.stack((q,vout,aout),axis=1))
        grid=np.linspace(t[0],t[-1],2001)
        # Reconstruct the controller polynomial, not just its waypoint fields.
        self.assertLessEqual(np.max(np.abs(curve.derivative()(grid))),.5)
        self.assertLessEqual(np.max(np.abs(curve.derivative(2)(grid))),.5)
        raw=BPoly.from_derivatives(raw_times,np.stack((q,v,a),axis=1))
        np.testing.assert_allclose(curve(grid),raw((grid-.2)/info['time_scale']),atol=1e-12)
        for derivative in (0,1,2):
            np.testing.assert_allclose(curve(t[1]-1e-8,nu=derivative),curve(t[1]+1e-8,nu=derivative),atol=1e-6)
        np.testing.assert_equal(curve(grid)[:,6:],0.)
        self.assertEqual(info['nonzero_velocity_waypoints'],1)

    def test_tcp_limit_uses_curve_speed_not_chords(self):
        q=np.zeros((3,12));q[:,0]=[-2.,0.,2.]
        v=np.zeros_like(q);v[1,0]=2.;a=np.zeros_like(q)
        t,q,v,a,info=retime([0.,1.,2.],q,v,a,self.models,max_joint_speed=10.,max_joint_acceleration=100.)
        curve=BPoly.from_derivatives(t,np.stack((q,v,a),axis=1))
        kin,tcp=self.models['left']
        speeds=[np.linalg.norm(kin.tcp_jacobian(angles[:6],tcp)@rate[:6])
                for angles,rate in zip(curve(np.linspace(t[0],t[-1],501)),curve.derivative()(np.linspace(t[0],t[-1],501)))]
        self.assertGreater(max(speeds),.05)
        self.assertLessEqual(max(speeds),.10)
        self.assertGreater(info['time_scale'],1.)

    def test_rejects_between_knot_overshoot_even_when_knots_are_legal(self):
        q=np.zeros((3,12));q[:,0]=[0.,.1,.2]
        v=np.zeros_like(q);v[1,0]=2.;a=np.zeros_like(q)
        with self.assertRaisesRegex(ValueError,'overshoot'):
            retime([0.,1.,2.],q,v,a,self.models)

    def test_rejects_invalid_timing_derivatives_and_limits(self):
        q=np.zeros((3,12));v=np.zeros_like(q);a=np.zeros_like(q)
        for times in ([0.,0.,1.],[0.,1.,float('nan')],[-1.,0.,1.]):
            with self.assertRaises(ValueError):retime(times,q,v,a,self.models)
        v[1,0]=float('nan')
        with self.assertRaises(ValueError):retime([0.,1.,2.],q,v,a,self.models)
        with self.assertRaises(ValueError):retime([0.,1.,2.],q,np.zeros_like(q),a,self.models,max_tcp_speed=0.)

    def test_urdf_velocity_limit_is_respected(self):
        self.models['left'][0].velocity[:]=.02
        q=np.zeros((3,12));q[:,0]=[0.,.1,.2]
        v=np.zeros_like(q);v[1,0]=.1;a=np.zeros_like(q)
        t,q,v,a,_=retime([0.,1.,2.],q,v,a,self.models)
        curve=BPoly.from_derivatives(t,np.stack((q,v,a),axis=1))
        self.assertLessEqual(np.max(np.abs(curve.derivative()(np.linspace(t[0],t[-1],1001)))),.02)
