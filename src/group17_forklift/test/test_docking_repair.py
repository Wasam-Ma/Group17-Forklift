"""Offline controller / delay / geometry checks. Not a Gazebo validation."""
import sys, math, unittest, random
from pathlib import Path
from collections import deque
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from vision_core import Docking, DockConfig, DockObservationFilter, interpolate_odometry, rotate, wrap, pickup_evidence

class RepairTests(unittest.TestCase):
    def test_filter_warmup_never_exposes_partial_estimate(self):
        f=DockObservationFilter()
        for t in (1,1.1):
            self.assertFalse(f.update((1.25,0,0,t),(0,0,0)))
            self.assertIsNone(f.in_base((0,0,0)))
        self.assertTrue(f.update((1.25,0,0,1.2),(0,0,0)))
        self.assertIsNotNone(f.in_base((0,0,0)))
    def test_rotation_compensation_at_image_time(self):
        f=DockObservationFilter()
        for i in range(3):
            a=.05*i;x,y=rotate(-a,1.25,0)
            f.update((x,y,-a,1+i*.1),(0,0,a))
        x,y,yaw,stamp=f.in_base((0,0,.3))
        self.assertAlmostEqual(x,1.25*math.cos(.3));self.assertAlmostEqual(y,-1.25*math.sin(.3))
        self.assertAlmostEqual(yaw,-.3)
        self.assertAlmostEqual(-math.sin(yaw)*x+math.cos(yaw)*y,0)
    def test_interpolation_wrap_and_missing_bracket(self):
        h=[(1,(0,0,math.pi-.01)),(1.1,(.1,0,-math.pi+.01))]
        self.assertAlmostEqual(abs(interpolate_odometry(h,1.05)[2]),math.pi)
        self.assertIsNone(interpolate_odometry(h,1.2))
        self.assertIsNone(interpolate_odometry([(1,(0,0,0)),(2,(0,0,0))],1.5))
    def test_outlier_and_replay_do_not_refresh_filter(self):
        f=DockObservationFilter()
        for t in (1,1.1,1.2):f.update((1.25,0,0,t),(0,0,0))
        old=f.stamp
        self.assertFalse(f.update((1.25,0,.3,1.3),(0,0,0)))
        self.assertFalse(f.update((1.25,0,0,1.2),(0,0,0)))
        self.assertEqual(f.stamp,old)
    def test_sensitivity_and_slew(self):
        d=Docking();d.start(0,(0,0,0));commands=[]
        for i in range(1,21):
            v,w=d.step(i*.05,(0,0,0),0,(1.25,0,.01,i*.05),True,0)
            commands.append(w)
        self.assertLess(max(map(abs,commands)),.020)
        self.assertLessEqual(max(abs(b-a) for a,b in zip(commands,commands[1:])),.00600001)
    def test_large_heading_stops_forward_but_turns(self):
        d=Docking();d.start(0,(0,0,0))
        # A genuine lateral offset needs an initial turn; no saturation thrust.
        for i in range(1,5):v,w=d.step(i*.1,(0,0,0),0,(1.25,.04,0,i*.1),True,0)
        self.assertEqual(v,0);self.assertGreater(w,0)
    def test_marker_loss_bypasses_rate_limiter(self):
        d=Docking();d.start(0,(0,0,0))
        for i in range(1,5):d.step(i*.1,(0,0,0),0,(1.25,.03,0,i*.1),True,0)
        self.assertEqual(d.step(.45,(0,0,0),0,None,False,.1),(0,0))
        self.assertEqual(d.step(1.,(0,0,0),0,(1.25,0,0,.4),True,.6),(0,0))
        self.assertEqual(d.reason,'stale_or_lost_marker')
    def test_capture_limits_not_widened(self):
        d=Docking();d.start(0,(0,0,0))
        for t in (.1,.7):d.step(t,(0,0,0),0,(1.2627,-.0182,.118,t),True,0)
        self.assertEqual(d.state,'FAILED');self.assertIn('outside_docking_capture_limits',d.reason)
    def test_seeing_marker_not_pickup(self):
        self.assertFalse(pickup_evidence((.07,(0,0,0)),(.07,(0,0,0)),.1,True))
    def simulate(self,start,delay=.15,noise=True):
        rng=random.Random(17);d=Docking();f=DockObservationFilter();d.start(0,start)
        p=list(start);vreal=wreal=0.;history=deque(maxlen=1000);pending=deque();vis_time=0.;obs=None
        dt=.02;worst_w=0;initial_turn_v=[]
        for i in range(math.ceil(d.c.total_timeout/dt)+2):
            t=i*dt;history.append((t,tuple(p)))
            if i%5==0:
                x,y=rotate(-p[2],1.25-p[0],-p[1])
                n=lambda sigma:rng.gauss(0,sigma) if noise else 0.
                pending.append((t+delay,(x+n(.0005),y+n(.0005),wrap(-p[2]+n(.002)),t)))
            while pending and pending[0][0]<=t:
                _,raw=pending.popleft();at=interpolate_odometry(history,raw[3])
                if at is not None and f.update(raw,at):vis_time=t
            obs=f.in_base(p)
            cmd=d.step(t,p,0,obs,True,t-vis_time,wreal)
            if d.state in ('FAILED','DONE'):return d,tuple(p)
            v,w=cmd or (0,0);worst_w=max(worst_w,abs(w))
            vreal+=(v-vreal)*min(1,dt/.15);wreal+=(w-wreal)*min(1,dt/.15)
            p[0]+=vreal*math.cos(p[2])*dt;p[1]+=vreal*math.sin(p[2])*dt;p[2]=wrap(p[2]+wreal*dt)
        return d,tuple(p)
    def test_delayed_noisy_closed_loop_fixture(self):
        for p in ((0,0,0),(0,.01,.025),(0,-.01,-.025),
                  (0,.02,.05),(0,-.02,-.05),(0,.04,0),(0,-.04,0)):
            with self.subTest(start=p):
                d,end=self.simulate(p)
                self.assertEqual(d.state,'DONE',(d.reason,end,d.telemetry))
                self.assertLess(abs(end[1]),.015)

class Handover25cmTests(unittest.TestCase):
    def staged(self, gap=.25, lateral=0., yaw=0., repeat=False):
        d=Docking();d.start(0,(2.,-3.,.4))
        # Express the entry in the pallet approach axes, then in base axes.
        ex,ey=rotate(yaw,d.c.tip_offset+gap,lateral)
        for i in range(1,8):
            t=.1*i
            d.step(t,(2.,-3.,.4),0,(ex,ey,yaw,.1 if repeat else t),True,0)
        return d
    def test_default_handover_freezes_25cm_and_75cm_remaining_travel(self):
        d=self.staged()
        self.assertEqual(d.state,'INSERT')
        self.assertAlmostEqual(d.c.handover_gap,.25)
        self.assertAlmostEqual(d.insert_distance,.75)
        self.assertEqual(d.insert_origin,(2.,-3.,.4))
        self.assertAlmostEqual(d.telemetry['handover_gap_measured'],.25)
    def test_measured_gap_determines_distance_not_fixed_75cm(self):
        d=self.staged(gap=.246)
        self.assertEqual(d.state,'INSERT');self.assertAlmostEqual(d.insert_distance,.746)
    def test_off_center_heading_or_repeated_image_cannot_handover(self):
        for kwargs in ({'lateral':.011},{'yaw':.021},{'repeat':True}):
            with self.subTest(kwargs=kwargs):
                self.assertEqual(self.staged(**kwargs).state,'ALIGN')
    def test_marker_loss_after_handover_completes_from_relative_fused_odom(self):
        d=self.staged()
        v,w=d.step(.8,(2.+.1*math.cos(.4),-3.+.1*math.sin(.4),.4),0,None,False,10)
        self.assertGreater(v,0);self.assertAlmostEqual(w,0)
        end=(2.+.747*math.cos(.4),-3.+.747*math.sin(.4),.4)
        self.assertEqual(d.step(.9,end,0,None,False,10),(0,0))
        self.assertEqual(d.state,'DONE');self.assertTrue(d.inserted)
    def test_marker_independent_insertion_still_stops_for_stale_odom(self):
        d=self.staged()
        self.assertEqual(d.step(.8,d.insert_origin,.6,None,False,10),(0,0))
        self.assertEqual(d.reason,'stale_odometry')

class UprightTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import numpy as np
        from upright_marker import project_upright,fit_upright
        cls.np=np;cls.project=staticmethod(project_upright);cls.fit=staticmethod(fit_upright)
        cls.r=np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
        cls.t=np.array([.34,0,.116]);cls.k=np.array([[457.,0,320],[0,457.,240],[0,0,1.]])
        cls.obj=np.array([[-.05,.05,0],[.05,.05,0],[.05,-.05,0],[-.05,-.05,0]])
    def test_nonzero_yaw_recovered_without_world_pose(self):
        for yaw in (-.25,-.08,0.,.08,.25):
            p=self.np.array([1.248,.01,.07,yaw]);px=self.project(p,self.obj,self.r,self.t,self.k,[])
            fit,error=self.fit(px,.1,self.k,[],self.r,self.t,[[1.25,0,.07,y] for y in (-.25,0,.25)])
            self.np.testing.assert_allclose(fit,p,atol=1e-5);self.assertLess(error,1e-5)
    def test_ambiguous_pixels_are_rejected_not_zeroed(self):
        px=self.np.array([[295.,237.],[344.,237.],[344.,287.],[295.,287.]])
        with self.assertRaisesRegex(ValueError,'ambiguous'):
            self.fit(px,.1,self.k,[],self.r,self.t,[[1.25,0,.07,y] for y in (-.25,0,.25)])
    def test_ambiguous_pixels_can_keep_recent_nonzero_measured_heading(self):
        px=self.np.array([[295.,237.],[344.,237.],[344.,287.],[295.,287.]])
        result,error,details=self.fit(px,.1,self.k,[],self.r,self.t,
            [[1.25,0,.07,y] for y in (-.25,0,.25)],yaw_prior=.03,return_details=True)
        self.assertAlmostEqual(result[3],.03)
        self.assertLess(error,.5)
        self.assertEqual(details['heading_source'],'bounded_odometry_prior')
        with self.assertRaisesRegex(ValueError,'prior_inconsistent'):
            self.fit(px,.1,self.k,[],self.r,self.t,
                [[1.25,0,.07,y] for y in (-.25,0,.25)],yaw_prior=.3)
    def test_heading_prior_has_finite_age_travel_and_turn_bounds(self):
        from upright_marker import HeadingPrior
        p=HeadingPrior();self.assertIsNone(p.at((0,0,0),1))
        p.observe(.1,(0,0,0),1)
        self.assertAlmostEqual(p.at((.05,0,.2),2),-.1)
        self.assertIsNone(p.at((0,0,0),9.01))
        self.assertIsNone(p.at((.201,0,0),2))
        self.assertIsNone(p.at((0,0,.351),2))
        self.assertIsNone(p.at((0,0,0),.9))
        self.assertEqual(p.anchor[2],1)  # Propagation never refreshes evidence.
    def test_prior_cannot_bypass_poor_pixel_fit(self):
        px=self.np.array([[295.,237.],[344.,237.],[350.,287.],[295.,287.]])
        with self.assertRaises(ValueError):
            self.fit(px,.1,self.k,[],self.r,self.t,
                [[1.25,0,.07,y] for y in (-.25,0,.25)],yaw_prior=0.)

if __name__=='__main__':unittest.main(verbosity=2)
