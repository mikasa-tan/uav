import csv
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
from dynamic_obstacle_sim.tracking_reference import from_jerks, nominal_bounds
from dynamic_obstacle_sim.candidate_fallback import _axis_bounds
from dynamic_obstacle_sim.candidate_refiner import Refiner, derivative_matrix
from dynamic_obstacle_sim.tracking_brake import TrackingBrakeGenerator

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
import viz_trace as viz


class HighSpeedTests(unittest.TestCase):
    def setUp(self):
        self.r = Refiner(max_speed=1.5,max_acc=2.)
        self.r.tracking_mode = 'governed'
        self.r.max_acc_z = 1.
        self.r.nominal_speed,self.r.nominal_acc,self.r.nominal_jerk = 1.5,2.,6.

    def test_z_rejected_xy_allowed(self):
        for axis in (0,1,2):
            js = np.zeros((30,3))
            js[:2,axis] = 5.5
            js[2:4,axis] = -5.5
            curve = from_jerks(np.zeros((3,3)),js,1.)
            if axis==2:
                with self.assertRaisesRegex(ValueError,'fallback_axis_limit'):
                    _axis_bounds(curve,self.r)
            else:
                _axis_bounds(curve,self.r)

    def test_brake_limits(self):
        import time
        for child in (False,True):
            brake = TrackingBrakeGenerator(use_subprocess=child)
            try:
                state = np.array([[0,0,1.2],[.4,.1,.15],[0,0,0.]])
                curve = brake.generate(state,1.,self.r,time.perf_counter()+1.)
                self.assertLessEqual(abs(derivative_matrix(curve,2)@curve.points[:,2]).max(),1.00001)
                self.assertLessEqual(nominal_bounds(curve)[2],6.00001)
            finally:
                brake.shutdown()

    def test_profile_isolation(self):
        import roslaunch
        for mode,nom in [('mvp04_open_active_sitl',.45),('mvp04_high_speed_sitl',2.)]:
            cfg = roslaunch.config.ROSLaunchConfig()
            roslaunch.xmlloader.XmlLoader().load(str(ROOT/'launch'/(mode+'.launch')),cfg,verbose=False,argv=[])
            self.assertEqual(cfg.params['/ego_shadow/dynamic_candidate_refiner/nominal_acc'].value,nom)
            self.assertEqual(cfg.params['/ego_offboard_bridge/max_tracking_error'].value,.095)
            self.assertEqual(cfg.params['/dynamic_traj_server/max_axis_speed'].value,1.5 if nom==2. else 1.)

    def test_trace_time_and_finite(self):
        self.assertEqual(len(viz.HEADER),42)
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/'test.csv'
            for end,value,good in [(.05,'1',True),(.04,'1',False),(.05,'nan',False),(.05,'inf',False)]:
                with p.open('w') as f:
                    w = csv.DictWriter(f,fieldnames=viz.HEADER)
                    w.writeheader()
                    for t in (0,end):
                        w.writerow(dict(t=t,uav_x=value,obs1_state='expired',obs2_est_x=1.))
                if good:
                    self.assertEqual(viz.validate(p)['rows'],2)
                else:
                    with self.assertRaises(ValueError):
                        viz.validate(p)

    def test_gap_not_interpolated(self):
        self.assertTrue(np.isnan(viz.sample([[0,2],[1,4]],np.array([.5]))[0,0]))

    def test_observed_track_switches_lanes_after_reassociation(self):
        from types import SimpleNamespace as Obj
        stamp = Obj(to_sec=lambda:81.05)
        def track(identifier,x,state='observed'):
            p = Obj(x=x,y=0.,z=1.)
            return Obj(id=identifier,positions=[p],velocity=p,size=p,
                       tracking_state=state,observation_stamp=stamp)
        def frame(*tracks):
            return Obj(valid=True,header=Obj(stamp=stamp,frame_id='map'),
                       retired_risk_ids=[],retired_risk_reasons=[],obstacles=tracks)
        msgs = [frame(track(1,2.08)),frame(track(1,4.652),track(21,2.21)),
                frame(track(1,2.2,'coasting'))]
        specs = [dict(start_world=[x,0.,0.]) for x in (2.2,4.6)]
        result = list(viz.estimates(msgs,specs,np.eye(3),np.zeros(3)))
        self.assertEqual(result[1][1][0][0],2.21)
        self.assertEqual(result[1][1][1][0],4.652)
        self.assertEqual(result[2][1][1][-1],'unresolved')
