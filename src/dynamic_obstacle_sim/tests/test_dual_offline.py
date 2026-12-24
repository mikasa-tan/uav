"""Synthetic offline checks for v5 publication, planning and evidence."""
import gzip
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
import test_static_free_space as static
from dynamic_obstacle_sim.candidate_fallback import continuation
from dynamic_obstacle_sim.candidate_refiner import Refiner
from dynamic_obstacle_sim.prediction_geometry import forecast_shift, submission_change
from dynamic_obstacle_sim.collision_monitor import validate_prediction

ROOT=Path(__file__).resolve().parents[3]
sys.path.extend([str(ROOT/'tools'),str(Path(__file__).resolve().parents[1]/'tools')])
with patch.dict(sys.modules):
    from stage_G_truth import contacts
    from stage_G_analyze import attempt_metrics, progress_metrics
    from sitl_report import dual_metrics


class DualTests(unittest.TestCase):
    def refresh(self, race=None):
        n,module,ros=static.StaticNodeTests().setup_node()
        old=static.prediction(stamp=9.98)
        old.update(obstacles=[],status='empty')
        newer=dict(old,stamp=10.)
        n.cache.prediction=old
        result=dict(candidate=static.straight(),submission_deadline=time.perf_counter()+.5,
                    clearance_lower_bound=float('inf'),status='GOAL_HOLD')
        def inject(*a,**kw):
            ret=submission_change(*a,**kw)
            if n.cache.prediction is old:
                n.cache.prediction=newer if race!='new' else static.prediction()
                n.prediction_token+=1
                if race=='map':n.grid_token+=1
                if race=='state':
                    n.manage_source=True
                    n.estimator=type('Estimator',(),dict(stamp=10.))()
            return ret
        with patch.object(module,'submission_change',side_effect=inject):
            checked=n.recheck_updated_inputs(result,n.grid,n.grid_token,old,n.prediction_token,n.revision)
        return n,result,checked

    def test_empty_refresh_rebinds_only_verified_snapshot(self):
        n,result,checked=self.refresh()
        self.assertIsNone(checked[-1])
        self.assertEqual(result['publication_check']['fast_pred_refresh'],1)
        self.assertIsNone(n._commit_error(result,checked,10.))
        n.prediction_token+=1
        self.assertEqual(n._commit_error(result,checked,10.),'publication_prediction_changed')

    def test_refresh_races(self):
        for race in ('state','map','new'):
            with self.subTest(race=race):
                self.assertEqual(self.refresh(race)[2][-1],'publication_inputs_changed')

    def test_turn_and_session(self):
        a=static.prediction(velocity=(0.,.2,0.),stamp=10.)
        b=static.prediction(center=(0.,-.38,1.5),velocity=(0.,-.2,0.),stamp=10.1)
        for p in (a,b):
            p.update(scene_session='A',prediction_version=5)
            p['obstacles'][0].update(size_rate=[0.]*3,size_cap=[1.,1.,1.6])
        obs=b['obstacles'][0]
        np.testing.assert_allclose(forecast_shift(a,b,obs,np.array([10.1,11.1])),[0.,.4],atol=1e-8)
        b.update(scene_session='B')
        self.assertEqual(forecast_shift(a,b,obs,np.array([11.]))[0],0.)
        with self.assertRaises(ValueError):validate_prediction(b,10.1)

    def test_short_window_clear_long_window_conflict(self):
        r=Refiner(horizon=3.,max_speed=3.,max_acc=5.,require_static=False)
        r.forward_multi=True
        v=continuation(static.straight(),10.3,static.prediction(),None,10.,r)
        self.assertEqual(v['dynamic_report']['status'],'NOMINAL_CLEAR')
        self.assertEqual(v['continuation_lookahead']['status'],'NOMINAL_CONFLICT')
        n,_,_=static.StaticNodeTests().setup_node()
        for key in ('submission_prediction_time_delta','other'):
            v['publication_check']=dict(submission_change_status=key,full_dynamic_recheck='NOMINAL_CONFLICT')
            self.assertTrue(n._continuation_needs_replan(v))

    def test_latest_tail_cannot_borrow_short_proof(self):
        n,module,ros=static.StaticNodeTests().setup_node()
        n.refiner.forward_multi=True
        # A small shift leaves the first 100 ms clear but moves a box into
        # the remaining path. The old short-window bound would transfer.
        old=static.prediction((0.,.84,1.5),(0.,0.,0.),9.99)
        current=static.prediction((0.,.78,1.5),(0.,0.,0.),10.)
        n.cache.prediction=current
        for label in ('UNKNOWN','NOMINAL_CLEAR'):
            result=continuation(static.straight(),10.3,old,n.grid,10.,n.refiner)
            result['continuation_lookahead']['status']=label
            result['submission_deadline']=time.perf_counter()+.5
            checked=n.recheck_updated_inputs(result,n.grid,n.grid_token,old,n.prediction_token,n.revision)
            self.assertEqual(result['publication_check']['submission_change_status'],'snapshot_change_within_clearance')
            self.assertEqual(checked[-1],'latest_prediction_recheck_failed:box_overlap_witness')

    def test_v5_coast_and_expiry(self):
        from test_visual_tracking import moving_tracker
        from test_perception_v7 import normalized
        vt=moving_tracker()
        vt.forward_multi=vt.compact_observed_v5=True
        for t,label in ((11.12,'coasting'),(11.50,'coasting'),(11.501,'unresolved')):
            vt.stamp=t
            p=normalized(vt.predict(t))
            validate_prediction(p,t)
            track=p['obstacles'][0]
            self.assertEqual(track['tracking_state'],label)
            base=track['measured_size']
            if label=='unresolved':
                self.assertAlmostEqual(track['size_cap'][0],base[0]+2*min(base[:2]))
            else:
                self.assertGreaterEqual(track['size'][0],base[0]+.16-1e-6)
        n,_,_=static.StaticNodeTests().setup_node()
        limits=n._prediction_limits(p)
        self.assertAlmostEqual(limits['risk_expiry'],14.)
        self.assertAlmostEqual(limits['obstacle_valid_through'],11.701)

    def test_nanosecond_boundary(self):
        old=dict(static.prediction(stamp=77.049999999),obstacles=[],status='empty')
        for stamp,expected in ((77.15,True),(77.150000001,False)):
            candidate=static.straight(start=77.2)
            actual=submission_change(candidate,old,dict(old,stamp=stamp),77.16,float('inf'))
            self.assertEqual(actual[0],expected)

    def test_contact_stream(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'contact.gz'
            def run(stamps):
                with gzip.open(path,'wt') as f:
                    for i in stamps:
                        if i==41:f.write('contact {\n  collision1: "iris::link"\n  collision2: "wall"\n}\n')
                        f.write('time {\n  sec: 0\n  nsec: %d\n}\n\n'%(i*1000000))
                return contacts(path,40000000,80000000)
            seq=list(range(90))
            seq.insert(25,seq.pop(2))
            proof=run(seq)
            self.assertEqual(proof['precommand_large_inversions'],1)
            self.assertEqual(proof['iris_contact_count'],1)
            late=list(range(90));late.insert(70,late.pop(45))
            for invalid in (seq[:50]+seq[51:],seq+seq[:4],late,list(range(50,90))+list(range(50))):
                with self.assertRaises(ValueError):run(invalid)

    def test_report_boundaries(self):
        a=attempt_metrics([dict(processing_ms=10,published=True),dict(processing_ms=80,published=False)])
        self.assertEqual(a['all_releases']['processing_ms']['max'],80)
        for x in (.095,.095001):
            self.assertEqual(dual_metrics(dict(actual_tracking_position_error_m=dict(max=x)))['tracking_limit_pass'],x<=.095)
        p=np.zeros((4,6));p[:,0]=[0,1,2,3];p[:,3]=[0,-.1,.01,0]
        m=progress_metrics(np.arange(4),p,[4,0,0])
        self.assertEqual((m['cruise']['stall_s'],m['cruise']['reverse_s']),(1.,1.))
