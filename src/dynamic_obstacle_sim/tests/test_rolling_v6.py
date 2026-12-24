import copy
import time
import unittest
import numpy as np
from dynamic_obstacle_sim.collision_monitor import Spline, Monitor, assess, validate_prediction
from dynamic_obstacle_sim.candidate_refiner import Refiner, basis, derivative_matrix, moves_without_internal_stop
from dynamic_obstacle_sim.rolling_reference import StateEstimator, rolling_reference
from dynamic_obstacle_sim.prediction_geometry import boxes, cover_execution, submission_change
from dynamic_obstacle_sim.candidate_fallback import fallback
from dynamic_obstacle_sim.static_free_space import FreeGrid
from test_static_free_space import message


def scenario(center=(2.,0.,1.5)):
    source=Spline(3,np.arange(-3,34)*.2,[[.7*(i-1)*.2,0,1.5] for i in range(33)],10.,1)
    offsets=np.arange(31)*.1
    obstacle=dict(id=1,observation=10.,state=10.,position=np.array(center),velocity=np.zeros(3),
        size=np.array([.6,.6,1.6]),sizes=np.tile([.6,.6,1.6],(31,1)),size_rate=np.zeros(3),
        positions=np.tile(center,(31,1)),tracking_state='observed')
    pred=dict(stamp=10.,frame='map',valid=True,status='ready',prediction_version=2,offsets=offsets,obstacles=[obstacle])
    grid=FreeGrid(message(np.zeros((120,100,40),np.int8),(-5,-5,-.5),.1),.4,.1)
    state=np.array([[0,0,1.5],[.5,0,0],[0,0,0.]])
    return source,pred,grid,state


class RollingTests(unittest.TestCase):
    def test_continuous_rollout_passes_obstacle_and_reaches_only_final_goal(self):
        source,pred,grid,state=scenario();solver=Refiner(budget=1.,require_static=True)
        previous=None;maximum_detour=0.
        for index in range(140):
            now=10.+index*.1;latest=copy.deepcopy(pred);latest['stamp']=now;grid.stamp=now
            latest['obstacles'][0].update(observation=now,state=now)
            if previous is not None:
                state=np.array([basis(previous)(now+.1-previous.start+previous.u[3],k)@previous.points for k in (0,1,2)])
            result=solver.refine(source,latest,now,True,grid,state=state,goal=[4.2,0,1.5],previous=previous)
            self.assertIsNotNone(result['candidate'],(index,result['reason'],result['attempts']))
            previous=result['candidate'];maximum_detour=max(maximum_detour,abs(state[0,1]))
            for k in (0,1,2):np.testing.assert_allclose(basis(previous)(previous.u[3],k)@previous.points,state[k],atol=1e-5)
            if result['status']=='GOAL_HOLD':break
        self.assertEqual(result['status'],'GOAL_HOLD')
        self.assertLess(np.linalg.norm(state[0]-[4.2,0,1.5]),.05)
        self.assertGreater(maximum_detour,.8)
        np.testing.assert_allclose(previous.evaluate(previous.end),[4.2,0,1.5],atol=1e-5)

    def test_motion_start_old_endpoint_conflict_and_warm_next_window(self):
        source,pred,grid,state=scenario();solver=Refiner(budget=1.,require_static=True)
        result=solver.refine(source,pred,10.,True,grid,state=state,goal=[4.2,0,1.5])
        self.assertEqual(result['status'],'DYNAMIC_CANDIDATE',result)
        self.assertLess(result['endpoint_clearance'][1],0)
        curve=result['candidate'];self.assertAlmostEqual(curve.end-curve.start,3.)
        for k in (0,1,2):np.testing.assert_allclose(basis(curve)(curve.u[3],k)@curve.points,state[k],atol=1e-5)
        self.assertTrue(moves_without_internal_stop(curve))
        self.assertGreater(np.linalg.norm(curve.evaluate(curve.end)-result['reference'].evaluate(result['reference'].end)),.1)
        next_state=np.array([basis(curve)(curve.u[3]+.1,k)@curve.points for k in (0,1,2)])
        updated=copy.deepcopy(pred);updated['stamp']=10.1
        updated['obstacles'][0].update(observation=10.1,state=10.1)
        second=solver.refine(source,updated,10.1,True,grid,state=next_state,goal=[4.2,0,1.5],previous=curve)
        self.assertIsNotNone(second['candidate'],second)
        for k in (0,1,2):np.testing.assert_allclose(basis(second['candidate'])(second['candidate'].u[3],k)@second['candidate'].points,next_state[k],atol=1e-5)
        self.assertTrue(second['attempts'][0].startswith('previous:'))

    def test_each_axis_instead_of_euclidean_speed(self):
        source,pred,_,_=scenario((9.,9.,1.5))
        points=np.array([[.8*(i-1)*.2,.8*(i-1)*.2,1.5] for i in range(33)])
        source=Spline(3,source.u,points,10.,1)
        state=np.array([[0.,0.,1.5],[.8,.8,0],[0,0,0]])
        result=Refiner(budget=1.).refine(source,pred,10.,True,state=state,goal=[8.,8.,1.5])
        self.assertIsNotNone(result['candidate'],result)
        self.assertGreater(result['candidate'].speed_bound,1.)
        self.assertLessEqual(result['speed_bound'],1.+1e-5)
        state[1,0]=1.01
        bad=Refiner(budget=1.).refine(source,pred,10.,True,state=state)
        self.assertEqual(bad['reason'],'fixed_endpoint_speed_exceeds_limit');self.assertEqual(bad['qp_count'],0)

    def test_fixed_final_goal_only_when_reachable_in_window(self):
        source,pred,_,state=scenario((9.,9.,1.5))
        short=Spline(3,np.arange(-3,14)*.2,[[.4*(i-1)*.2,0,1.5] for i in range(13)],10.,1)
        goal=short.evaluate(short.end)
        result=Refiner(budget=1.).refine(short,pred,10.,True,state=state,goal=goal)
        self.assertIsNotNone(result['candidate'],result)
        curve=result['candidate']
        np.testing.assert_allclose(curve.evaluate(curve.end),goal,atol=1e-5)
        for k in (1,2):np.testing.assert_allclose(basis(curve)(curve.u[len(curve.points)],k)@curve.points,0,atol=1e-5)
        _,_,arriving=rolling_reference(short,10.1,state,3.,[8,0,1.5])
        self.assertFalse(arriving)

    def test_measured_acceleration_and_clock_reset(self):
        est=StateEstimator();est.update(10.,[0,0,1.5],[.3,0,0])
        with self.assertRaisesRegex(ValueError,'acceleration_unobserved'):est.at(10.,10.1)
        est.update(10.1,[.035,0,1.5],[.4,0,0]);state=est.at(10.1,10.2)
        self.assertGreater(state[2,0],0);self.assertGreater(state[0,0],.035)
        with self.assertRaisesRegex(ValueError,'stale'):est.at(10.4,10.5)
        est.update(2.,[0,0,1.5],[.3,0,0]);self.assertFalse(est.acceleration_valid)

    def test_growing_box_is_small_now_large_later_and_continuously_checked(self):
        source,pred,_,state=scenario((2.,0.,1.5));o=pred['obstacles'][0]
        o.update(size=np.ones(3)*.4,size_rate=np.ones(3)*3.,sizes=.4+pred['offsets'][:,None]*np.ones((1,3))*3.)
        centers,sizes=boxes(pred,o,[10.,10.05,13.])
        np.testing.assert_allclose(sizes[:,0],[.4,.55,9.4])
        curve=Spline(3,np.arange(-3,19)*.2,np.tile([0.,0.,1.5],(18,1)),10.,1)
        self.assertEqual(assess(curve,pred,10.,.4,True,horizon=.1)['status'],'NOMINAL_CLEAR')
        self.assertEqual(assess(curve,pred,10.,.4,True,horizon=3.)['status'],'NOMINAL_CONFLICT')
        projected=cover_execution(pred,13.2)
        self.assertEqual(projected['stamp'],10.);self.assertEqual(o['observation'],10.)
        self.assertAlmostEqual(projected['obstacles'][0]['sizes'][-1,0],10.)
        pred['obstacles'][0]['sizes'][5,0]=.01
        with self.assertRaisesRegex(ValueError,'growth_contract'):validate_prediction(pred,10.)

    def test_same_stamp_duplicate_new_scene_and_contradictory_identity(self):
        _,pred,_,_=scenario();pred.update(scene_session='s',scene_sequence=1)
        cache=Monitor();cache.set_prediction(pred,10.);cache.set_prediction(copy.deepcopy(pred),10.)
        self.assertIs(cache.prediction,pred)
        latest=copy.deepcopy(pred);latest['scene_sequence']=2;cache.set_prediction(latest,10.)
        self.assertIs(cache.prediction,latest)
        bad=copy.deepcopy(latest);bad['obstacles'][0]['velocity'][0]=1.;cache.set_prediction(bad,10.)
        self.assertIsNone(cache.prediction);self.assertEqual(cache.prediction_error,'contradictory_prediction_version')

    def test_submission_bound_compared_at_common_absolute_time(self):
        source,pred,_,_=scenario();o=pred['obstacles'][0]
        o['velocity']=np.array([0.,.5,0]);o['positions']=o['position']+pred['offsets'][:,None]*o['velocity']
        latest=copy.deepcopy(pred);latest['stamp']=10.05
        latest['obstacles'][0]['positions']+=.05*o['velocity']
        # Restrict the comparison to the common 3 s execution support.
        from dynamic_obstacle_sim.candidate_refiner import crop
        curve=crop(source,10.,13.,.1,2.8)
        good,_,detail=submission_change(curve,pred,latest,10.06,.1)
        self.assertTrue(good);self.assertLess(detail['environment_change_bound'],1e-12)
        latest['obstacles'][0]['positions'][:,0]+=.15
        self.assertFalse(submission_change(curve,pred,latest,10.06,.1)[0])

    def test_fallback_braking_is_bounded_and_rejects_occupied_start(self):
        _,pred,grid,state=scenario((9.,9.,1.5));settings=Refiner(require_static=True)
        result=fallback(None,state,10.1,pred,grid,10.,settings,time.perf_counter()+1.)
        self.assertIsNotNone(result);self.assertEqual(result['status'],'FALLBACK_BRAKE')
        curve=result['candidate']
        for order in (1,2):
            self.assertLessEqual(np.abs(derivative_matrix(curve,order)@curve.points).max(),1.+1e-5)
            np.testing.assert_allclose(basis(curve)(curve.u[len(curve.points)],order)@curve.points,0,atol=1e-5)
        _,blocked,_,_=scenario((0.,0.,1.5))
        self.assertIsNone(fallback(None,state,10.1,blocked,grid,10.,settings,time.perf_counter()+1.))

    def test_fresh_older_scene_covers_all_active_risks_or_rejects(self):
        from dynamic_obstacle_sim.static_free_space import require_scene_coverage
        from types import SimpleNamespace
        grid=SimpleNamespace(evidence_reason='depth_static_separated',scene_session='s',scene_sequence=2,
            separation_version=5,active_risk_ids=(1,))
        pred=dict(valid=True,scene_session='s',scene_sequence=1,separation_version=5,obstacles=[dict(id=1)])
        require_scene_coverage(grid,pred)
        pred.update(obstacles=[],resolved_risk_ids=[1])
        with self.assertRaisesRegex(ValueError,'scene_older'):require_scene_coverage(grid,pred)

    def test_map_numerical_cache_does_not_reuse_obsolete_provenance(self):
        _,_,grid,_=scenario();msg=message(grid.cells,grid.origin,.1,stamp=10.1);msg.revision=2
        newer=FreeGrid(msg,.4,.1,previous=grid)
        self.assertIs(newer.prefix,grid.prefix);self.assertEqual(newer.revision,2)
        self.assertEqual(newer.stamp,10.1)


if __name__=='__main__':unittest.main()
