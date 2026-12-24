import copy
import threading
import unittest
import numpy as np
from test_static_free_space import message
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.latest_worker import LatestWorker
from test_visual_tracking import moving_tracker


def compact_message(msg):
    # Oracle is the legacy consumer, including occupied/unknown/crop semantics.
    original=FreeGrid(msg,.4,.1)
    out=copy.copy(msg)
    out.collision_schema=1;out.body_extent=.5;out.padding_cells=original.padding
    out.collision_policy='cube_unknown_allowed_crop_blocked'
    out.collision=(~original.center_free).astype(np.uint8).tobytes()
    del out.cells
    return out,original


class Phase0204Tests(unittest.TestCase):
    def test_compact_voxels_and_boxes_match_legacy(self):
        rng=np.random.default_rng(94)
        for resolution in (.1,.2,.4):
            cells=rng.choice([-1,0,100],(31,29,27),p=[.2,.799,.001]).astype(np.int8)
            msg,legacy=compact_message(message(cells,resolution=resolution))
            grid=FreeGrid(msg,.4,.1)
            np.testing.assert_array_equal(grid.center_free,legacy.center_free)
            for _ in range(100):
                lo=rng.integers(-1,27,3);hi=lo+rng.integers(0,4,3)
                self.assertEqual(grid.free_box(lo,hi),legacy.free_box(lo,hi))

    def test_compact_contract_rejects_mismatch_and_unprotected_boundary(self):
        msg,_=compact_message(message())
        for field,value in [('body_extent',.4),('padding_cells',99),('collision_schema',2),('collision',b'\x00')]:
            bad=copy.copy(msg);setattr(bad,field,value)
            with self.assertRaises(ValueError):FreeGrid(bad,.4,.1)
        bad=copy.copy(msg);mask=bytearray(msg.collision);mask[0]=0;bad.collision=bytes(mask)
        with self.assertRaisesRegex(ValueError,'boundary'):FreeGrid(bad,.4,.1)

    def test_equal_content_reuses_only_numeric_array_not_stamp(self):
        msg,_=compact_message(message());first=FreeGrid(msg,.4,.1)
        newer=copy.deepcopy(msg);newer.revision=2;newer.header.stamp.to_sec=lambda:10.1
        second=FreeGrid(newer,.4,.1,previous=first)
        self.assertIs(first.center_free,second.center_free)
        self.assertEqual(second.stamp,10.1);self.assertEqual(second.revision,2)
        newer.origin=(0,0,0)
        self.assertIsNot(FreeGrid(newer,.4,.1,previous=first).center_free,first.center_free)

    def test_exact_static_certificate_rejects_changed_points(self):
        msg,_=compact_message(message());grid=FreeGrid(msg,.4,.1)
        points=np.tile([0.,0.,1.],(4,1));spans=[(np.eye(4),np.arange(4.))]
        self.assertTrue(grid.verify(spans,points)[0]);self.assertTrue(grid.verify(spans,points)[0])
        self.assertEqual(grid.verify_cache_hits,1)
        points[:]=[100.,0.,1.]
        self.assertFalse(grid.verify(spans,points)[0])

    def test_latest_worker_bounds_pending_work_and_records_drops(self):
        entered=threading.Event();release=threading.Event();done=threading.Event();seen=[];errors=[]
        def process(value):
            seen.append(value)
            if value==1:entered.set();release.wait(2)
            if value==3:done.set()
        worker=LatestWorker(process,errors.append,'test')
        try:
            worker.submit(1);self.assertTrue(entered.wait(1))
            worker.submit(2);worker.submit(3);release.set();self.assertTrue(done.wait(1))
            self.assertEqual(seen,[1,3]);self.assertEqual(worker.dropped,1);self.assertEqual(errors,[])
        finally:release.set();worker.shutdown()

    def test_compact_map_change_rechecks_before_publication(self):
        from test_static_free_space import StaticNodeTests,constrained
        node,_,_=StaticNodeTests().setup_node()
        msg,_=compact_message(message());grid=FreeGrid(msg,.4,.1)
        result=constrained(grid);self.assertIsNotNone(result['candidate'])
        changed=copy.copy(msg);changed.revision=2;changed.collision=bytes([1])*len(msg.collision)
        node.grid=FreeGrid(changed,.4,.1);node.grid_error=None
        _,_,_,_,error=node.recheck_updated_inputs(result,grid,node.grid_token,node.cache.prediction,node.prediction_token,node.revision)
        self.assertTrue(result['publication_check']['rechecked'])
        self.assertIn('latest_map_recheck_failed',error)

    def test_prediction_state_matches_published_start_with_sensor_latency(self):
        core=moving_tracker();now=core.stamp+.07
        result=core.predict(now);self.assertTrue(result['valid'])
        for obstacle in result['obstacles']:
            self.assertEqual(obstacle['state_time'],now)
            np.testing.assert_allclose(obstacle['position'],obstacle['positions'][0])
            self.assertLess(obstacle['observation_time'],now)

    def test_workspace_pool_is_bounded_and_dual_reset_does_not_skip_verification(self):
        from test_candidate_refiner import straight,prediction
        from dynamic_obstacle_sim.candidate_refiner import Refiner
        refiner=Refiner(horizon=4.,budget=2.,max_speed=3.,max_acc=5.)
        for y in (-.4,-.3,-.2,-.1,0.,.1):
            result=refiner.refine(straight(),prediction(center=(0.,y,1.5)),10.,True)
            self.assertLessEqual(len(refiner.workspaces),4)
            if result['candidate'] is not None:
                self.assertTrue(result['dynamic_verified'])
                self.assertIn('safety_record',result)
        self.assertGreater(len(refiner.workspaces),0)

if __name__=='__main__':unittest.main()
