import copy
import threading
import types
import unittest
from unittest.mock import Mock, patch

import numpy as np
from scipy.interpolate import BSpline

from test_candidate_refiner import straight, prediction
import test_candidate_refiner as helpers
from dynamic_obstacle_sim.collision_monitor import Spline, Monitor
from dynamic_obstacle_sim.candidate_refiner import Refiner, span_matrices
from dynamic_obstacle_sim.static_free_space import FreeGrid


def message(cells=None, origin=(-5., -4., -1.), resolution=.2, stamp=10.):
    if cells is None: cells = np.zeros((50, 40, 30), dtype=np.int8)
    return types.SimpleNamespace(valid=True, reason='raw_depth_evidence', header=types.SimpleNamespace(
        stamp=types.SimpleNamespace(to_sec=lambda: stamp), frame_id='map'), map_id='test:1',
        revision=1, resolution=resolution, origin=origin, shape=cells.shape, cells=cells.ravel())


def constrained(grid, p=None, spline=None):
    return Refiner(require_static=True, horizon=4., budget=2., max_speed=3., max_acc=5.).refine(
        spline or straight(), p or prediction(), 10., True, grid)


class GridTests(unittest.TestCase):
    def test_body_diagnostics_separates_corners_without_missing_voxel_edges(self):
        cells = np.zeros((25, 25, 25), dtype=np.int8)
        cells[15, 15, 15] = -1  # Cube corner, outside the .5 m sphere.
        cells[15, 12, 10] = -1  # Voxel intersects sphere although its center is outside.
        cells[10, 10, 15] = 100
        g = FreeGrid(message(cells, (0, 0, 0), .1), .4, .1)
        point = np.array([1.05, 1.05, 1.05])
        before = g.body_counts(point)
        certificate = g.free_box(*g.indices(point[None, :]))
        result = g.body_diagnostics(point, np.eye(3))
        self.assertEqual(result['sphere_intersecting_cells']['unknown'], 1)
        self.assertEqual(result['sphere_intersecting_cells']['occupied'], 1)
        self.assertFalse(result['sphere_intersecting_cells']['outside'])
        self.assertEqual(result['cube_only_unknown'], 1)
        self.assertAlmostEqual(result['nearest_unknown_voxel_distance_m'], np.hypot(.45, .15))
        self.assertEqual(result['sphere_unknown_body_halfspaces']['front'], 1)
        self.assertEqual(result['sphere_unknown_body_halfspaces']['left'], 1)
        rotated = g.body_diagnostics(point, np.array([[0,-1,0], [1,0,0], [0,0,1]]))
        self.assertEqual(rotated['sphere_unknown_body_halfspaces']['right'], 1)
        self.assertEqual(rotated['sphere_unknown_body_halfspaces']['left'], 0)
        self.assertEqual(g.body_counts(point), before)
        self.assertEqual(g.free_box(*g.indices(point[None, :])), certificate)
        self.assertFalse(certificate)

    def test_body_diagnostics_retains_contact_and_map_boundary(self):
        cells = np.zeros((25, 25, 25), dtype=np.int8)
        cells[15, 10, 10] = -1  # Touches sphere at x=1.5; must not disappear.
        g = FreeGrid(message(cells, (0, 0, 0), .1), .4, .1)
        result = g.body_diagnostics([1., 1.05, 1.05], np.eye(3))
        self.assertEqual(result['sphere_intersecting_cells']['unknown'], 1)
        self.assertTrue(g.body_diagnostics([.25, 1., 1.], np.eye(3))['sphere_intersecting_cells']['outside'])
        for rotation in (np.zeros((3,3)), np.diag([1.,1.,-1.]), np.full((3,3), np.nan)):
            with self.assertRaisesRegex(ValueError, 'invalid_body_diagnostic_pose'):
                g.body_diagnostics([1.,1.,1.], rotation)

    def test_metadata_cells_and_freshness(self):
        for field, value in [('resolution', float('nan')), ('shape', [1, 0, 1]),
                             ('origin', [0, 0, float('inf')]), ('revision', 0), ('valid', False),
                             ('cells', [0, 99])]:
            m = message(); setattr(m, field, value)
            with self.assertRaises(ValueError): FreeGrid(m, .4, .1)
        m = message(); m.header.frame_id = 'world'
        with self.assertRaises(ValueError): FreeGrid(m, .4, .1)
        g = FreeGrid(message(), .4, .1)
        self.assertIsNone(g.freshness(10.5, 1))
        self.assertEqual(g.freshness(11.1, 1), 'map_stale')
        self.assertEqual(g.freshness(9.9, 1), 'map_from_future_or_clock_reset')

    def test_body_margin_unknown_boundary_and_occupied(self):
        cells = np.zeros((20, 20, 20), dtype=np.int8)
        cells[10, :, :] = -1; cells[15, :, :] = 100
        g = FreeGrid(message(cells, (0, 0, 0), .1), .2, .1)
        for cell in [(0, 5, 5), (12, 5, 5), (15, 5, 5), (19, 5, 5)]:
            self.assertFalse(g.free_box(np.array(cell), np.array(cell)), cell)
        for cell in [(7, 5, 5), (9, 5, 5)]:
            self.assertTrue(g.free_box(np.array(cell), np.array(cell)), cell)
        self.assertTrue(np.all(g.cells[10, :, :] == -1))
        self.assertTrue(g.free_box(np.array([4,4,4]), np.array([5,5,5])))
        with self.assertRaisesRegex(ValueError, 'outside_map'): g.indices([[-.01, .5, .5]])

    def test_prefix_queries_match_brute_force_including_z_fast_layout(self):
        rng = np.random.default_rng(11)
        cells = rng.choice([-1, 0, 100], size=(19,18,17), p=[.2,.795,.005])
        g = FreeGrid(message(cells, (0, 0, 0), 1.), .1, 0.)
        for _ in range(100):
            lo = rng.integers(1, [17,16,15]); hi = np.minimum(lo+rng.integers(0,3,3), [17,16,15])
            region = cells[lo[0]-1:hi[0]+2, lo[1]-1:hi[1]+2, lo[2]-1:hi[2]+2]
            self.assertEqual(g.free_box(lo, hi), bool(np.all(region != 100)))

    def test_thin_wall_between_clear_endpoints_rejected_continuously(self):
        cells = np.zeros((50, 40, 30), dtype=np.int8); cells[25, :, :] = 100
        g = FreeGrid(message(cells), .4, .1)
        control = np.array([[-2,0,1.5], [-1,0,1.5], [1,0,1.5], [2,0,1.5]])
        self.assertTrue(g.free_box(*g.indices(control[:1])))
        self.assertTrue(g.free_box(*g.indices(control[-1:])))
        self.assertFalse(g.verify([(np.eye(4), None)], control)[0])

    def test_shelf_overhead_blocks_body_despite_clear_center(self):
        cells = np.zeros((50,40,30), dtype=np.int8); cells[:, :, 15] = 100  # underside z=2
        g = FreeGrid(message(cells), .4, .1)
        self.assertFalse(g.verify(span_matrices(straight()), straight().points)[0])

    def test_static_and_dynamic_full_window(self):
        g = FreeGrid(message(), .4, .1)
        result = constrained(g)
        self.assertEqual(result['status'], 'DYNAMIC_CANDIDATE', result)
        self.assertTrue(result['dynamic_verified']); self.assertTrue(result['static_verified'])
        self.assertFalse(result['execution_authorized']); self.assertGreater(result['corridor_count'], 0)
        self.assertEqual(result['map_id'], 'test:1')

    def test_wall_limits_dynamic_detour(self):
        cells = np.zeros((50,40,30), dtype=np.int8)
        cells[:, :14, :] = 100  # wall occupies y < -1.2; center must remain above -0.6
        cells[:, :, 18:] = 100  # ceiling starts z=2.6; prevents a vertical shortcut
        cells[:, :, :5] = 100   # floor z<0
        g = FreeGrid(message(cells), .4, .1)
        # This fixture proves the detour geometry. Keep OSQP's 40 ms runtime cap
        # covered separately by the budget tests, not by machine speed here.
        from dynamic_obstacle_sim import candidate_refiner as implementation
        original_setup=implementation.osqp.OSQP.setup
        def numerical_setup(solver,*args,**kwargs):
            kwargs['time_limit']=1.
            return original_setup(solver,*args,**kwargs)
        with patch.object(implementation.osqp.OSQP,'setup',numerical_setup):
            result = constrained(g)
        self.assertEqual(result['status'], 'DYNAMIC_CANDIDATE', result)
        c = result['candidate']; times = np.linspace(c.u[3], c.u[len(c.points)], 2001)
        xyz = BSpline(c.u, c.points, 3)(times)
        self.assertGreater(xyz[:,1].min(), -.601)
        self.assertGreater(xyz[:,1].max(), .8)
        self.assertTrue(result['static_verified'])

    def test_unknown_grid_allows_dynamic_qp_without_rewriting_evidence(self):
        cells = np.full((50,40,30), -1, dtype=np.int8)
        grid = FreeGrid(message(cells), .4, .1)
        result = constrained(grid)
        self.assertEqual(result['status'], 'DYNAMIC_CANDIDATE', result)
        self.assertTrue(result['static_verified']); self.assertTrue(result['dynamic_verified'])
        self.assertIn('unknown_allowed', result['static_reason'])
        self.assertGreater(result['qp_count'], 0)
        self.assertTrue(grid.verify(span_matrices(result['candidate']), result['candidate'].points)[0])
        self.assertTrue(np.all(cells == -1)); self.assertTrue(np.all(grid.cells == -1))

    def test_occupied_seed_and_outside_still_rejected(self):
        cells = np.full((50,40,30), -1, dtype=np.int8); cells[25,:,:] = 100
        result = constrained(FreeGrid(message(cells), .4, .1))
        self.assertEqual(result['status'], 'REJECTED')
        self.assertIn('static_', result['reason']); self.assertFalse(result['static_verified'])
        result = constrained(FreeGrid(message(origin=(0,0,0)), .4, .1))
        self.assertEqual(result['reason'], 'static_outside_map')

    def test_missing_stale_and_undersized_padding_rejected(self):
        self.assertEqual(constrained(None)['reason'], 'no_static_map')
        self.assertEqual(constrained(FreeGrid(message(stamp=8), .4, .1))['reason'], 'map_stale')
        self.assertEqual(constrained(FreeGrid(message(), .1, .1))['reason'], 'static_map_body_padding_too_small')

    def test_clear_baseline_still_requires_static_proof(self):
        r = constrained(FreeGrid(message(), .4, .1), prediction(center=(0,5,1.5)))
        self.assertEqual(r['status'], 'UNCHANGED_CANDIDATE'); self.assertTrue(r['static_verified'])
        self.assertEqual(r['qp_count'], 0)


class StaticNodeTests(unittest.TestCase):
    def test_runtime_rejects_prior_even_with_duplicate_map_identity(self):
        n,_,_=self.setup_node()
        bad=message();bad.reason='bounded_gazebo_static_prior'
        n.map(bad)
        self.assertIsNone(n.grid)
        self.assertEqual(n.grid_error,'raw_depth_evidence_required')
        bad=message();bad.map_id+='|gazebo_static_prior:hash'
        n.map(bad)
        self.assertIsNone(n.grid)
        self.assertEqual(n.grid_error,'raw_depth_evidence_required')

    def setup_node(self):
        module, ros = helpers.NodeTests().load_node()
        ros.get_param.side_effect = lambda key, default: default
        n = module.Node(); n.aligned = True
        n.trajectory_pub, n.report_pub, n.marker_pub = Mock(), Mock(), Mock()
        n.refiner = Refiner(require_static=True, budget=2., max_speed=3., max_acc=5.)
        n.cache.set_spline(straight(), 10.); n.cache.set_prediction(prediction(), 10.)
        ros.Time.now.return_value.to_sec.return_value = 10.
        n.map(message())
        return n, module, ros

    def test_invalid_map_and_duplicate_do_not_keep_or_refresh_old_free_space(self):
        n, _, _ = self.setup_node(); original = n.grid
        n.map(message(stamp=10.5)); self.assertIs(n.grid, original)
        bad = message(); bad.valid = False; bad.reason = 'depth_fusion_stale'; n.map(bad)
        self.assertIsNone(n.grid); self.assertIn('stale', n.grid_error)
        n.map(message()); self.assertIsNotNone(n.grid)
        bad = message(); bad.revision = 0; n.map(bad)
        self.assertIsNotNone(n.grid);self.assertEqual(n.grid.revision,1)

    def test_new_map_epoch_requires_new_ego_trajectory(self):
        n, _, _ = self.setup_node(); changed = message(); changed.map_id = 'new:1'
        n.map(changed)
        self.assertIsNone(n.cache.spline)
        self.assertIn('map_session_changed', n.cache.trajectory_error)

    def test_map_update_never_exposes_half_processed_grid_to_source_callbacks(self):
        n,module,_=self.setup_node();incoming=message();incoming.revision=2
        entered,release,read_done=threading.Event(),threading.Event(),threading.Event()
        seen=[];real_grid=module.FreeGrid
        def prepare(*args,**kwargs):
            entered.set()
            if not release.wait(2.): raise ValueError('test_preprocessing_timed_out')
            return real_grid(*args,**kwargs)
        def read():
            with n.lock: seen.append((n.grid,n.grid_error))
            read_done.set()
        with patch.object(module,'FreeGrid',side_effect=prepare):
            update=threading.Thread(target=n.map,args=(incoming,));update.start()
            try:
                self.assertTrue(entered.wait(2.))
                reader=threading.Thread(target=read);reader.start()
                self.assertTrue(read_done.wait(.5))
            finally: release.set();update.join(2.)
            reader.join(2.)
        self.assertTrue(read_done.is_set());self.assertEqual(seen[0][0].revision,1);self.assertEqual(n.grid.revision,2)
        self.assertIsNone(seen[0][1])

    def test_map_is_checked_for_expiry_after_preprocessing(self):
        n,_,ros=self.setup_node();incoming=message();incoming.revision=2
        n.refiner.max_map_age=.5
        ros.Time.now.side_effect=[types.SimpleNamespace(to_sec=lambda:10.1),
                                 types.SimpleNamespace(to_sec=lambda:10.6),types.SimpleNamespace(to_sec=lambda:10.6)]
        n.map(incoming)
        self.assertIsNone(n.grid);self.assertEqual(n.grid_error,'map_stale')

    def test_publication_rechecks_map_and_reports_both_proofs(self):
        for mode in ('good', 'changed', 'stale'):
            n, module, ros = self.setup_node()
            result = constrained(n.grid)
            def solve(*args,**kwargs):
                if mode == 'changed': n.grid_token += 1
                return copy.copy(result)
            n.refiner.refine = Mock(side_effect=solve)
            if mode == 'stale': n.refiner.max_map_age = .01
            ros.Time.now.side_effect = [types.SimpleNamespace(to_sec=lambda: 10.),
                                       types.SimpleNamespace(to_sec=lambda: 10.05),types.SimpleNamespace(to_sec=lambda: 10.05)]
            with patch.object(module, 'live_markers', return_value=object()), \
                    patch.object(module,'verified_markers',return_value=object()): n.tick(None)
            r = n.report_pub.publish.call_args.args[0]
            self.assertEqual(r.static_verified, mode != 'stale')
            self.assertEqual(r.candidate_generated, mode != 'stale')
            self.assertFalse(r.execution_authorized)
            self.assertEqual(n.verified_marker_pub.publish.called,mode!='stale')


if __name__ == '__main__': unittest.main()
