import unittest
from pathlib import Path
import sys
from types import SimpleNamespace as Obj

import numpy as np

from dynamic_obstacle_sim.static_free_space import FreeGrid
from test_static_free_space import message


sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))


class StaticGate(unittest.TestCase):
    def test_no_spans_is_not_a_certificate(self):
        g = FreeGrid(message(), .4, .1)
        self.assertFalse(g.verify(iter(()), np.zeros((4,3)))[0])

    def test_crossing_probe(self):
        from stage_G_static import check_probe
        cells = np.zeros((50,40,30), np.int8)
        with self.assertRaises(ValueError):
            check_probe(FreeGrid(message(cells), .4, .1))
        cells[30,20,11] = 100
        check_probe(FreeGrid(message(cells), .4, .1))
        with self.assertRaises(ValueError):
            check_probe(FreeGrid(message(cells,origin=(1.,-4.,-1.)), .4, .1))

    def test_truth_presence_and_pose(self):
        from stage_G_static import observe_wall
        m = Obj(name=['iris'], pose=[])
        with self.assertRaises(ValueError):
            observe_wall(m)
        p = Obj(position=Obj(x=1., y=0., z=1.),orientation=Obj(x=0.,y=0.,z=0.,w=1.))
        m.name = ['iris','stage_G_static_wall']
        m.pose = [p,p]
        self.assertEqual(observe_wall(m), (1.,0.,1.))
        p.orientation.z = .2
        with self.assertRaises(ValueError):
            observe_wall(m)

    def test_wrong_commit_and_missing_snapshot(self):
        from stage_G_static import replay_maps
        params = dict(require_static=True, planning_frame='map', alignment_confirmed=True,
                      robot_radius=.4, static_margin=.1, max_map_age=1., alignment_map_id='M')
        permit = Obj(map_id='M', map_revision=1, header=Obj(frame_id='map'))
        cycle = dict(published=True, candidate_id=2, final_map_id='M', final_map_revision=3)
        bag = Obj(read_messages=lambda **kw: [])
        with self.assertRaisesRegex(ValueError,'commit/permit map mismatch'):
            replay_maps(bag, {2:permit}, {2:None}, params, [cycle])
        cycle['final_map_revision'] = 1
        with self.assertRaisesRegex(ValueError,'missing permit map revision'):
            replay_maps(bag, {2:permit}, {2:None}, params, [cycle])
