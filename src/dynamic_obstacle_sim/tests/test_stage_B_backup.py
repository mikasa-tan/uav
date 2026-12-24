"""A backup is a bound, re-certified next-slot curve, not a reusable permit."""
import copy
import json
from pathlib import Path
import unittest

import numpy as np

from dynamic_obstacle_sim.candidate_fallback import BackupManager
from dynamic_obstacle_sim.candidate_refiner import Refiner
from test_stage_A_reference import free_grid


INPUT = json.loads((Path(__file__).resolve().parents[3] /
                   'artifacts/v7_phase05_implementation/stage0/input_12.json').read_text())[0]


class BackupTests(unittest.TestCase):
    def setUp(self):
        self.settings = Refiner(require_static=True, budget=.5)
        self.manager = BackupManager()
        self.now = INPUT['evaluation_time']
        self.start = INPUT['reference']['start']
        self.state = np.asarray(INPUT['state'], float)
        self.prediction = copy.deepcopy(INPUT['prediction'])
        self.grid = free_grid(self.now)
        self.epoch = (1, 0, 0)

    def tearDown(self):
        self.manager.shutdown()

    def prepare(self):
        self.manager.prepare_now(self.state, self.start, .1, self.prediction,
                                 self.grid, self.now, self.settings, self.epoch)

    def take(self, **change):
        args = dict(start=self.start, period=.1, state=self.state,
                    pred=self.prediction, grid=self.grid, now=self.now,
                    settings=self.settings, epoch=self.epoch)
        args.update(change)
        return self.manager.take(**args)

    def test_workspace_reuse_and_exact_binding(self):
        self.prepare()
        result, reason = self.take()
        self.assertEqual(reason, 'backup_ready')
        self.assertTrue(result['static_verified'] and result['dynamic_verified'])
        self.assertEqual(self.manager.stats()['solver']['setups'], 1)
        self.prepare()
        self.assertEqual(self.manager.stats()['solver']['setups'], 1)
        self.assertGreaterEqual(self.manager.stats()['solver']['updates'], 1)

    def test_changed_map_is_revalidated_and_new_wall_is_rejected(self):
        self.prepare()
        newer = free_grid(self.now)
        newer.revision = 2
        result, reason = self.take(grid=newer)
        self.assertEqual(reason, 'backup_ready')
        self.assertTrue(result['backup_binding']['revalidated_map'])
        blocked = free_grid(self.now)
        blocked.center_free = np.zeros_like(blocked.center_free)
        blocked.revision = 3
        result, reason = self.take(grid=blocked)
        self.assertIsNone(result)
        self.assertTrue(reason.startswith('backup_invalid:'), reason)

    def test_epoch_slot_and_state_change_do_not_reuse_certificate(self):
        self.prepare()
        for change, expected in ((dict(start=self.start+.1), 'backup_slot_mismatch'),
                                 (dict(epoch=(2, 0, 0)), 'backup_epoch_changed'),
                                 (dict(state=self.state+1.), 'backup_start_state_changed')):
            result, reason = self.take(**change)
            self.assertIsNone(result)
            self.assertEqual(reason, expected)


if __name__ == '__main__':
    unittest.main()
