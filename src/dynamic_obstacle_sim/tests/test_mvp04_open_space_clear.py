"""Offline tests for MVP04-open-active tall-pillar detection and wall preservation (no Gazebo truth)."""
import unittest
import numpy as np

from dynamic_obstacle_sim.visual_tracking import depth_objects


def _render_box_depth(x_dist, y_lo, y_hi, z_lo, z_hi, width=320, height=240):
    fx = fy = 280.0
    cx, cy = width / 2.0, height / 2.0
    # Camera at origin looking along +X (optical +Z = world +X, optical +X = world -Y, optical +Y = world -Z)
    R = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    t = np.array([0.0, 0.0, 1.2])
    depth = np.zeros((height, width), dtype=np.float32)
    uu, vv = np.meshgrid(np.arange(width), np.arange(height))
    # Ray in world: dir = R @ [(u-cx)/fx, (v-cy)/fy, 1]
    wx = np.ones_like(uu, dtype=float)
    wy = -(uu - cx) / fx
    wz = -(vv - cy) / fy
    # Intersect plane x = x_dist
    y_hit = t[1] + x_dist * wy
    z_hit = t[2] + x_dist * wz
    hit = (y_hit >= y_lo) & (y_hit <= y_hi) & (z_hit >= z_lo) & (z_hit <= z_hi)
    depth[hit] = x_dist
    return depth, R, t, (fx, fy, cx, cy)


class Mvp04OpenSpaceClearTests(unittest.TestCase):
    def test_default_max_height_preserves_mvp03_2p5m_cutoff(self):
        depth, R, t, k = _render_box_depth(4.0, -0.3, 0.3, 0.0, 3.2)
        dets, labels = depth_objects(depth, R, t, k, stride=2, floor_z=0.15)
        self.assertEqual(len(dets), 0)

    def test_tall_narrow_3p2m_pillar_is_detected_with_max_height_4p0(self):
        depth, R, t, k = _render_box_depth(4.0, -0.3, 0.3, 0.0, 3.2)
        dets, labels = depth_objects(depth, R, t, k, stride=2, floor_z=0.15, max_height=4.0)
        self.assertEqual(len(dets), 1, f'Expected 1 tall pillar detection, got {dets}')
        self.assertGreater(dets[0]['size'][2], 2.5)
        self.assertTrue(np.any(labels == 1))

    def test_wide_static_wall_remains_unlabelled_static_background(self):
        depth, R, t, k = _render_box_depth(3.0, -2.5, 2.5, 0.0, 3.0)
        dets, labels = depth_objects(depth, R, t, k, stride=2, floor_z=0.15, max_height=4.0)
        self.assertEqual(len(dets), 0, f'Wide static wall must remain background, got {dets}')
        self.assertFalse(np.any(labels > 0))


if __name__ == '__main__':
    unittest.main()
