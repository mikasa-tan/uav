#!/usr/bin/env python3
"""Known-ID noisy observations plus an artificial EGO-format seed on private topics."""
import numpy as np
import rospy
import time
from geometry_msgs.msg import Point, Vector3
from ego_planner.msg import Bspline
from plan_env.msg import VoxelMap
from dynamic_obstacle_sim.msg import DynamicObstacle, DynamicObstacleArray


def main():
    case = rospy.get_param('~case', 'crossing')
    if case not in ('crossing', 'clear', 'blocked', 'stale'):
        raise ValueError('Unknown fixture case')
    scene = rospy.get_param('~static_case', '')
    if scene not in ('', 'wall', 'unknown', 'shelf', 'outside', 'stale'):
        raise ValueError('Unknown static fixture scene')
    if scene:
        grid_pub = rospy.Publisher('~voxel_snapshot', VoxelMap, queue_size=1)
        cells = np.zeros((50, 40, 30), dtype=np.int8)
        cells[:, :14, :] = 100; cells[:, :, 18:] = 100; cells[:, :, :5] = 100
        if scene == 'unknown': cells[25, :, :] = -1
        if scene == 'shelf': cells[:, :, 15] = 100
        grid = VoxelMap(); grid.header.frame_id = 'map'
        grid.map_id = 'artificial_fixture:'+str(time.time_ns())
        grid.valid, grid.reason, grid.resolution = True, 'ARTIFICIAL_TEST_MAP', .2
        grid.origin = [0., 0., 0.] if scene == 'outside' else [-5., -4., -1.]
        grid.shape, grid.cells = list(cells.shape), cells.ravel().tolist()
    observations = rospy.Publisher('~observations', DynamicObstacleArray, queue_size=1)
    trajectory = rospy.Publisher('~trajectory', Bspline, queue_size=1)
    rng = np.random.default_rng(42)
    position_std = np.array([.05, .05, .02])
    velocity_std = np.array([.08, .08, .03])
    origin = previous = None
    index = 0
    rate = rospy.Rate(20, reset=True)
    while not rospy.is_shutdown():
        now = rospy.Time.now().to_sec()
        if now <= 0:
            rate.sleep(); continue
        if origin is None or now < previous:
            origin, index = now, 0
        previous = now
        elapsed = now-origin
        episode, phase = int(elapsed//8), elapsed % 8
        position = np.array([0., -.8+.2*phase, 1.5]); velocity = np.array([0., .2, 0.])
        if case == 'clear':
            position, velocity = np.array([0., 5., 1.5]), np.zeros(3)
        elif case == 'blocked':
            position, velocity = np.array([-2.4, 0., 1.5]), np.zeros(3)
        msg = DynamicObstacleArray()
        msg.header.frame_id, msg.header.stamp = 'map', rospy.Time.from_sec(now)
        msg.episode, msg.seed, msg.sample_index, msg.episode_time = episode, 42, index, phase
        o = DynamicObstacle(); o.id = 0; o.model_name = 'fixture_box'; o.motion_type = 'unknown'
        o.pose.position = Point(*map(float, position+rng.normal(0, position_std)))
        o.pose.orientation.w = 1.
        o.twist.linear = Vector3(*map(float, velocity+rng.normal(0, velocity_std)))
        o.size, o.radius = Vector3(.6, .6, 1.6), .91
        o.position_covariance = np.diag(position_std**2).ravel().tolist()
        o.velocity_covariance = np.diag(velocity_std**2).ravel().tolist()
        msg.obstacles = [o]
        if case != 'stale' or elapsed < 1.:
            observations.publish(msg)
        if index % 10 == 0:
            if scene:
                grid.header.stamp = rospy.Time.from_sec(max(0., now-(2. if scene == 'stale' else 0.)))
                grid.generated_at = rospy.Time.from_sec(now); grid.revision = index+1
                grid_pub.publish(grid)
            curve = Bspline(); curve.order = 3; curve.traj_id = index
            curve.start_time = rospy.Time.from_sec(now+.3)
            curve.knots = (np.arange(-3, 24)*.2).tolist()
            curve.pos_pts = [Point(-2.4+(i-1)*.24, 0., 1.5) for i in range(23)]
            trajectory.publish(curve)
        index += 1
        rate.sleep()


if __name__ == '__main__':
    rospy.init_node('candidate_demo_fixture'); main()
