#!/usr/bin/env python3
import rospy
import csv
import os
from dynamic_obstacle_sim.msg import DynamicObstacleArray

class ObstacleLogger:
    def __init__(self, save_dir="obstacle_data"):
        os.makedirs(save_dir, exist_ok=True)
        self.save_dir = save_dir
        self.files = {}      # obstacle_id -> file handle
        self.writers = {}    # obstacle_id -> csv writer
        self.first_row = {}  # obstacle_id -> 是否已写表头

        # 订阅真值和观测两个话题
        rospy.Subscriber("/dynamic_obstacles/ground_truth",
                         DynamicObstacleArray, self.callback, callback_args="gt")
        rospy.Subscriber("/dynamic_obstacles",
                         DynamicObstacleArray, self.callback, callback_args="obs")

    def _get_writer(self, obstacle_id, data_type):
        """按 障碍物ID_数据类型 分文件保存"""
        key = (obstacle_id, data_type)
        if key not in self.files:
            filename = os.path.join(
                self.save_dir, f"obs{obstacle_id}_{data_type}.csv"
            )
            f = open(filename, 'w', newline='')
            writer = csv.writer(f)
            writer.writerow([
                'timestamp', 'episode', 'sample_index', 'episode_time',
                'motion_type',
                'pos_x', 'pos_y', 'pos_z',
                'vel_x', 'vel_y', 'vel_z',
                'acc_x', 'acc_y', 'acc_z',
                'size_x', 'size_y', 'size_z', 'radius'
            ])
            self.files[key] = f
            self.writers[key] = writer
        return self.writers[key]

    def callback(self, msg, data_type):
        for obs in msg.obstacles:
            writer = self._get_writer(obs.id, data_type)
            writer.writerow([
                msg.header.stamp.to_sec(),
                msg.episode,
                msg.sample_index,
                msg.episode_time,
                obs.motion_type,
                obs.pose.position.x, obs.pose.position.y, obs.pose.position.z,
                obs.twist.linear.x, obs.twist.linear.y, obs.twist.linear.z,
                obs.accel.linear.x, obs.accel.linear.y, obs.accel.linear.z,
                obs.size.x, obs.size.y, obs.size.z, obs.radius,
            ])

    def close(self):
        for f in self.files.values():
            f.close()

if __name__ == "__main__":
    rospy.init_node("obstacle_logger")
    logger = ObstacleLogger(save_dir="obstacle_data")
    rospy.on_shutdown(logger.close)
    rospy.spin()
