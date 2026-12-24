#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 确定性 Gazebo 动态障碍物生成节点 (ROS Noetic)
 Deterministic Gazebo Dynamic-Obstacle Generator for ROS Noetic
================================================================================

【设计目标】
  1. 确定性复现：给定相同的 seed 和 episode，每次运行产生完全相同的障碍物
     运动轨迹和噪声序列，便于强化学习/规划算法的实验复现与对比。
  2. 真值与观测分离：
     - ground_truth 话题：包含真实运动模式(motion_type)、位置、速度、加速度，
       供评估器(evaluator)使用，不应对规划算法可见。
     - observation 话题(/dynamic_obstacles)：仅包含带高斯噪声的位置和速度，
       motion_type 强制设为 "unknown"，加速度置零，避免规划算法"偷看"未来
       运动模型信息，模拟真实感知模块的输出。
  3. Gazebo 精确驱动：通过 /gazebo/set_model_state 话题直接设置模型位姿和
     速度；两次命令之间仍可能发生积分与调度误差，需要单独验证模型状态。

【运行依赖】
  - ROS Noetic (rospy, rospkg)
  - gazebo_msgs (ModelState, SpawnModel)
  - geometry_msgs (Pose)
  - std_srvs (Trigger)
  - 自定义消息包 dynamic_obstacle_sim (DynamicObstacle, DynamicObstacleArray)
  - Gazebo 仿真环境需已启动

【配套文件】
  - config/*.yaml：障碍物配置（运动模式、初始位姿、噪声参数等）
  - models/dynamic_box/model.sdf：障碍物盒子模型 SDF 模板
================================================================================
"""

import math          # 数学函数（hypot, atan2, sin, cos, floor 等）
import os            # 文件路径拼接
import random        # 高斯噪声生成（每个障碍物/采样点使用独立 Random 实例）
import threading

import rospy         # ROS Python 客户端库
import rospkg        # ROS 包路径查找工具
from gazebo_msgs.msg import ModelState           # Gazebo 模型状态消息
from gazebo_msgs.srv import SpawnModel           # Gazebo 生成模型服务
from geometry_msgs.msg import Pose               # 位姿消息
from std_srvs.srv import Trigger, TriggerResponse  # 标准触发服务（用于重启）

# 自定义消息：单个动态障碍物 + 障碍物数组
from dynamic_obstacle_sim.msg import DynamicObstacle, DynamicObstacleArray


# ==============================================================================
#  模块级工具函数
# ==============================================================================

def vec3(values, name):
    """
    将长度为3的列表/元组转换为 float 三元组，并做长度校验。

    参数:
        values: 包含3个数值的可迭代对象（如 [0.05, 0.05, 0.02]）
        name:   参数名称，用于报错提示

    返回:
        tuple[float, float, float]: (x, y, z)

    异常:
        ValueError: 输入长度不等于3时抛出
    """
    if len(values) != 3:
        raise ValueError("{} must contain exactly three values".format(name))
    result = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in result):
        raise ValueError("{} must contain finite values".format(name))
    return result


def add(a, b):
    """
    两个三维向量逐元素相加。

    参数:
        a: 向量1，tuple/list (x, y, z)
        b: 向量2，tuple/list (x, y, z)

    返回:
        tuple: (a.x+b.x, a.y+b.y, a.z+b.z)
    """
    return tuple(a[i] + b[i] for i in range(3))


def scale(a, scalar):
    """
    三维向量逐元素乘以标量。

    参数:
        a:      向量 (x, y, z)
        scalar: 标量系数

    返回:
        tuple: (x*scalar, y*scalar, z*scalar)
    """
    return tuple(value * scalar for value in a)


def stable_seed(base_seed, episode, obstacle_id, sample_index):
    """
    生成稳定的32位随机种子，不受 Python hash 随机化(PYTHONHASHSEED)影响。

    【设计动机】
      Python 的内置 hash() 在不同进程间对字符串/整数可能产生不同结果（受
      PYTHONHASHSEED 环境变量影响）。如果直接用 hash() 混合种子，会导致
      同一组 (seed, episode, id, sample) 在不同运行中产生不同的随机数，
      破坏实验确定性。本函数使用纯位运算混合，保证跨进程完全一致。

    【混合算法】
      使用黄金比例常数 0x9E3779B9（2^32 / 黄金分割比）作为增量，配合
      左移6位 + 右移2位的位运算做 avalanche 混合，类似 SplitMix32 的思路。

    参数:
        base_seed:    基础随机种子（来自 yaml 配置，默认42）
        episode:      当前回合编号（循环运行时递增）
        obstacle_id:  障碍物唯一ID
        sample_index: 当前采样点序号（按 publish_rate 计数）

    返回:
        int: 32位无符号整数种子 (0 ~ 2^32-1)
    """
    value = int(base_seed) & 0xFFFFFFFF
    # 依次混合 episode、obstacle_id、sample_index 三个维度
    for item in (episode, obstacle_id, sample_index):
        # 0x9E3779B9 是黄金比例相关常数，增强位扩散效果
        value ^= (int(item) + 0x9E3779B9 + ((value << 6) & 0xFFFFFFFF) + (value >> 2))
        value &= 0xFFFFFFFF  # 保持32位
    return value


def quaternion_from_velocity(velocity):
    """
    根据 xy 平面速度方向计算偏航角(yaw)，返回对应的四元数。

    【用途】
      让 Gazebo 中的障碍物盒子模型始终朝向其运动方向，视觉上更直观。
      仅考虑 xy 平面的朝向（yaw），不考虑俯仰(pitch)和横滚(roll)，
      因为所有障碍物都在固定高度 z=0.8m 的平面内运动。

    参数:
        velocity: 速度向量 (vx, vy, vz)

    返回:
        tuple: (x, y, z, w) 四元数，x=y=0，仅 z/w 非零
    """
    # 计算 xy 平面合速度大小
    speed_xy = math.hypot(velocity[0], velocity[1])
    # 速度极小时 yaw 设为0，避免 atan2(0,0) 的未定义行为
    yaw = math.atan2(velocity[1], velocity[0]) if speed_xy > 1.0e-8 else 0.0
    # 四元数 = (0, 0, sin(yaw/2), cos(yaw/2))，即绕 z 轴旋转 yaw 角
    half = 0.5 * yaw
    return 0.0, 0.0, math.sin(half), math.cos(half)


# ==============================================================================
#  MotionSpec 类：单个障碍物的运动规格与运动学计算
# ==============================================================================

class MotionSpec:
    """
    封装单个动态障碍物的运动参数，并提供按时间查询状态的方法。

    支持的运动模式 (SUPPORTED)：
      - crossing:             横向横穿（匀速直线，语义标签）
      - head_on:              迎面相向（匀速直线，语义标签）
      - constant_velocity:    通用匀速直线
      - constant_acceleration: 恒定加速度运动
      - sharp_turn:           急转弯（turn_time 前匀速A，之后匀速B，突变式）

    注意：crossing / head_on / constant_velocity 三种模式的运动学公式
    完全相同，区别仅在于 motion 标签，用于 ground_truth 中标识场景类型。
    """

    # 受支持的运动模式集合
    SUPPORTED = {"crossing", "head_on", "constant_velocity",
                 "constant_acceleration", "sharp_turn", "sinusoidal"}

    def __init__(self, config):
        """
        从 yaml 配置字典解析单个障碍物的运动参数。

        参数:
            config: dict，包含以下键：
                id              (int, 必需)  障碍物唯一ID
                model_name      (str, 必需)  Gazebo 模型名称
                motion          (str, 必需)  运动模式，须在 SUPPORTED 中
                start           (list[3], 必需) 初始位置 [x, y, z]
                velocity        (list[3], 可选) 初始速度，默认 [0,0,0]
                acceleration    (list[3], 可选) 加速度，默认 [0,0,0]
                velocity_after  (list[3], 可选) 急转弯后的速度，默认=velocity
                turn_time       (float, 可选) 急转弯触发时刻，默认0
                size            (list[3], 可选) 障碍物尺寸 [长,宽,高]，默认[0.6,0.6,1.6]
                radius          (float, 可选) 三维包围球半径，默认=0.5*sqrt(长²+宽²+高²)

        异常:
            ValueError: 运动模式不支持，或 sharp_turn 模式下 turn_time <= 0
        """
        # ---------- 必需参数 ----------
        self.id = int(config["id"])                          # 障碍物唯一编号
        self.model_name = str(config["model_name"])          # Gazebo 中模型名
        self.motion = str(config["motion"])                  # 运动模式字符串

        # 校验运动模式是否受支持
        if self.motion not in self.SUPPORTED:
            raise ValueError(
                "Unsupported motion '{}': {}".format(self.motion, sorted(self.SUPPORTED))
            )

        # ---------- 运动学参数 ----------
        self.start = vec3(config["start"], "start")          # 初始位置 (x,y,z)
        # 初始速度，默认静止
        self.velocity = vec3(config.get("velocity", [0.0, 0.0, 0.0]), "velocity")
        # 加速度，默认零（仅 constant_acceleration 模式使用）
        self.acceleration = vec3(config.get("acceleration", [0.0, 0.0, 0.0]), "acceleration")
        # 急转弯后的速度，默认等于初始速度（即不转弯）
        self.velocity_after = vec3(
            config.get("velocity_after", self.velocity), "velocity_after"
        )
        # 急转弯触发时刻（相对于 episode 开始），默认0
        self.turn_time = float(config.get("turn_time", 0.0))
        # 往复正弦运动参数（仅 sinusoidal 模式使用）
        self.amplitude = vec3(config.get("amplitude", [0.0, 0.0, 0.0]), "amplitude")
        self.period = float(config.get("period", 0.0))
        self.phase = float(config.get("phase", 0.0))

        # ---------- 几何参数 ----------
        # 障碍物包围盒尺寸 [长, 宽, 高]，默认 0.6x0.6x1.6 m
        self.size = vec3(config.get("size", [0.6, 0.6, 1.6]), "size")
        if any(value <= 0 for value in self.size):
            raise ValueError("size must contain positive lengths")
        enclosing_radius = 0.5 * math.sqrt(sum(value * value for value in self.size))
        self.radius = float(
            config.get("radius", enclosing_radius)
        )
        if not math.isfinite(self.radius) or self.radius < enclosing_radius:
            raise ValueError("radius must enclose the entire 3D box (at least {:.6f} m)".format(enclosing_radius))
        if not 0 <= self.id <= 0xFFFFFFFF or not self.model_name:
            raise ValueError("id must be uint32 and model_name must be nonempty")
        if not math.isfinite(self.turn_time) or not math.isfinite(self.period) or not math.isfinite(self.phase):
            raise ValueError("turn_time, period and phase must be finite")

        # ---------- 参数合法性校验 ----------
        # sharp_turn 模式必须指定正的 turn_time，否则无法确定转弯时刻
        if self.motion == "sharp_turn" and self.turn_time <= 0.0:
            raise ValueError("sharp_turn requires turn_time > 0")
        if self.motion == "sinusoidal" and self.period <= 0.0:
            raise ValueError("sinusoidal requires period > 0")

    def state(self, time_from_episode_start):
        """
        计算指定时刻障碍物的真实运动状态（位置、速度、加速度）。

        【运动学公式】
          匀速模式:     p = p0 + v*t;          v = v0;       a = 0
          匀加速模式:   p = p0 + v0*t + 0.5*a*t²; v = v0 + a*t; a = a0
          急转弯模式:   t <= turn_time: 匀速A段
                        t >  turn_time: 从转弯点位置开始匀速B段
                        （转弯瞬间为速度突变，不模拟有限加速度过渡）

        参数:
            time_from_episode_start: 相对于当前 episode 开始的时间 [秒]，
                                     负值会被截断为0

        返回:
            tuple: (position, velocity, acceleration)
                   position:     tuple[3] (x, y, z) [m]
                   velocity:     tuple[3] (vx, vy, vz) [m/s]
                   acceleration: tuple[3] (ax, ay, az) [m/s²]
        """
        # 时间截断：不允许负时间（episode 尚未开始时）
        t = max(0.0, float(time_from_episode_start))

        # ---------- 模式1：匀速直线（crossing / head_on / constant_velocity）----------
        if self.motion in ("crossing", "head_on", "constant_velocity"):
            # p = p0 + v * t
            position = add(self.start, scale(self.velocity, t))
            velocity = self.velocity
            acceleration = (0.0, 0.0, 0.0)

        # ---------- 模式2：恒定加速度 ----------
        elif self.motion == "constant_acceleration":
            # p = p0 + v0*t + 0.5*a*t²
            position = add(
                add(self.start, scale(self.velocity, t)),
                scale(self.acceleration, 0.5 * t * t)
            )
            # v = v0 + a*t
            velocity = add(self.velocity, scale(self.acceleration, t))
            acceleration = self.acceleration

        # ---------- 模式3：平滑往复正弦运动（sinusoidal）----------
        elif self.motion == "sinusoidal":
            omega = 2.0 * math.pi / self.period
            theta = omega * t + self.phase
            position = add(self.start, scale(self.amplitude, math.sin(theta)))
            velocity = scale(self.amplitude, omega * math.cos(theta))
            acceleration = scale(self.amplitude, -(omega * omega) * math.sin(theta))

        # ---------- 模式4：急转弯（sharp_turn）----------
        else:
            # 计算到转弯时刻为止（或当前时刻，取较小值）的位移
            before = min(t, self.turn_time)
            # 转弯时刻的位置（若 t < turn_time，则就是当前位置）
            position_at_turn = add(self.start, scale(self.velocity, before))

            if t <= self.turn_time:
                # 转弯前：使用初始速度匀速运动
                position = position_at_turn
                velocity = self.velocity
            else:
                # 转弯后：从转弯点位置开始，以 velocity_after 匀速运动
                # 注意：这里是位置的"硬切换"，速度在 turn_time 瞬间突变
                position = add(
                    position_at_turn,
                    scale(self.velocity_after, t - self.turn_time)
                )
                velocity = self.velocity_after

            # 急转弯是刻意设计的分段线性突变，转弯瞬间的冲量(impulse)
            # 不表示为有限加速度测量值，因此加速度始终为0
            acceleration = (0.0, 0.0, 0.0)

        return position, velocity, acceleration


# ==============================================================================
#  DynamicObstacleGenerator 类：ROS 节点主类
# ==============================================================================

class DynamicObstacleGenerator:
    """
    动态障碍物生成器 ROS 节点。

    【职责】
      1. 从 ROS 参数服务器加载配置（坐标系、频率、时长、噪声、障碍物列表）
      2. 在 Gazebo 中生成障碍物模型（可选，通过 spawn_models 参数控制）
      3. 以 update_rate 频率更新 Gazebo 模型位姿（驱动可视化）
      4. 以 publish_rate 频率发布 ground_truth 和 observation 两套 ROS 话题
      5. 提供 /dynamic_obstacles/restart 服务，支持不重启节点重新开始仿真

    【时间模型】
      - start_time = 节点启动时刻 + start_delay（给规划算法预留初始化时间）
      - episode 持续 duration 秒
      - loop=True 时，每个 episode 为单程，去程与沿原轨迹反向的返程交替，编号递增
        返程速度反向、加速度不变；端点处瞬时掉头，不模拟有限加速度过渡
      - loop=False 时，episode 结束后障碍物保持在终点位置不动

    【噪声模型】
      观测话题中的位置和速度叠加零均值高斯噪声：
        p_obs = p_true + N(0, position_noise_std²)
        v_obs = v_true + N(0, velocity_noise_std²)
      每个障碍物、每个采样点使用独立的随机数生成器（由 stable_seed 确定），
      保证噪声序列完全可复现。
    """

    def __init__(self):
        """
        节点初始化：加载参数、校验配置、创建发布者/服务、启动定时器。

        从 ROS 参数服务器读取的所有参数均以 ~ 为前缀（私有命名空间），
        对应 launch 文件中 <rosparam> 加载的 yaml 配置。
        """
        # ==================================================================
        #  1. 全局参数加载
        # ==================================================================

        # ROS 消息 header 使用的坐标系
        self.frame_id = str(rospy.get_param("~frame_id", "world"))
        # Gazebo 模型位姿参考坐标系
        self.gazebo_reference_frame = str(
            rospy.get_param("~gazebo_reference_frame", "world")
        )
        # 内部状态更新频率（驱动 Gazebo 模型），单位 Hz，默认50
        self.update_rate = float(rospy.get_param("~update_rate", 50.0))
        # ROS 话题发布频率（ground_truth + observation），单位 Hz，默认20
        self.publish_rate = float(rospy.get_param("~publish_rate", 20.0))
        # 单个 episode 持续时长，单位秒，默认8
        self.duration = float(rospy.get_param("~duration", 8.0))
        # 是否在起点与终点之间循环往返，默认 True
        self.loop = bool(rospy.get_param("~loop", True))
        # 节点启动后延迟多久开始运动，单位秒，默认1（给算法初始化时间）
        self.start_delay = float(rospy.get_param("~start_delay", 1.0))
        # 随机数基础种子，控制噪声序列，默认42
        self.seed = int(rospy.get_param("~seed", 42))
        # 起始 episode 编号，默认0（循环时从该编号开始递增）
        self.base_episode = int(rospy.get_param("~episode", 0))
        # 是否在 Gazebo 中生成模型，默认 True（纯算法测试可设为 False 提速）
        self.spawn_models = bool(rospy.get_param("~spawn_models", True))

        # 位置噪声标准差 [x, y, z]，单位 m，默认 xy=0.05, z=0.02
        self.position_noise_std = vec3(
            rospy.get_param("~position_noise_std", [0.05, 0.05, 0.02]),
            "position_noise_std"
        )
        # 速度噪声标准差 [x, y, z]，单位 m/s，默认 xy=0.08, z=0.03
        self.velocity_noise_std = vec3(
            rospy.get_param("~velocity_noise_std", [0.08, 0.08, 0.03]),
            "velocity_noise_std"
        )

        # ==================================================================
        #  2. 参数合法性校验
        # ==================================================================

        # 频率和时长必须为正数
        if not all(math.isfinite(value) and value > 0 for value in
                   (self.update_rate, self.publish_rate, self.duration)):
            raise ValueError("update_rate, publish_rate and duration must all be positive")
        if not math.isfinite(self.start_delay) or self.start_delay < 0:
            raise ValueError("start_delay must be finite and nonnegative")
        if any(value < 0 for value in self.position_noise_std + self.velocity_noise_std):
            raise ValueError("noise standard deviations must be nonnegative")
        if not self.frame_id or self.frame_id != self.gazebo_reference_frame:
            raise ValueError("frame_id must equal gazebo_reference_frame; transform coordinates in the adapter")
        if not all(0 <= value <= 0xFFFFFFFF for value in (self.seed, self.base_episode)):
            raise ValueError("seed and episode must be uint32")

        # 如果更新频率低于发布频率，可能导致消息突发发布（多个 sample 一次发出）
        if self.update_rate < self.publish_rate:
            rospy.logwarn(
                "update_rate is lower than publish_rate; "
                "samples may be published in bursts"
            )

        # ==================================================================
        #  3. 障碍物列表加载与校验
        # ==================================================================

        # 从参数服务器读取障碍物配置列表
        obstacle_configs = rospy.get_param("~obstacles", [])
        if not obstacle_configs:
            raise ValueError("Parameter ~obstacles is empty")

        # 逐个解析为 MotionSpec 对象
        self.obstacles = [MotionSpec(config) for config in obstacle_configs]

        # 校验障碍物 ID 和 model_name 的唯一性
        ids = [obstacle.id for obstacle in self.obstacles]
        names = [obstacle.model_name for obstacle in self.obstacles]
        if len(ids) != len(set(ids)) or len(names) != len(set(names)):
            raise ValueError("Obstacle ids and model_names must be unique")

        # ==================================================================
        #  4. ROS 发布者创建
        # ==================================================================

        # Gazebo 模型状态发布者：直接设置模型在仿真中的位姿和速度
        # queue_size 设为100，避免高频更新时丢消息
        self.model_state_pub = rospy.Publisher(
            "/gazebo/set_model_state", ModelState, queue_size=100
        )

        # 真值发布者：包含真实运动模式、位置、速度、加速度
        # 仅供评估器使用，规划算法不应订阅此话题
        self.ground_truth_pub = rospy.Publisher(
            "/dynamic_obstacles/ground_truth", DynamicObstacleArray, queue_size=20
        )

        # 观测发布者：带噪声的位置/速度，运动模式=unknown，加速度=0
        # 这是规划算法实际订阅的话题
        self.observation_pub = rospy.Publisher(
            "/dynamic_obstacles", DynamicObstacleArray, queue_size=20
        )

        # ==================================================================
        #  5. Gazebo 模型生成（可选）
        # ==================================================================

        if self.spawn_models:
            self._spawn_gazebo_models()

        # ==================================================================
        #  6. 重启服务 & 定时器 & 状态变量
        # ==================================================================

        # 计算障碍物开始运动的绝对时刻（当前时间 + 启动延迟）
        self.start_time = rospy.Time.now() + rospy.Duration.from_sec(self.start_delay)

        # 状态追踪变量
        self.last_episode = None        # 上一次发布时的 episode 编号
        self.last_sample_index = -1     # 上一次发布的采样点序号
        self.lock = threading.RLock()
        self.last_update_time = rospy.Time.now()
        self.clock_invalid = False
        self.restart_service = rospy.Service(
            "/dynamic_obstacles/restart", Trigger, self._restart
        )

        # 启动主定时器：以 update_rate 频率调用 _update
        # 注意：Gazebo 模型驱动在每次 _update 中执行（高频），
        #       ROS 话题发布按 publish_rate 节流（在 _update 内部判断）
        self.timer = rospy.Timer(
            rospy.Duration.from_sec(1.0 / self.update_rate), self._update, reset=True
        )

        # 启动完成日志
        rospy.loginfo(
            "Dynamic obstacle generator ready: %d obstacles, seed=%d, "
            "%.1f Hz state, %.1f Hz topics",
            len(self.obstacles), self.seed, self.update_rate, self.publish_rate
        )

    # --------------------------------------------------------------------------
    #  Gazebo 模型生成
    # --------------------------------------------------------------------------

    def _spawn_gazebo_models(self):
        """
        在 Gazebo 中为每个障碍物生成一个盒子模型。

        【流程】
          1. 等待 /gazebo/spawn_sdf_model 服务可用
          2. 从 dynamic_obstacle_sim 包中读取 dynamic_box/model.sdf 模板
          3. 对每个障碍物：将模板中的尺寸占位符 "0.6 0.6 1.6" 替换为实际尺寸
          4. 调用 spawn 服务在初始位置生成模型，命名空间为 "dynamic_obstacles"

        【注意】
          - 模型 SDF 中尺寸写死为 "0.6 0.6 1.6" 作为占位符，通过字符串替换实现
            不同障碍物的尺寸定制。如果 SDF 模板中该字符串被修改，此处替换会失效。
          - 生成失败仅打印警告，不中断节点运行（可能 Gazebo 尚未完全就绪）。
        """
        rospy.loginfo("Waiting for /gazebo/spawn_sdf_model")
        # 阻塞等待 Gazebo 的模型生成服务上线
        rospy.wait_for_service("/gazebo/spawn_sdf_model")
        spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)

        # 通过 rospkg 找到功能包路径，拼接模型 SDF 文件路径
        package_path = rospkg.RosPack().get_path("dynamic_obstacle_sim")
        model_path = os.path.join(package_path, "models", "dynamic_box", "model.sdf")

        # 读取 SDF 模板内容
        with open(model_path, "r") as model_file:
            template = model_file.read()

        # 逐个生成障碍物模型
        for obstacle in self.obstacles:
            # 将尺寸格式化为 "x y z" 字符串（保留6位小数）
            size_text = "{:.6f} {:.6f} {:.6f}".format(*obstacle.size)
            # 替换 SDF 模板中的默认尺寸占位符
            model_xml = template.replace("0.6 0.6 1.6", size_text)

            # 构造初始位姿
            initial_pose = Pose()
            initial_pose.position.x, initial_pose.position.y, initial_pose.position.z = obstacle.start
            initial_pose.orientation.w = 1.0  # 单位四元数（无旋转）

            try:
                # 调用 Gazebo 服务生成模型
                # 参数: model_name, model_xml, robot_namespace, initial_pose, reference_frame
                response = spawn(
                    obstacle.model_name,
                    model_xml,
                    "dynamic_obstacles",       # 模型命名空间
                    initial_pose,
                    self.gazebo_reference_frame,
                )
                if response.success:
                    rospy.loginfo("Spawned Gazebo model %s", obstacle.model_name)
                else:
                    rospy.logwarn(
                        "Could not spawn %s: %s",
                        obstacle.model_name, response.status_message
                    )
            except rospy.ServiceException as error:
                # 服务调用异常（如 Gazebo 崩溃），打印警告但不终止节点
                rospy.logwarn("Spawn service failed for %s: %s", obstacle.model_name, error)

    # --------------------------------------------------------------------------
    #  重启服务回调
    # --------------------------------------------------------------------------

    def _restart(self, _request):
        with self.lock:
            try:
                seed = int(rospy.get_param("~seed", self.seed))
                episode = int(rospy.get_param("~episode", self.base_episode))
            except (TypeError, ValueError, OverflowError):
                return TriggerResponse(success=False, message="seed and episode must be uint32")
            if not all(0 <= value <= 0xFFFFFFFF for value in (seed, episode)):
                return TriggerResponse(success=False, message="seed and episode must be uint32")
            if self.clock_invalid:
                return TriggerResponse(success=False, message="Clock reset detected; restart the whole stack")
            self.seed, self.base_episode = seed, episode
            self.start_time = rospy.Time.now() + rospy.Duration.from_sec(self.start_delay)
            self.last_episode = None
            self.last_sample_index = -1
            return TriggerResponse(
                success=True,
                message="Restarted episode {} with seed {}".format(episode, seed))

    def _episode_time(self, now):
        """Negative time is startup hold; non-loop time keeps advancing after motion ends."""
        elapsed = (now - self.start_time).to_sec()
        offset = int(math.floor(elapsed / self.duration)) if self.loop and elapsed >= 0 else 0
        return self.base_episode + offset, elapsed - offset * self.duration, offset

    def _motion_state(self, obstacle, episode, local_time):
        """Reverse alternate legs along the configured trajectory without teleporting."""
        if obstacle.motion == "sinusoidal":
            if self.loop:
                total_time = max(0.0, (episode - self.base_episode) * self.duration + local_time)
            else:
                total_time = max(0.0, min(local_time, self.duration))
            return obstacle.state(total_time)
        motion_time = max(0.0, min(local_time, self.duration))
        returning = self.loop and (episode - self.base_episode) % 2 == 1
        if returning:
            motion_time = self.duration - motion_time
        position, velocity, acceleration = obstacle.state(motion_time)
        if returning:
            # 时间反演只改变速度符号，二阶导数（加速度）保持不变。
            velocity = scale(velocity, -1.0)
        return position, velocity, acceleration

    def _update(self, event):
        """Publish the newest nominal sample, including stationary startup/end phases.

        sample_index counts from restart (including start_delay), without resetting
        at loop boundaries. Missed ticks remain gaps instead of a stale catch-up burst.
        """
        with self.lock:
            now = event.current_real
            if now < self.last_update_time:
                self.clock_invalid = True
                rospy.logerr("Simulation clock moved backwards; restart the whole stack")
            self.last_update_time = now
            if self.clock_invalid or now.to_sec() <= 0:
                return
            episode, local_time, _ = self._episode_time(now)
            if episode > 0xFFFFFFFF:
                rospy.logerr_throttle(2, "Episode exceeds uint32; restart with a smaller episode")
                return
            hold = local_time < 0 or (not self.loop and local_time >= self.duration)
            self._publish_gazebo_states(episode, local_time, hold=hold)

            origin = self.start_time - rospy.Duration.from_sec(self.start_delay)
            sample_index = int(math.floor((now - origin).to_sec() * self.publish_rate + 1.0e-9))
            if sample_index <= self.last_sample_index:
                return
            if sample_index > 0xFFFFFFFF:
                rospy.logerr_throttle(2, "Sample index exceeds uint32; restart the episode")
                return
            stamp = origin + rospy.Duration.from_sec(sample_index / self.publish_rate)
            if stamp.to_sec() <= 0:
                return
            episode, sample_time, _ = self._episode_time(stamp)
            self.last_episode = episode
            self.last_sample_index = sample_index
            self.ground_truth_pub.publish(self._make_array(
                episode, sample_index, sample_time, stamp, noisy=False))
            self.observation_pub.publish(self._make_array(
                episode, sample_index, sample_time, stamp, noisy=True))

    def _publish_gazebo_states(self, episode, local_time, hold=False):
        """
        将所有障碍物的当前位姿和速度发布到 /gazebo/set_model_state，
        驱动 Gazebo 中的模型运动。

        【为什么用 set_model_state 而不是物理引擎？】
          Gazebo 物理引擎（ODE/Bullet）积分会有数值误差和碰撞响应，
          无法保证障碍物严格按照数学公式运动。通过 set_model_state
          周期性设置模型目标位姿和速度；实际状态受物理更新与调度影响。
          这不能证明模型之间没有碰撞，也不能替代独立碰撞检查。

        参数:
            episode: 当前回合编号（相对于 base_episode 的奇偶决定往返方向）
            local_time: 当前 episode 内的局部时间 [秒]
        """
        for obstacle in self.obstacles:
            # 查询障碍物在当前时刻的真实状态
            position, velocity, _ = self._motion_state(obstacle, episode, local_time)

            # 根据速度方向计算朝向四元数
            orientation = quaternion_from_velocity(velocity)

            # 构造 Gazebo ModelState 消息
            state = ModelState()
            state.model_name = obstacle.model_name
            state.reference_frame = self.gazebo_reference_frame

            # 设置位置
            state.pose.position.x, state.pose.position.y, state.pose.position.z = position

            # 设置朝向（四元数）
            (
                state.pose.orientation.x,
                state.pose.orientation.y,
                state.pose.orientation.z,
                state.pose.orientation.w,
            ) = orientation

            # 等待/结束阶段清零速度，避免两次位姿设置之间继续积分漂移。
            command_velocity = (0.0, 0.0, 0.0) if hold else velocity
            state.twist.linear.x, state.twist.linear.y, state.twist.linear.z = command_velocity

            # 发布到 Gazebo
            self.model_state_pub.publish(state)

    # --------------------------------------------------------------------------
    #  构造 DynamicObstacleArray 消息（真值或观测）
    # --------------------------------------------------------------------------

    def _make_array(self, episode, sample_index, local_time, stamp, noisy):
        """
        构造一个 DynamicObstacleArray 消息，包含所有障碍物的当前状态。

        【真值模式 (noisy=False)】
          - 位置/速度/加速度：使用 MotionSpec.state() 的真实值
          - motion_type：真实运动模式标签（如 "crossing"）
          - 协方差矩阵：全零（真值无不确定性）

        【观测模式 (noisy=True)】
          - 位置/速度：真实值叠加零均值高斯噪声
          - 加速度：强制置零（不泄露运动模型信息）
          - motion_type：强制设为 "unknown"（不泄露运动模式）
          - 协方差矩阵：对角元素为对应轴的噪声方差

        【噪声可复现性】
          每个障碍物、每个采样点使用独立的 random.Random 实例，
          种子由 stable_seed(seed, episode, obstacle_id, sample_index) 确定。
          这保证了：
            1. 不同障碍物的噪声互不相关
            2. 同一障碍物不同时刻的噪声序列固定
            3. 相同 (seed, episode, id, sample) 永远产生相同噪声

        参数:
            episode:      当前回合编号
            sample_index: 当前采样点序号
            local_time:   当前回合内局部时间 [秒]
            stamp:        消息时间戳（名义时间）
            noisy:        bool，True=观测模式（加噪声），False=真值模式

        返回:
            DynamicObstacleArray: 包含所有障碍物状态的消息
        """
        # ---- 构造数组消息头部 ----
        result = DynamicObstacleArray()
        result.header.stamp = stamp
        result.header.frame_id = self.frame_id
        result.episode = episode          # 当前回合编号
        result.seed = self.seed           # 基础种子（便于下游复现）
        result.sample_index = sample_index  # 采样点序号
        result.episode_time = local_time    # 回合内局部时间

        # ---- 构造协方差矩阵（3x3，行优先展开为9元素列表）----
        position_covariance = [0.0] * 9
        velocity_covariance = [0.0] * 9

        if noisy:
            # 观测模式：协方差对角元素 = 噪声标准差的平方（方差）
            # 矩阵布局：[xx, xy, xz, yx, yy, yz, zx, zy, zz]
            for axis in range(3):
                position_covariance[3 * axis + axis] = self.position_noise_std[axis] ** 2
                velocity_covariance[3 * axis + axis] = self.velocity_noise_std[axis] ** 2

        # ---- 逐个障碍物构造消息 ----
        for obstacle in self.obstacles:
            # 查询真实状态
            position, velocity, acceleration = self._motion_state(obstacle, episode, local_time)
            # 等待和结束阶段保持位置；边界处的瞬时速度跳变没有有限加速度描述。
            terminal_hold = local_time < 0 or (not self.loop and local_time >= self.duration)
            held_orientation = quaternion_from_velocity(velocity)
            if terminal_hold:
                velocity = (0.0, 0.0, 0.0)
                acceleration = (0.0, 0.0, 0.0)  # 保持阶段值，不描述停止冲量

            if noisy:
                # ===== 观测模式：叠加噪声，隐藏模型信息 =====
                # 为每个障碍物每个采样点创建独立的随机数生成器
                rng = random.Random(
                    stable_seed(self.seed, episode, obstacle.id, sample_index)
                )
                # 位置叠加高斯噪声：p_obs = p_true + N(0, std²)
                position = tuple(
                    position[axis] + rng.gauss(0.0, self.position_noise_std[axis])
                    for axis in range(3)
                )
                # 速度叠加高斯噪声：v_obs = v_true + N(0, std²)
                velocity = tuple(
                    velocity[axis] + rng.gauss(0.0, self.velocity_noise_std[axis])
                    for axis in range(3)
                )
                # 加速度强制置零：避免泄露匀加速等运动模型信息
                published_acceleration = (0.0, 0.0, 0.0)
                # 运动模式强制设为 unknown：模拟感知模块无法识别运动意图
                published_motion = "unknown"
            else:
                # ===== 真值模式：直接使用真实值 =====
                published_acceleration = acceleration
                published_motion = obstacle.motion

            # 根据（可能带噪声的）速度计算朝向
            orientation = held_orientation if terminal_hold else quaternion_from_velocity(velocity)

            # ---- 构造单个 DynamicObstacle 消息 ----
            message = DynamicObstacle()
            message.id = obstacle.id                    # 障碍物ID
            message.model_name = obstacle.model_name    # 模型名称
            message.motion_type = published_motion      # 运动模式（真值=真实，观测=unknown）

            # 位置
            message.pose.position.x, message.pose.position.y, message.pose.position.z = position
            # 朝向四元数
            (
                message.pose.orientation.x,
                message.pose.orientation.y,
                message.pose.orientation.z,
                message.pose.orientation.w,
            ) = orientation

            # 线速度
            message.twist.linear.x, message.twist.linear.y, message.twist.linear.z = velocity
            # 线加速度（真值=真实，观测=0）
            (
                message.accel.linear.x,
                message.accel.linear.y,
                message.accel.linear.z,
            ) = published_acceleration

            # 几何尺寸和碰撞半径
            message.size.x, message.size.y, message.size.z = obstacle.size
            message.radius = obstacle.radius

            # 协方差矩阵
            message.position_covariance = position_covariance
            message.velocity_covariance = velocity_covariance

            # 添加到数组
            result.obstacles.append(message)

        return result


# ==============================================================================
#  程序入口
# ==============================================================================

if __name__ == "__main__":
    """
    节点入口函数。

    【执行流程】
      1. 初始化 ROS 节点 "dynamic_obstacle_generator"
      2. 实例化 DynamicObstacleGenerator（加载参数、生成模型、启动定时器）
      3. rospy.spin() 进入事件循环，等待定时器回调和服务请求
      4. 若初始化阶段抛出配置相关异常，打印 fatal 日志并重新抛出

    【异常处理】
      捕获 KeyError（缺少必需参数）、TypeError（参数类型错误）、
      ValueError（参数值非法）、rospy.ROSException（ROS 初始化失败），
      打印致命错误日志后退出，便于在 launch 日志中定位配置问题。
    """
    rospy.init_node("dynamic_obstacle_generator")
    try:
        DynamicObstacleGenerator()
        rospy.spin()
    except (KeyError, TypeError, ValueError, rospy.ROSException) as error:
        rospy.logfatal("Dynamic obstacle generator failed: %s", error)
        raise
