#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 动态障碍物轨迹与误差可视化脚本（无 pandas 依赖版）
 plot_trajectories.py
================================================================================

【功能】
  读取 obstacle_logger.py 生成的 CSV 文件（obs{id}_gt.csv 和 obs{id}_obs.csv），
  为每个障碍物绘制：
    1. XY 平面轨迹对比图（真值 vs 带噪声观测，含起点/终点/运动方向）
    2. 位置误差曲线图（x/y/z 各轴误差 + 欧氏距离误差）
    3. 速度误差曲线图（x/y/z 各轴误差 + 合速度误差）

【依赖】仅需 numpy + matplotlib（Python 标准库 csv 读取数据，无需 pandas）
    在运行脚本的 Python 环境中安装 numpy 和 matplotlib。
    例如：conda install -n code "python=3.9" numpy matplotlib

【环境隔离】
    直接运行时，使用同一个解释器以 -I 隔离模式重新启动一次，再导入依赖。
    忽略 PYTHONPATH、用户级包目录和脚本目录，避免加载其他环境中的 NumPy。
    本脚本不依赖 ROS 或同目录 Python 模块；数据与输出目录的含义不变。
    -I 不会移除解释器环境内部 .pth / sitecustomize 注入的路径。
    被其他程序 import 时不会重新启动；调用方应自行选择正确的 Python 环境。

【输入 CSV 列】
    timestamp, episode, sample_index, episode_time, motion_type,
    pos_x, pos_y, pos_z, vel_x, vel_y, vel_z,
    acc_x, acc_y, acc_z, size_x, size_y, size_z, radius

【用法】
    python3 plot_trajectories.py --check-env
    python3 plot_trajectories.py --data-dir obstacle_data --output-dir plots
================================================================================
"""

import os
import sys

# 必须在导入 NumPy/Matplotlib 前隔离；仅删除 os.environ 中的 PYTHONPATH
# 不会清理已经初始化的 sys.path。使用当前解释器重新启动，保留参数和工作目录。
if __name__ == '__main__' and not sys.flags.isolated:
    os.execv(sys.executable, [
        sys.executable, '-I', os.path.abspath(__file__), *sys.argv[1:]
    ])

import re
import csv
import glob
import argparse

try:
    import numpy as np
    import matplotlib
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyArrowPatch
except ImportError as exc:
    if __name__ != '__main__':
        raise
    print(f'[依赖导入失败] {exc}', file=sys.stderr)
    print(f'[Python] {sys.executable}', file=sys.stderr)
    print(f'[环境目录] {sys.prefix}', file=sys.stderr)
    print(f'[隔离模式] {bool(sys.flags.isolated)}', file=sys.stderr)
    print('[包搜索路径]\n  ' + '\n  '.join(sys.path), file=sys.stderr)
    print('请在上述 Python 环境中安装或修复 numpy、matplotlib。\n'
          '如果 Conda 解释器在隔离模式下仍加载 /usr/lib/python3/dist-packages，\n'
          '请检查该环境的 .pth 或 sitecustomize 配置。', file=sys.stderr)
    raise SystemExit(1) from None

# ------------------------------------------------------------------------------
#  全局绘图样式
# ------------------------------------------------------------------------------
matplotlib.rcParams['font.sans-serif'] = [
    'WenQuanYi Micro Hei', 'Noto Sans CJK SC', 'SimHei',
    'Microsoft YaHei', 'DejaVu Sans'
]
matplotlib.rcParams['axes.unicode_minus'] = False
matplotlib.rcParams['figure.dpi'] = 120
matplotlib.rcParams['savefig.dpi'] = 200
matplotlib.rcParams['savefig.bbox'] = 'tight'
matplotlib.rcParams['lines.linewidth'] = 1.5
matplotlib.rcParams['axes.grid'] = True
matplotlib.rcParams['grid.alpha'] = 0.3
matplotlib.rcParams['grid.linestyle'] = '--'

COLOR_GT = '#1f77b4'
COLOR_OBS = '#ff7f0e'
COLOR_ERR_X = '#d62728'
COLOR_ERR_Y = '#2ca02c'
COLOR_ERR_Z = '#9467bd'
COLOR_ERR_NORM = '#000000'


# ------------------------------------------------------------------------------
#  轻量 CSV 读取器（替代 pandas）
# ------------------------------------------------------------------------------

def read_csv_columns(filepath):
    """
    读取 CSV 文件，返回 (列名列表, 数据行列表)。
    数值列自动转为 float，非数值列保留字符串。
    """
    with open(filepath, 'r', newline='') as f:
        reader = csv.reader(f)
        headers = next(reader)
        rows = list(reader)

    # 预解析：判断每列是否为数值
    col_is_numeric = [True] * len(headers)
    for row in rows:
        for i, val in enumerate(row):
            if col_is_numeric[i]:
                try:
                    float(val)
                except (ValueError, TypeError):
                    col_is_numeric[i] = False

    # 转置为列字典
    data = {}
    for i, col_name in enumerate(headers):
        if col_is_numeric[i]:
            data[col_name] = np.array([float(row[i]) for row in rows])
        else:
            data[col_name] = [row[i] for row in rows]

    return headers, data


def sort_by_key(data, key='episode_time'):
    """按指定列排序（原地返回新字典）。"""
    order = np.argsort(data[key])
    sorted_data = {}
    for k, v in data.items():
        if isinstance(v, np.ndarray):
            sorted_data[k] = v[order]
        else:
            sorted_data[k] = [v[i] for i in order]
    return sorted_data


def inner_join_on_time(gt_data, obs_data, key='episode_time'):
    """
    按 episode_time 做内连接，返回对齐后的数组字典。
    由于真值和观测频率相同且时间戳一致，直接用集合交集匹配。
    """
    gt_times = gt_data[key]
    obs_times = obs_data[key]

    # 用字典建立 obs 时间 -> 索引 的映射
    obs_index_map = {float(t): i for i, t in enumerate(obs_times)}

    # 找出共同时间点
    common_indices_gt = []
    common_indices_obs = []
    for i, t in enumerate(gt_times):
        ft = float(t)
        if ft in obs_index_map:
            common_indices_gt.append(i)
            common_indices_obs.append(obs_index_map[ft])

    common_indices_gt = np.array(common_indices_gt)
    common_indices_obs = np.array(common_indices_obs)

    merged = {}
    for col in gt_data:
        v = gt_data[col]
        merged['gt_' + col] = v[common_indices_gt] if isinstance(v, np.ndarray) else [v[i] for i in common_indices_gt]
    for col in obs_data:
        v = obs_data[col]
        merged['obs_' + col] = v[common_indices_obs] if isinstance(v, np.ndarray) else [v[i] for i in common_indices_obs]

    return merged


# ------------------------------------------------------------------------------
#  文件发现
# ------------------------------------------------------------------------------

def discover_obstacle_ids(data_dir):
    gt_files = glob.glob(os.path.join(data_dir, "obs*_gt.csv"))
    obs_files = glob.glob(os.path.join(data_dir, "obs*_obs.csv"))

    gt_ids = set()
    obs_ids = set()
    for f in gt_files:
        m = re.search(r'obs(\d+)_gt\.csv', os.path.basename(f))
        if m:
            gt_ids.add(int(m.group(1)))
    for f in obs_files:
        m = re.search(r'obs(\d+)_obs\.csv', os.path.basename(f))
        if m:
            obs_ids.add(int(m.group(1)))

    valid_ids = sorted(gt_ids & obs_ids)
    if not valid_ids:
        print(f"[警告] 在 {data_dir} 中未找到同时包含 _gt.csv 和 _obs.csv 的障碍物文件")
    return valid_ids


def load_obstacle_data(data_dir, obstacle_id):
    gt_path = os.path.join(data_dir, f"obs{obstacle_id}_gt.csv")
    obs_path = os.path.join(data_dir, f"obs{obstacle_id}_obs.csv")

    _, gt_data = read_csv_columns(gt_path)
    _, obs_data = read_csv_columns(obs_path)

    gt_data = sort_by_key(gt_data, 'episode_time')
    obs_data = sort_by_key(obs_data, 'episode_time')

    merged = inner_join_on_time(gt_data, obs_data, 'episode_time')

    return gt_data, obs_data, merged


# ------------------------------------------------------------------------------
#  误差计算
# ------------------------------------------------------------------------------

def compute_errors(merged):
    t = merged['gt_episode_time']

    pos_err_x = merged['obs_pos_x'] - merged['gt_pos_x']
    pos_err_y = merged['obs_pos_y'] - merged['gt_pos_y']
    pos_err_z = merged['obs_pos_z'] - merged['gt_pos_z']
    pos_err_norm = np.sqrt(pos_err_x**2 + pos_err_y**2 + pos_err_z**2)

    vel_err_x = merged['obs_vel_x'] - merged['gt_vel_x']
    vel_err_y = merged['obs_vel_y'] - merged['gt_vel_y']
    vel_err_z = merged['obs_vel_z'] - merged['gt_vel_z']
    vel_err_norm = np.sqrt(vel_err_x**2 + vel_err_y**2 + vel_err_z**2)

    return {
        'time': t,
        'pos_err_x': pos_err_x, 'pos_err_y': pos_err_y, 'pos_err_z': pos_err_z,
        'pos_err_norm': pos_err_norm,
        'vel_err_x': vel_err_x, 'vel_err_y': vel_err_y, 'vel_err_z': vel_err_z,
        'vel_err_norm': vel_err_norm,
    }


# ------------------------------------------------------------------------------
#  绘图函数
# ------------------------------------------------------------------------------

def plot_xy_trajectory(ax, gt_data, obs_data, obstacle_id):
    ax.plot(gt_data['pos_x'], gt_data['pos_y'],
            color=COLOR_GT, linewidth=2.0, label='Ground Truth (真值)', zorder=3)
    ax.scatter(obs_data['pos_x'], obs_data['pos_y'],
               color=COLOR_OBS, s=8, alpha=0.5, label='Observation (观测)', zorder=2)

    sx, sy = gt_data['pos_x'][0], gt_data['pos_y'][0]
    ex, ey = gt_data['pos_x'][-1], gt_data['pos_y'][-1]
    ax.scatter(sx, sy, color='#2ca02c', marker='^', s=120, zorder=5,
               label=f'Start (起点) [{sx:.2f}, {sy:.2f}]')
    ax.scatter(ex, ey, color='#d62728', marker='x', s=120, linewidths=2.5, zorder=5,
               label=f'End (终点) [{ex:.2f}, {ey:.2f}]')

    n = len(gt_data['pos_x'])
    n_arrows = min(5, n)
    if n_arrows >= 2:
        indices = np.linspace(0, n - 2, n_arrows, dtype=int)
        for idx in indices:
            x0, y0 = gt_data['pos_x'][idx], gt_data['pos_y'][idx]
            x1, y1 = gt_data['pos_x'][idx + 1], gt_data['pos_y'][idx + 1]
            dx, dy = x1 - x0, y1 - y0
            if np.hypot(dx, dy) > 1e-6:
                arrow = FancyArrowPatch(
                    (x0, y0), (x0 + dx * 0.6, y0 + dy * 0.6),
                    arrowstyle='->', mutation_scale=15,
                    color=COLOR_GT, linewidth=1.5, alpha=0.7, zorder=4
                )
                ax.add_patch(arrow)

    ax.set_xlabel('X Position [m]', fontsize=11)
    ax.set_ylabel('Y Position [m]', fontsize=11)
    ax.set_title(f'Obstacle {obstacle_id} - XY Trajectory (XY平面轨迹对比)',
                 fontsize=12, fontweight='bold')
    ax.legend(loc='best', fontsize=9, framealpha=0.9)
    ax.set_aspect('equal', adjustable='box')


def plot_position_error(ax, errors, obstacle_id):
    t = errors['time']
    for key, color, label in [
        ('pos_err_x', COLOR_ERR_X, 'X'),
        ('pos_err_y', COLOR_ERR_Y, 'Y'),
        ('pos_err_z', COLOR_ERR_Z, 'Z'),
    ]:
        v = errors[key]
        ax.plot(t, v, color=color, linewidth=1.2,
                label=f'{label} error (μ={np.mean(v):.4f}, σ={np.std(v):.4f})')
    ax.axhline(y=0, color='black', linewidth=0.8, linestyle='-', alpha=0.5)
    ax.set_xlabel('Episode Time [s]', fontsize=11)
    ax.set_ylabel('Position Error [m]\n(Observation - Ground Truth)', fontsize=11)
    ax.set_title(f'Obstacle {obstacle_id} - Position Error (位置误差曲线)',
                 fontsize=12, fontweight='bold')
    ax.legend(loc='best', fontsize=8, framealpha=0.9)


def plot_position_error_norm(ax, errors, obstacle_id):
    t = errors['time']
    err = errors['pos_err_norm']
    mean_val, std_val, max_val = np.mean(err), np.std(err), np.max(err)

    ax.plot(t, err, color=COLOR_ERR_NORM, linewidth=1.5, label='Euclidean error')
    ax.axhline(y=mean_val, color='#d62728', linewidth=1.2, linestyle='--',
               label=f'Mean = {mean_val:.4f} m')
    ax.axhline(y=mean_val + std_val, color='#ff7f0e', linewidth=1.0, linestyle=':',
               label=f'Mean+σ = {mean_val + std_val:.4f} m')
    ax.axhline(y=mean_val - std_val, color='#ff7f0e', linewidth=1.0, linestyle=':', alpha=0.5)

    ax.set_xlabel('Episode Time [s]', fontsize=11)
    ax.set_ylabel('Position Error Norm [m]', fontsize=11)
    ax.set_title(
        f'Obstacle {obstacle_id} - Position Error Norm (位置欧氏距离误差)\n'
        f'Mean={mean_val:.4f}m, Std={std_val:.4f}m, Max={max_val:.4f}m',
        fontsize=12, fontweight='bold'
    )
    ax.legend(loc='best', fontsize=9, framealpha=0.9)
    ax.set_ylim(bottom=0)


def plot_velocity_error(ax, errors, obstacle_id):
    t = errors['time']
    for key, color, label in [
        ('vel_err_x', COLOR_ERR_X, 'X'),
        ('vel_err_y', COLOR_ERR_Y, 'Y'),
        ('vel_err_z', COLOR_ERR_Z, 'Z'),
    ]:
        v = errors[key]
        ax.plot(t, v, color=color, linewidth=1.2,
                label=f'{label} error (μ={np.mean(v):.4f}, σ={np.std(v):.4f})')
    ax.axhline(y=0, color='black', linewidth=0.8, linestyle='-', alpha=0.5)
    ax.set_xlabel('Episode Time [s]', fontsize=11)
    ax.set_ylabel('Velocity Error [m/s]\n(Observation - Ground Truth)', fontsize=11)
    ax.set_title(f'Obstacle {obstacle_id} - Velocity Error (速度误差曲线)',
                 fontsize=12, fontweight='bold')
    ax.legend(loc='best', fontsize=8, framealpha=0.9)


def plot_velocity_error_norm(ax, errors, obstacle_id):
    t = errors['time']
    err = errors['vel_err_norm']
    mean_val, std_val, max_val = np.mean(err), np.std(err), np.max(err)

    ax.plot(t, err, color=COLOR_ERR_NORM, linewidth=1.5, label='Speed error norm')
    ax.axhline(y=mean_val, color='#d62728', linewidth=1.2, linestyle='--',
               label=f'Mean = {mean_val:.4f} m/s')
    ax.axhline(y=mean_val + std_val, color='#ff7f0e', linewidth=1.0, linestyle=':',
               label=f'Mean+σ = {mean_val + std_val:.4f} m/s')

    ax.set_xlabel('Episode Time [s]', fontsize=11)
    ax.set_ylabel('Velocity Error Norm [m/s]', fontsize=11)
    ax.set_title(
        f'Obstacle {obstacle_id} - Velocity Error Norm (速度合误差)\n'
        f'Mean={mean_val:.4f}m/s, Std={std_val:.4f}m/s, Max={max_val:.4f}m/s',
        fontsize=12, fontweight='bold'
    )
    ax.legend(loc='best', fontsize=9, framealpha=0.9)
    ax.set_ylim(bottom=0)


# ------------------------------------------------------------------------------
#  综合绘图
# ------------------------------------------------------------------------------

def plot_obstacle_combined(gt_data, obs_data, merged, obstacle_id, output_dir, dpi=200):
    errors = compute_errors(merged)

    fig = plt.figure(figsize=(14, 16))
    gs = fig.add_gridspec(3, 2, height_ratios=[1.2, 1, 1], hspace=0.35, wspace=0.25)

    ax_traj = fig.add_subplot(gs[0, :])
    ax_pos_err = fig.add_subplot(gs[1, 0])
    ax_pos_norm = fig.add_subplot(gs[1, 1])
    ax_vel_err = fig.add_subplot(gs[2, 0])
    ax_vel_norm = fig.add_subplot(gs[2, 1])

    plot_xy_trajectory(ax_traj, gt_data, obs_data, obstacle_id)
    plot_position_error(ax_pos_err, errors, obstacle_id)
    plot_position_error_norm(ax_pos_norm, errors, obstacle_id)
    plot_velocity_error(ax_vel_err, errors, obstacle_id)
    plot_velocity_error_norm(ax_vel_norm, errors, obstacle_id)

    motion_type = gt_data['motion_type'][0] if 'motion_type' in gt_data else 'unknown'
    n_gt = len(gt_data['pos_x'])
    n_obs = len(obs_data['pos_x'])
    n_merged = len(merged['gt_pos_x'])

    fig.suptitle(
        f'Obstacle {obstacle_id} Analysis (运动模式: {motion_type})\n'
        f'数据点数: 真值={n_gt}, 观测={n_obs}, 对齐={n_merged}',
        fontsize=14, fontweight='bold', y=0.995
    )

    output_path = os.path.join(output_dir, f'obstacle_{obstacle_id}_analysis.png')
    fig.savefig(output_path, dpi=dpi, bbox_inches='tight')
    plt.close(fig)

    print(f"  [Obstacle {obstacle_id}] 运动模式: {motion_type}")
    print(f"    位置误差: mean={np.mean(errors['pos_err_norm']):.4f}m, "
          f"std={np.std(errors['pos_err_norm']):.4f}m, "
          f"max={np.max(errors['pos_err_norm']):.4f}m")
    print(f"    速度误差: mean={np.mean(errors['vel_err_norm']):.4f}m/s, "
          f"std={np.std(errors['vel_err_norm']):.4f}m/s, "
          f"max={np.max(errors['vel_err_norm']):.4f}m/s")
    print(f"    图片已保存: {output_path}")

    return output_path


def plot_all_trajectories(data_dict, output_dir, dpi=200):
    fig, ax = plt.subplots(figsize=(10, 8))
    colors = plt.cm.tab10(np.linspace(0, 1, max(len(data_dict), 10)))

    for idx, (obs_id, (gt_data, _, _)) in enumerate(sorted(data_dict.items())):
        color = colors[idx % len(colors)]
        motion = gt_data['motion_type'][0] if 'motion_type' in gt_data else 'unknown'

        ax.plot(gt_data['pos_x'], gt_data['pos_y'],
                color=color, linewidth=2.0,
                label=f'Obstacle {obs_id} ({motion})')
        ax.scatter(gt_data['pos_x'][0], gt_data['pos_y'][0],
                   color=color, marker='^', s=100, zorder=5,
                   edgecolors='black', linewidths=0.5)
        ax.scatter(gt_data['pos_x'][-1], gt_data['pos_y'][-1],
                   color=color, marker='x', s=100, linewidths=2.5, zorder=5)

    ax.set_xlabel('X Position [m]', fontsize=12)
    ax.set_ylabel('Y Position [m]', fontsize=12)
    ax.set_title('All Obstacles Ground Truth Trajectories (所有障碍物真值轨迹)',
                 fontsize=13, fontweight='bold')
    ax.legend(loc='best', fontsize=10, framealpha=0.9)
    ax.set_aspect('equal', adjustable='box')

    output_path = os.path.join(output_dir, 'all_obstacles_trajectories.png')
    fig.savefig(output_path, dpi=dpi, bbox_inches='tight')
    plt.close(fig)
    print(f"  [全局] 所有障碍物轨迹叠加图已保存: {output_path}")
    return output_path


# ------------------------------------------------------------------------------
#  主函数
# ------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description='动态障碍物轨迹与误差可视化脚本（无pandas依赖）',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="示例:\n  python3 plot_trajectories.py\n  python3 plot_trajectories.py --data-dir obstacle_data --output-dir plots\n"
    )
    parser.add_argument('--data-dir', type=str, default='obstacle_data',
                        help='CSV 文件所在目录 (默认: ./obstacle_data)')
    parser.add_argument('--output-dir', type=str, default='plots',
                        help='图片输出目录 (默认: ./plots)')
    parser.add_argument('--dpi', type=int, default=200, help='输出图片 DPI (默认: 200)')
    parser.add_argument('--show', action='store_true', help='显示图片窗口')
    parser.add_argument('--check-env', action='store_true',
                        help='打印解释器、隔离状态和依赖路径后退出，不读取 CSV')
    args = parser.parse_args()

    if args.check_env:
        print(f'Python: {sys.executable}')
        print(f'Python version: {sys.version.split()[0]}')
        print(f'Isolated: {bool(sys.flags.isolated)}')
        print(f'NumPy {np.__version__}: {np.__file__}')
        print(f'Matplotlib {matplotlib.__version__}: {matplotlib.__file__}')
        return

    if not os.path.isdir(args.data_dir):
        print(f"[错误] 数据目录不存在: {args.data_dir}")
        return

    os.makedirs(args.output_dir, exist_ok=True)

    print(f"[信息] 扫描数据目录: {args.data_dir}")
    obstacle_ids = discover_obstacle_ids(args.data_dir)
    if not obstacle_ids:
        print("[错误] 未找到有效的障碍物数据文件，退出。")
        return

    print(f"[信息] 发现 {len(obstacle_ids)} 个障碍物: ID = {obstacle_ids}")
    print("-" * 60)

    data_dict = {}
    for obs_id in obstacle_ids:
        try:
            gt_data, obs_data, merged = load_obstacle_data(args.data_dir, obs_id)
            data_dict[obs_id] = (gt_data, obs_data, merged)
            plot_obstacle_combined(gt_data, obs_data, merged, obs_id, args.output_dir, dpi=args.dpi)
        except Exception as e:
            print(f"  [错误] 处理障碍物 {obs_id} 时失败: {e}")
            import traceback
            traceback.print_exc()

    print("-" * 60)
    if data_dict:
        plot_all_trajectories(data_dict, args.output_dir, dpi=args.dpi)

    print("-" * 60)
    print(f"[完成] 所有图片已保存到: {os.path.abspath(args.output_dir)}")

    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
