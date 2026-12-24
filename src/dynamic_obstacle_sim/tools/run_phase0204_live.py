#!/usr/bin/env python3
"""Run one Gazebo shadow session and retain only a bounded report and log tail."""
import argparse
import collections
import os
import shutil
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path, help='new result directory')
    parser.add_argument('--python', required=True, help='Python executable with ROS and planner dependencies')
    parser.add_argument('--seconds', type=int, default=45)
    parser.add_argument('--goal-x', type=float, default=2.0)
    parser.add_argument('--goal-y', type=float, default=0.0)
    parser.add_argument('--hover-z', type=float, default=1.2)
    args = parser.parse_args()
    if not 10 <= args.seconds <= 600:
        parser.error('--seconds must be between 10 and 600')
    if not os.environ.get('DISPLAY'):
        parser.error('DISPLAY is required for the Gazebo depth camera; attach an accessible X display')
    try:
        display_ok = subprocess.run(['xdpyinfo'], stdout=subprocess.DEVNULL,
                                    stderr=subprocess.DEVNULL, timeout=5).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        display_ok = False
    if not display_ok:
        parser.error('DISPLAY is not accessible; check DISPLAY and XAUTHORITY')
    if args.output.exists():
        parser.error('output directory already exists')
    try:
        active = subprocess.run(['rosnode', 'list'], stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL, timeout=4).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        active = False
    if active:
        parser.error('a ROS master is already active; this launch requires an isolated session')
    output = args.output.resolve()
    output.mkdir(parents=True)
    log_dir = tempfile.mkdtemp(prefix='phase0204_ros_', dir='/dev/shm' if Path('/dev/shm').is_dir() else None)
    env = os.environ.copy()
    env['ROS_LOG_DIR'] = log_dir
    env['PYTHONDONTWRITEBYTECODE'] = '1'
    for name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
        env[name] = '1'
    command = ['roslaunch', 'dynamic_obstacle_sim', 'perception_phase0204_live.launch',
               'python_exec:=' + args.python, 'gui:=false', 'performance_trace:=true']
    launch = None
    chunks = collections.deque()
    length = [0]

    def read_log(stream):
        for chunk in iter(lambda: stream.read(4096), b''):
            chunks.append(chunk)
            length[0] += len(chunk)
            while length[0] > 65536 and chunks:
                removed = chunks.popleft()
                length[0] -= len(removed)

    try:
        launch = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  env=env, start_new_session=True)
        reader = threading.Thread(target=read_log, args=(launch.stdout,), daemon=True)
        reader.start()
        ready = False
        for _ in range(60):
            if launch.poll() is not None:
                break
            try:
                ready = subprocess.run(['rosnode', 'list'], stdout=subprocess.DEVNULL,
                                       stderr=subprocess.DEVNULL, env=env, timeout=3).returncode == 0
            except (OSError, subprocess.TimeoutExpired):
                pass
            if ready:
                break
            time.sleep(1)
        if not ready:
            raise RuntimeError('ROS master did not start')
        collector = Path(__file__).with_name('collect_phase0204_live.py')
        result = subprocess.run([args.python, str(collector), '--output', str(output / 'summary.json'),
                                 '--seconds', str(args.seconds), '--goal-x', str(args.goal_x),
                                 '--goal-y', str(args.goal_y), '--hover-z', str(args.hover_z)], env=env)
        return result.returncode
    except (OSError, RuntimeError) as error:
        print(error)
        return 3
    finally:
        if launch is not None and launch.poll() is None:
            try:
                os.killpg(launch.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                launch.wait(timeout=20)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(launch.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                launch.wait(timeout=10)
        if launch is not None:
            reader.join(timeout=5)
        (output / 'launch_tail.log').write_bytes(b''.join(chunks)[-65536:])
        shutil.rmtree(log_dir, ignore_errors=True)


if __name__ == '__main__':
    raise SystemExit(main())
