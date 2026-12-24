"""Direct parent of the real server in the existing gazebo_ros process group."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import traceback


def observe(argv, output, grace=12):
    # roslaunch signals the group. Catch (do not ignore) it here so exec
    # restores the normal child disposition and the parent survives to wait.
    received = []
    def record(sig, frame):
        received.append((sig, time.monotonic()))

    def publish(**fields):
        state.update(fields, signals=received)
        tmp = output.with_suffix('.tmp')
        tmp.write_text(json.dumps(state, indent=2))
        tmp.replace(output)

    state = dict(kind='UNKNOWN', argv=argv, returncode=None, started=time.monotonic())
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, record)
    try:
        proc = subprocess.Popen(argv)
        publish(pid=proc.pid)
        while proc.poll() is None:
            if received and time.monotonic()-received[0][1] >= grace:
                publish(kind='TIMEOUT')
                proc.terminate()
                try:
                    proc.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=1)
                break
            time.sleep(.05)
        rc = proc.returncode
        kind = 'SIGNAL' if rc < 0 else 'EXIT'
        publish(kind='TIMEOUT' if state['kind']=='TIMEOUT' else kind, returncode=rc,
                signal=signal.Signals(-rc).name if rc < 0 else None, ended=time.monotonic())
        return 124 if state['kind']=='TIMEOUT' else (128-rc if rc < 0 else rc)
    except Exception:
        publish(error=traceback.format_exc())
        return 1


if __name__ == '__main__':
    sys.exit(observe(['/usr/bin/gzserver','--seed','42',*sys.argv[1:]],
                     Path(os.environ['ROS_HOME']).parent/'gazebo_exit.json'))
