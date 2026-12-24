#!/usr/bin/python3
"""Ubuntu Stage G supervisor. Only the main agent may request a live SITL run."""
import argparse
import datetime as dt
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess as sp
import sys
import time
import traceback
import uuid

from sitl_report import sections, exception

ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / 'artifacts/sitl'
MIN_FREE_DISK_BYTES = 5 * 1024 ** 3  # 5 GiB safety floor before recording SITL bags
LOCK = Path.home() / '.ego-planner-sitl.lock'  # shared by checkouts
TOOLS = ROOT / 'src/dynamic_obstacle_sim/tools'
HISTORY = ROOT / 'artifacts/v7_stage_G_20261212'
PX4 = Path.home() / 'PX4_Firmware'
PROCS = {'rosmaster', 'roscore', 'roslaunch', 'gzserver', 'gzclient', 'gazebo',
         'px4', 'mavros_node', 'rosbag', 'record', 'QGroundControl'}
PORTS = {11311, 11345, 4560, 24540, 34580, 14540, 14550, 18570, 14280, 13030}


def stamp():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def save(path, data):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')
    tmp.replace(path)


def read(path):
    return json.loads(path.read_text())


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def inspect_host():
    # Never contact or take ownership of an existing ROS master.
    issues = []
    if Path('/proc/1/comm').read_text().strip() != 'systemd':
        issues.append('host process namespace unavailable')
    for path in Path('/proc').glob('[0-9]*/comm'):
        try:
            name = path.read_text().strip()
            if name in PROCS:
                issues.append(f'{name} pid={path.parent.name}')
        except ProcessLookupError:
            continue
        except FileNotFoundError:
            continue
    for proto in ('tcp', 'tcp6', 'udp', 'udp6'):
        for row in Path('/proc/net', proto).read_text().splitlines()[1:]:
            fields = row.split()
            port = int(fields[1].split(':')[1], 16)
            if port in PORTS and (proto.startswith('udp') or fields[3] == '0A'):
                issues.append(f'{proto}:{port}')
    for key, port in [('ROS_MASTER_URI', 11311), ('GAZEBO_MASTER_URI', 11345)]:
        uri = os.getenv(key, '').rstrip('/')
        if uri and uri not in {f'http://{host}:{port}' for host in ('localhost', '127.0.0.1')}:
            issues.append(f'nonstandard {key}')
    disk_target = RUNS if RUNS.exists() else (ROOT / 'artifacts' if (ROOT / 'artifacts').exists() else ROOT)
    free_bytes = shutil.disk_usage(disk_target).free
    if free_bytes < MIN_FREE_DISK_BYTES:
        free_gb = free_bytes / (1024 ** 3)
        req_gb = MIN_FREE_DISK_BYTES / (1024 ** 3)
        issues.append(f'insufficient disk space: {free_gb:.2f} GiB free < {req_gb:.1f} GiB required ({disk_target})')
    return issues


def sandbox(folder):
    # Only the output directory is writable on the project filesystem.
    cmd = ['/usr/bin/bwrap', '--die-with-parent', '--unshare-net', '--unshare-pid',
           '--ro-bind', '/', '/', '--proc', '/proc', '--dev', '/dev', '--tmpfs', '/tmp',
           '--ro-bind', '/tmp/.X11-unix', '/tmp/.X11-unix', '--bind', folder, folder,
           '--bind', folder / 'gazebo', Path.home() / '.gazebo',
           '--ro-bind', Path.home() / '.gazebo/models', Path.home() / '.gazebo/models']
    for device in ['dri', 'nvidia0', 'nvidiactl', 'nvidia-modeset', 'nvidia-uvm']:
        cmd += ['--dev-bind-try', '/dev/' + device, '/dev/' + device]
    return list(map(str, cmd + ['--chdir', ROOT, '--', '/bin/bash', '-ec',
        'source src/dynamic_obstacle_sim/tools/stage_G_env.bash; '
        'exec /usr/bin/python3 -B -u tools/sitl_stage_g.py "$1"', 'stage-g', folder]))


def environment(folder):
    return dict(HOME=str(Path.home()), USER=os.environ['USER'], LANG='C.UTF-8',
                PATH='/usr/local/bin:/usr/bin:/bin:/usr/sbin', PYTHONDONTWRITEBYTECODE='1',
                PYTHONUNBUFFERED='1', GIT_OPTIONAL_LOCKS='0',
                GAZEBO_RESOURCE_PATH='/usr/share/gazebo-11',
                GAZEBO_PLUGIN_PATH=str(Path.home() / 'realsense_ws/devel/lib'),
                ROS_MASTER_URI='http://127.0.0.1:11311', ROS_IP='127.0.0.1',
                GAZEBO_MASTER_URI='http://127.0.0.1:11345', GAZEBO_IP='127.0.0.1',
                ROS_HOME=str(folder / 'ros'), ROS_LOG_DIR=str(folder / 'ros_logs'),
                XDG_CACHE_HOME=str(folder / 'cache'), SITL_RUN_ID=folder.name)


def cleanup_evidence(folder, report, child):
    data = dict(status='NOT_RUN', residuals=[], blockers=[], errors=[])
    if child is None:
        return data
    try:
        marker = ('SITL_RUN_ID='+folder.name).encode()
        for p in Path('/proc').glob('[0-9]*'):
            try:
                if p.stat().st_uid==os.getuid() and marker in (p/'environ').read_bytes().split(b'\0'):
                    data['residuals'].append(p.name)
            except (ProcessLookupError, FileNotFoundError):
                continue
            except PermissionError:
                # A different sandbox may hide its own /proc entries.
                if (p/'comm').read_text().strip() in PROCS:
                    raise
        if not report['dry_run']:
            data['blockers']=inspect_host()
        data['status']='PASS' if child.poll() is not None and not data['residuals'] and not data['blockers'] else 'FAIL'
    except Exception as exc:
        data.update(status='NOT_VERIFIED',errors=[exception('host cleanup check',exc)])
    return data


def finish_report(folder, report, code, cleanup):
    result=report.setdefault('result',{})
    errors=result.setdefault('errors',[])
    report['exit_code']=code
    try:
        ok=sections(folder,report,result,cleanup)
    except Exception as exc:
        errors.append(exception('sections',exc))
        ok=False
        report.setdefault('sections',{})
        for key in ('infrastructure','flight','archive','cleanup','gazebo_exit','ssh_recovery'):
            if key in report['sections']:
                continue
            status='NOT_RUN' if key=='ssh_recovery' else 'NOT_VERIFIED'
            report[key+'_status']=status
            report['sections'][key]=dict(status=status,reason='Assessment failed',missing=['assessment'],
                                        paths=['supervisor.log'],evidence={},errors=errors)
    if not ok and code==0:
        code=1
        report.update(state='FAILED',exit_code=code)
    report['acceptance'] = ('NOT_RUN' if report.get('dry_run') or code==75 else
                            'PASS' if not code else
                            'FAIL' if (folder/'mission_started').exists() else 'BLOCKED')
    report['files']=[str(p.relative_to(folder)) for p in sorted(folder.rglob('*')) if p.is_file()]
    save(folder/'report.json',report)
    return code


def supervise(folder, report):
    started = time.monotonic()
    stop = []
    def cancel(sig, frame):
        stop.append(sig)

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, cancel)
    code = 1
    child = None
    errors=[]
    try:
        deadline = started + report['timeout_s']
        report.update(pid=os.getpid(), started=stamp(), state='RUNNING', deadline_monotonic=deadline)
        save(folder / 'report.json', report)
        report['host_blockers'] = inspect_host()
        save(folder / 'report.json', report)
        if report['host_blockers'] and not report['dry_run']:
            report.update(state='BLOCKED', reason='host busy or not visible')
            code = 75
        else:
            for name in ('gazebo', 'ros', 'ros_logs'):
                (folder / name).mkdir()
            cmd = sandbox(folder)
            save(folder / 'sandbox.json', cmd)
            env = environment(folder)
            if report.get('desktop'):
                env.update(EGO_SITL_DESKTOP='true', QT_X11_NO_MITSHM='1')
            child = sp.Popen(cmd, env=env, start_new_session=True)
            cutoff = deadline-(min(.6,report['timeout_s']/5) if report['dry_run'] else 2)
            while child.poll() is None:
                if stop or time.monotonic() >= cutoff:
                    code = 130 if stop else 124
                    report['state'] = 'CANCELLED' if stop else 'TIMEOUT'
                    save(folder / 'report.json', report)
                    (folder / 'cancel').touch()
                    try:
                        child.wait(timeout=max(0,min(105,deadline-time.monotonic()-.1)))
                    except sp.TimeoutExpired:
                        child.kill()  # own bwrap only; PID namespace dies with it
                        child.wait(timeout=2)
                        report['forced'] = True
                    break
                time.sleep(.1)
            else:
                code = 0 if child.returncode == 0 else 1
                report['state'] = 'COMPLETED' if code == 0 else 'FAILED'
                if stop or time.monotonic() >= deadline:
                    report['state'], code = ('CANCELLED', 130) if stop else ('TIMEOUT', 124)
            report['worker_exit'] = child.returncode
            if (folder / 'result.json').exists():
                obj = read(folder/'result.json')
                json.dumps(obj,allow_nan=False)
                if not isinstance(obj,dict) or not isinstance(obj.get('errors',[]),list):
                    raise ValueError('invalid worker result')
                report['result']=obj
                if obj.get('timeout') and code!=130:
                    code=124
                    report['state']='TIMEOUT'
            if code == 0 and report.get('result', {}).get('status') != 'PASS':
                report['state'], code = 'FAILED', 1
    except Exception as exc:
        traceback.print_exc()
        errors.append(exception('supervisor',exc))
        if code not in (124,130):
            report.update(state='FAILED',reason=str(exc))
            code=1
    finally:
        if child and child.poll() is None:
            child.kill()
            child.wait(timeout=2)
    result=report.setdefault('result',{})
    result.setdefault('errors',[]).extend(errors)
    cleanup=cleanup_evidence(folder,report,child)
    report.update(ended=stamp(), elapsed_s=round(time.monotonic()-started,3))
    return finish_report(folder,report,code,cleanup)


def query(name, wait):
    if not re.fullmatch(r'[0-9]{8}T[0-9]{6}Z-[0-9a-f]{12}', name):
        raise ValueError('invalid run_id')
    folder = RUNS / name
    while True:
        report = read(folder / 'report.json')
        if 'exit_code' in report:
            break
        with LOCK.open('r') as lock:
            owner = lock.read().strip()
            try:
                fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
                owner = None
            except BlockingIOError:
                pass
        if owner != name:
            report = read(folder / 'report.json')
            if 'exit_code' not in report:
                report.update(state='INTERRUPTED', acceptance='BLOCKED', exit_code=1)
                sections(folder,report,report.setdefault('result',{}),dict(status='NOT_VERIFIED'))
            break
        if not wait:
            break
        time.sleep(.5)
    print(json.dumps(report))
    return report.get('exit_code', 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest='action', required=True)
    modes.add_parser('check')
    for mode in ('status', 'recover'):
        modes.add_parser(mode).add_argument('run_id', nargs='?')
    run = modes.add_parser('run')
    choice = run.add_mutually_exclusive_group(required=True)
    choice.add_argument('--dry-run', action='store_true')
    choice.add_argument('--main-agent-sitl', action='store_true')
    run.add_argument('--scenario', choices=['T1', 'T2', 'T3', 'T3-tracked', 'MVP03-C', 'MVP03-origB', 'MVP03-alignB', 'MVP03-dual', 'MVP03-dual-osc', 'MVP04-open-active', 'MVP04-open-active-high'], default='T1')
    run.add_argument('--desktop', action='store_true', help='Show Gazebo and RViz inside the MVP03/MVP04 sandbox')
    run.add_argument('--detach', action='store_true')
    run.add_argument('--timeout', type=int, default=420)
    run.add_argument('--dry-hold', type=int, default=0)
    args = parser.parse_args()
    if args.action == 'check':
        issues = inspect_host()
        print(json.dumps(dict(host=socket.gethostname(), blockers=issues)))
        return 75 if issues else 0
    if args.action != 'run':
        return query(args.run_id or LOCK.read_text().strip(), args.action == 'recover')
    if args.desktop and not args.scenario.startswith(('MVP03-', 'MVP04-')):
        parser.error('--desktop requires an MVP03 or MVP04 scenario')
    if args.timeout < 1 or args.dry_hold < 0 or (args.dry_hold and not args.dry_run):
        parser.error('invalid timeout or dry hold')
    os.umask(0o077)
    with LOCK.open('a+') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            lock.seek(0)
            print(json.dumps(dict(state='BUSY', owner=lock.read().strip())))
            return 75
        run_id = dt.datetime.utcnow().strftime('%Y%m%dT%H%M%SZ-') + uuid.uuid4().hex[:12]
        folder = RUNS / run_id
        folder.mkdir(parents=True)
        lock.truncate(0)
        lock.write(run_id + '\n')
        lock.flush()
        report = dict(run_id=run_id, state='STARTING', created=stamp(), command=sys.argv,
                      cwd=str(ROOT), host=socket.gethostname(), dry_run=args.dry_run,
                      timeout_s=args.timeout, scenario=args.scenario, desktop=args.desktop, dry_hold=args.dry_hold,
                      seed=42, mode='governed', xy_p=2.0, research='NOT_RUN',
                      duration_s={'T1':40,'T2':60,'T3':45,'T3-tracked':40,'MVP03-C':35,'MVP03-origB':35,'MVP03-alignB':35,'MVP03-dual':35,'MVP03-dual-osc':35,'MVP04-open-active':42,'MVP04-open-active-high':42}[args.scenario],
                      head=sp.check_output(['git','rev-parse','HEAD'], cwd=ROOT, text=True).strip())
        save(folder / 'report.json', report)
        if args.detach:
            # fork shares the locked open file description. Neither branch calls LOCK_UN.
            signal.signal(signal.SIGHUP, signal.SIG_IGN)
            if os.fork():
                print(json.dumps(dict(run_id=run_id, report=str(folder / 'report.json'))))
                return 0
            os.setsid()
        else:
            print(json.dumps(dict(run_id=run_id)), flush=True)
        with open(os.devnull) as null, (folder / 'supervisor.log').open('a') as log:
            os.dup2(null.fileno(), 0)
            os.dup2(log.fileno(), 1)
            os.dup2(log.fileno(), 2)
            return supervise(folder, report)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError) as error:
        print(json.dumps(dict(error=str(error))), file=sys.stderr)
        sys.exit(2)
