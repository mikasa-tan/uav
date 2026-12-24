"""Private Stage G adapter. Called only inside the supervisor's bubblewrap."""
import fcntl
import os
from pathlib import Path
import shutil
import shlex
import signal
import socket
import subprocess as sp
import sys
import time
import traceback
import xmlrpc.client

from sitl import ROOT, TOOLS, HISTORY, PX4, RUNS, LOCK, digest, read, save, stamp

from sitl_report import assess, exception, capture_hashes, config_files
from sitl_ulog import wait_closed

FCU = 'udp://:24540@localhost:34580'
PARAMS = {'/use_sim_time': True, '/mavros/fcu_url': FCU, '/mavros/gcs_url': ''}


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def verify_launch(folder, scenario='T1'):
    # Expand includes and parameters without starting roslaunch or contacting a master.
    import roslaunch
    cfg = roslaunch.config.ROSLaunchConfig()
    if scenario == 'MVP04-open-active-high':
        launch_file = TOOLS.parent/'launch/mvp04_high_speed_sitl.launch'
        argv = []
    elif scenario.startswith('MVP03-'):
        launch_file = TOOLS.parent/'launch/mvp03_dynamic_avoidance_sitl.launch'
        argv = ['mode:=governed', 'nominal_speed:=0.75', 'nominal_acc:=0.45', 'nominal_jerk:=0.45', 'tracking_scale_cap:=0.85']
    elif scenario.startswith('MVP04-'):
        launch_file = TOOLS.parent/'launch/mvp04_open_active_sitl.launch'
        argv = ['mode:=governed', 'nominal_speed:=0.75', 'nominal_acc:=0.45', 'nominal_jerk:=0.45', 'tracking_scale_cap:=0.85']
    else:
        launch_file = TOOLS.parent/'launch/stage_G_tracking_sitl.launch'
        argv = ['mode:=governed', 'nominal_speed:=.17', 'nominal_acc:=.17', 'nominal_jerk:=.17']
    roslaunch.xmlloader.XmlLoader().load(str(launch_file), cfg, verbose=False, argv=argv)
    nodes = {n.name: [n.package, n.type] for n in cfg.nodes}
    params = {key: cfg.params[key].value for key in PARAMS}
    save(folder/'launch_config.json', dict(nodes=nodes, endpoints=params))
    require(params == PARAMS and nodes.get('sitl') == ['px4', 'px4'] and
            nodes.get('gazebo') == ['gazebo_ros', 'gzserver'] and
            nodes.get('mavros') == ['mavros', 'mavros_node'], 'unexpected SITL launch')


def ready():
    """The only network interface in this PID namespace is loopback."""
    master = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
    try:
        for key, expected in PARAMS.items():
            status, _, value = master.getParam('/sitl_supervisor', key)
            if status != 1:
                return False
            require(value == expected, 'unsafe launch parameter ' + key)
        status, _, state = master.getSystemState('/sitl_supervisor')
        if status != 1 or not {'/gazebo/get_model_state','/mavros/param/get',
                               '/ego_offboard_bridge/takeoff'} <= set(dict(state[2])):
            return False
        names = set()
        for path in Path('/proc').glob('[0-9]*/comm'):
            name = path.read_text().strip()
            if name == 'gzserver':
                argv = (path.parent / 'cmdline').read_bytes().split(b'\0')
                if b'--seed' not in argv or argv[argv.index(b'--seed')+1] != b'42':
                    continue
            names.add(name)
        return {'px4', 'gzserver', 'mavros_node', 'rosmaster'} <= names
    except (OSError, xmlrpc.client.ProtocolError):
        return False


def stop(proc, grace):
    if proc is None:
        return
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=grace)
        except sp.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except sp.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2)
    return proc.returncode


def execute(folder, config, result):
    run, fp = folder / 'data', folder / 'data_fingerprint'
    scenario = config['scenario']
    python = os.environ['planenv_python']
    if scenario.startswith('MVP04-'):
        high = scenario == 'MVP04-open-active-high'
        launch_mode = 'mvp04_high' if high else 'mvp04'
        base_scen = 'T3'
        goal_x = '5.3' if high else '6.2'
        mission = [python, '-u', TOOLS/'stage_G_mission.py', fp, run, '--xy-p', '2.0',
                   '--duration', str(config['duration_s']), '--scenario', base_scen, '--goal-x', goal_x,
                   '--tracked-crossing', '--obstacle-x', '2.2', '--obstacle-delay', '0.5',
                   '--obstacle-duration', '40.0', '--open-active'] + (['--high-speed'] if high else [])
    elif scenario.startswith('MVP03-'):
        launch_mode = 'mvp03'
        base_scen = 'T1' if scenario == 'MVP03-C' else 'T3'
        goal_x = '5.3' if scenario == 'MVP03-dual-osc' else '4.5'
        mission = [python, '-u', TOOLS/'stage_G_mission.py', fp, run, '--xy-p', '2.0',
                   '--duration', str(config['duration_s']), '--scenario', base_scen, '--goal-x', goal_x]
        if scenario in ('MVP03-origB', 'MVP03-dual'):
            mission += ['--tracked-crossing', '--obstacle-x', '2.25', '--obstacle-start-y', '-2.0', '--obstacle-delay', '2.0', '--obstacle-duration', '10.0']
            if scenario == 'MVP03-dual':
                mission.append('--dual-crossing')
        elif scenario == 'MVP03-dual-osc':
            mission += ['--tracked-crossing', '--obstacle-x', '2.0', '--obstacle-delay', '0.5', '--obstacle-duration', '40.0', '--oscillating-crossing']
        elif scenario == 'MVP03-alignB':
            mission += ['--tracked-crossing', '--obstacle-x', '2.25', '--obstacle-start-y', '-2.0', '--obstacle-delay', '2.61', '--obstacle-duration', '10.0']
    else:
        launch_mode = 'governed'
        mission = [python, '-u', TOOLS/'stage_G_mission.py', fp, run, '--xy-p', '2.0',
                   '--duration', str(config['duration_s']), '--scenario', scenario.split('-')[0]]
        if scenario == 'T3-tracked':
            mission.append('--tracked-crossing')
    commands = {
        'launch': ['bash', TOOLS/'stage_G_launch.sh', fp, launch_mode],
        'contacts': ['gz', 'topic', '--echo', '/gazebo/proposal_a_room/physics/contacts',
                     '--duration', '180'],
        'mission': mission,
        'ulog': ['bash', TOOLS/'today_sitl_collect_ulog.sh', run, fp],
        'analysis': [python, TOOLS/'stage_G_analyze.py', run],
        'viz': [python, TOOLS/'viz_trace.py', folder],
        'truth': [python, TOOLS/'stage_G_truth.py', run],
    }
    save(folder/'commands.json', {k:list(map(str,v)) for k,v in commands.items()})
    # gazebo_ros' wrapper resolves the actual gzserver from PATH.
    shim = folder/'bin/gzserver'
    shim.parent.mkdir()
    monitor=shlex.quote(str(ROOT/'tools/sitl_gazebo.py'))
    shim.write_text(f'#!/bin/sh\nexec /usr/bin/python3 -B {monitor} "$@"\n')
    shim.chmod(0o700)
    if config.get('desktop'):
        real_gzclient = shutil.which('gzclient')
        if real_gzclient:
            gzc = folder/'bin/gzclient'
            gzc_prefix = 'nice -n 15 taskset -c 12-15' if scenario.startswith('MVP04-') else 'nice -n 10 taskset -c 8-15'
            gzc.write_text(f'#!/bin/sh\nexec {gzc_prefix} {shlex.quote(real_gzclient)} "$@"\n')
            gzc.chmod(0o700)
    os.environ['PATH'] = str(shim.parent) + ':' + os.environ['PATH']
    external = PX4/'launch/mavros_posix_sitl_D435i.launch'
    files = config_files(folder)
    require(FCU in external.read_text(), 'unexpected FCU configuration')
    verify_launch(folder, scenario)
    for pkg, expected in [('px4', PX4), ('dynamic_obstacle_sim', TOOLS.parent)]:
        found = sp.check_output(['rospack','find',pkg], text=True, timeout=10).strip()
        require(Path(found).resolve() == expected, f'wrong {pkg} package: {found}')
    for exe in ('roslaunch', 'rosbag', 'gz', 'gzip', 'grep', 'gzserver', python):
        require(shutil.which(exe), 'missing ' + exe)
    require(Path(os.environ['XAUTHORITY']).is_file() and Path('/tmp/.X11-unix/X1').exists(),
            'missing Stage G display')
    result['environment'] = {key:os.environ[key] for key in ('ROS_MASTER_URI','GAZEBO_MASTER_URI',
        'ROS_HOME','ROS_LOG_DIR','ROS_PACKAGE_PATH','GAZEBO_PLUGIN_PATH','planenv_python','DISPLAY')}
    if not config['dry_run']:
        eeprom = folder/'ros/eeprom/parameters_10016'
        eeprom.parent.mkdir()
        shutil.copyfile(Path.home()/'.ros/eeprom/parameters_10016', folder/'initial.params')
        shutil.copyfile(folder/'initial.params',eeprom)
        files += [folder/'initial.params', PX4/'build/px4_sitl_default/bin/px4']
    save(folder/'config_sha256.json', {str(path):digest(path) for path in files})
    result['config_sha256'] = digest(folder/'config_sha256.json')

    def check():
        require(not (folder/'cancel').exists(), 'cancelled by supervisor')
        require(time.monotonic() < config['deadline_monotonic'], 'deadline reached')

    check()
    if config['dry_run']:
        sp.run(['bash', TOOLS/'today_sitl_fingerprint.sh', fp], check=True, timeout=20)
        # Exercise child lifetime and cancellation without launching any ROS nodes.
        dummy = sp.Popen(['/bin/sleep', str(config['dry_hold'])], start_new_session=True)
        try:
            while dummy.poll() is None:
                check()
                time.sleep(.1)
            require(dummy.returncode == 0, 'dry child failed')
        finally:
            result['dry_child_exit'] = stop(dummy, 1)
        return

    codes = result['exits'] = {}
    errors = result.setdefault('errors', [])
    end = config['deadline_monotonic']
    # Reserve time inside the original wall budget, including forced teardown.
    def available(limit, reserve=5):
        remaining = min(limit, end-time.monotonic()-reserve)
        if remaining <= 0:
            raise TimeoutError('shutdown reserve reached')
        return remaining

    def attempt(name, action):
        try:
            codes[name] = action()
            if codes[name] not in ((0,-signal.SIGINT,130) if name=='contacts' else (0,)):
                log_path = run/(name+'.log') if name in ('analysis','truth','viz') else fp/'mission.log' if name=='mission' else folder/'supervisor.log'
                errors.append(dict(source=name,returncode=codes[name],log=str(log_path)))
        except Exception as exc:
            errors.append(exception(name, exc))
            traceback.print_exc()
            codes[name] = None
        try:
            save(folder/'result.json',result)
        except OSError as exc:
            errors.append(exception('checkpoint',exc))

    def analyze(key):
        with (run/(key+'.log')).open('w') as log:
            return sp.run(commands[key], stdout=log, stderr=sp.STDOUT,
                          timeout=available(60)).returncode

    launch = task = contacts = compressor = None
    try:
        check()
        available(1, 105)
        launch = sp.Popen(commands['launch'])
        (folder/'launch_started').touch()
        deadline = time.monotonic()+available(100, 105)
        socket.setdefaulttimeout(2)
        while not ready():
            check()
            require(launch.poll() is None and time.monotonic() < deadline, 'launch readiness failure')
            time.sleep(.5)
        with (fp/'gazebo_contacts_valid.log.gz').open('wb') as raw, (fp/'mission.log').open('w') as log:
            contacts = sp.Popen(commands['contacts'], stdout=sp.PIPE)
            compressor = sp.Popen(['gzip','-1'], stdin=contacts.stdout, stdout=raw)
            contacts.stdout.close()
            time.sleep(1)
            require(all(proc.poll() is None for proc in (launch, contacts, compressor)),
                    'launch or contact recorder exited before mission')
            check()
            available(1, 105+config['duration_s'])
            task = sp.Popen(mission, stdout=log, stderr=sp.STDOUT,
                            env=dict(os.environ,SITL_DEADLINE=str(end-50)))
            (folder/'mission_started').touch()
            while task.poll() is None:
                check()
                available(1, 105)
                require(launch.poll() is None, 'launch exited early')
                time.sleep(.2)
            require(launch.poll() is None, 'launch died during mission')
    except Exception as exc:
        errors.append(exception('run',exc))
        traceback.print_exc()
        if isinstance(exc,TimeoutError):
            result['timeout']=True
    finally:
        attempt('mission',lambda: stop(task,available(50)))
        attempt('contacts',lambda: stop(contacts,available(3)))
        def finish_gzip():
            if compressor:
                try:
                    return compressor.wait(timeout=available(4))
                except sp.TimeoutExpired:
                    stop(compressor,1)
                    raise
        attempt('gzip',finish_gzip)
        if task is not None:
            try:
                shutdown=read(fp/'shutdown.json')
                result['close_before_stop'] = (
                    shutdown.get('landed') is True and shutdown.get('disarmed') is True
                    and launch.poll() is None
                    and wait_closed(fp/'launch.log',time.monotonic()+available(12,30))
                    and launch.poll() is None)
                if not result['close_before_stop']:
                    raise RuntimeError('landing, disarm or logger close before launch stop unverified')
            except Exception as exc:
                errors.append(exception('shutdown',exc))
        result['launch_stop_requested']=time.monotonic()
        attempt('launch',lambda: stop(launch,available(24)))
        if (fp/'launch.log').exists():
            run.mkdir(exist_ok=True)
            attempt('ulog',lambda: sp.run(commands['ulog'],timeout=available(20)).returncode)
    if run.is_dir():
        try:
            result['capture_hashes'] = capture_hashes(folder)
        except Exception as exc:
            errors.append(exception('capture hashes',exc))
        for key in ('analysis','truth','viz'):
            attempt(key,lambda: analyze(key))
    result['checks'] = assess(run,fp,scenario)
    result['checks']['processes'] = (codes.get('contacts') in (0,-signal.SIGINT,130) and
        all(codes.get(k)==0 for k in ('mission','launch','gzip','ulog','analysis','truth','viz')))
    require(not errors and all(result['checks'].values()), 'engineering checks failed')


def main(folder):
    result = dict(status='FAIL', scope='Stage G short-run engineering checks', started=stamp())
    try:
        require(folder.parent == RUNS and os.environ['SITL_RUN_ID'] == folder.name and
                LOCK.read_text().strip() == folder.name, 'use locked supervisor')
        with LOCK.open('r') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                pass
            else:
                raise RuntimeError('supervisor lock missing')
        require(socket.if_nameindex() == [(1, 'lo')] and os.getpid() == 2, 'isolation missing')
        config = read(folder/'report.json')
        if config['dry_run']:
            result['scope'] = 'dry-run only'
        execute(folder, config, result)
        result['status'] = 'PASS'
    except Exception as exc:
        result['error'] = str(exc)
        result.setdefault('errors',[]).append(exception('worker',exc))
        traceback.print_exc()
    finally:
        result['ended'] = stamp()
        save(folder/'result.json', result)
    return 0 if result['status'] == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main(Path(sys.argv[1])))
