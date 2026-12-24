"""Terminal assessment assembled from independent, immutable run evidence."""
import gzip
import json
import math
from pathlib import Path
import re
import sys
import traceback

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/dynamic_obstacle_sim/tools'))
from sitl_ulog import complete, fingerprint, closure


ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT/'src/dynamic_obstacle_sim/tools'
HISTORY = ROOT/'artifacts/v7_stage_G_20261212'
PX4 = Path.home()/'PX4_Firmware'
PARAM_FILES = ['data/params_'+k+'.yaml' for k in
               ('dynamic_traj_server','ego_offboard_bridge','ego_shadow','mavros')]


HIGH = 'MVP04-open-active-high'
OPEN = ('MVP04-open-active', HIGH)
CROSSINGS = {HIGH: 0.5, 'MVP03-origB': 2.0, 'MVP03-alignB': 2.61, 'MVP03-dual': 2.0, 'MVP03-dual-osc': 0.5, 'MVP04-open-active': 0.5}


def base_scenario(scenario):
    if scenario in CROSSINGS:
        return 'T3'
    return 'T1' if scenario == 'MVP03-C' else scenario.split('-')[0]


def config_files(folder):
    external = PX4/'launch/mavros_posix_sitl_D435i.launch'
    files = [TOOLS/'viz_trace.py', ROOT/'tools/sitl_report.py', ROOT/'tools/sitl_gazebo.py', TOOLS/'sitl_shutdown.py',
             TOOLS/'sitl_ulog.py', ROOT/'tools/sitl_stage_g.py', ROOT/'tools/sitl.py', external, PX4/'launch/posix_sitl.launch',
             TOOLS.parent/'launch/stage_G_tracking_sitl.launch', TOOLS/'stage_G_truth.py',
             TOOLS/'stage_G_mission.py', TOOLS/'stage_G_launch.sh', TOOLS/'today_sitl_capture.sh',
             TOOLS/'stage_G_env.bash', TOOLS/'today_sitl_collect_ulog.sh', TOOLS/'stage_G_analyze.py', TOOLS/'stage_G_static.py',
             TOOLS.parent/'models/iris2_imu_bias_check/model.sdf', folder/'bin/gzserver', folder/'commands.json',folder/'launch_config.json']
    launch_mode = json.loads((folder/'commands.json').read_text())['launch'][-1] if (folder/'commands.json').exists() else None
    if launch_mode == 'mvp04_high':
        files.extend([TOOLS.parent/'launch/mvp04_high_speed_sitl.launch',
                      ROOT/'src/ego_px4_static_bridge/scripts/offboard_bridge.py'])
        files.extend(TOOLS.parent/'src/dynamic_obstacle_sim'/name for name in
                     ('candidate_fallback.py','tracking_reference.py','tracking_brake.py',
                      'brake_worker_proc.py','shadow_source.py'))
        launch_mode = 'mvp04'
    if launch_mode in ('mvp03', 'mvp04'):
        files.extend(TOOLS.parent/'src/dynamic_obstacle_sim'/name for name in
                     ('visual_tracking.py','prediction_geometry.py','prediction_ros.py','static_free_space.py'))
        files.extend([ROOT/'src/planner/plan_manage/src/traj_server.cpp', ROOT/'devel/lib/ego_planner/traj_server',
                      TOOLS.parent/('launch/mvp04_open_active_sitl.launch' if launch_mode == 'mvp04' else 'launch/mvp03_dynamic_avoidance_sitl.launch'),
                      TOOLS.parent/'src/dynamic_obstacle_sim/collision_monitor.py',
                      TOOLS.parent/'scripts/dynamic_candidate_refiner.py',
                      TOOLS.parent/'scripts/visual_depth_tracker.py',
                      TOOLS.parent/'src/dynamic_obstacle_sim/candidate_refiner.py'])
        if launch_mode == 'mvp04':
            files.append(ROOT/'src/proposal_a_gazebo_env/worlds/open_dynamic_world.world')
    return files


def validate_configuration(folder,report,commands,launch,config):
    required=config_files(folder)+[folder/'initial.params',PX4/'build/px4_sitl_default/bin/px4']
    if not all(str(path) in config for path in required):
        raise ValueError('incomplete configuration manifest')
    for key in ('launch','contacts','mission','ulog','analysis','truth'):
        if not isinstance(commands[key],list) or not commands[key] or not all(
                isinstance(v,str) and v for v in commands[key]):
            raise ValueError('invalid command '+key)
    mission=commands['mission']
    scenario = report['scenario']
    mvp = scenario in CROSSINGS or scenario == 'MVP03-C'
    expected_launch = 'mvp04' if scenario.startswith('MVP04-') else ('mvp03' if mvp else 'governed')
    if scenario == HIGH:
        expected_launch = 'mvp04_high'
    if mvp:
        tail = ['--goal-x', '6.2' if scenario == 'MVP04-open-active' else ('5.3' if scenario in ('MVP03-dual-osc', HIGH) else '4.5')]
        if scenario in OPEN:
            tail += ['--tracked-crossing', '--obstacle-x', '2.2',
                     '--obstacle-delay', '0.5', '--obstacle-duration', '40.0', '--open-active'] + (['--high-speed'] if scenario == HIGH else [])
        elif scenario == 'MVP03-dual-osc':
            tail += ['--tracked-crossing', '--obstacle-x', '2.0',
                     '--obstacle-delay', '0.5', '--obstacle-duration', '40.0', '--oscillating-crossing']
        elif scenario in CROSSINGS:
            tail += ['--tracked-crossing', '--obstacle-x', '2.25', '--obstacle-start-y', '-2.0',
                     '--obstacle-delay', str(CROSSINGS[scenario]), '--obstacle-duration', '10.0']
        if scenario == 'MVP03-dual':
            tail.append('--dual-crossing')
        if mission[mission.index('--goal-x'):] != tail:
            raise ValueError('unexpected MVP03 mission')
    if not (commands['launch'][-1]==expected_launch and report['seed']==42
            and mission[mission.index('--duration')+1]==str(report['duration_s'])
            and mission[mission.index('--scenario')+1]==base_scenario(scenario)
            and mission[mission.index('--xy-p')+1]=='2.0'
            and launch['endpoints']=={'/use_sim_time':True,'/mavros/gcs_url':'',
                                     '/mavros/fcu_url':'udp://:24540@localhost:34580'}
            and launch['nodes']['sitl']==['px4','px4']
            and launch['nodes']['gazebo']==['gazebo_ros','gzserver']
            and launch['nodes']['mavros']==['mavros','mavros_node']):
        raise ValueError('unexpected simulation configuration')


def capture_hashes(folder):
    with (folder/'data/scene.bag').open('rb') as bag:
        if bag.read(13)!=b'#ROSBAG V2.0\n' or not bag.read(1):
            raise ValueError('invalid bag header')
    contacts='data_fingerprint/gazebo_contacts_valid.log.gz'
    with gzip.open(folder/contacts) as stream:
        if not stream.read(1):
            raise ValueError('empty contact stream')
        while stream.read(1048576):
            pass
    return {name:dict(bytes=(folder/name).stat().st_size,sha256=fingerprint(folder/name))
            for name in ['data/scene.bag',contacts,'data/integrity.json',*PARAM_FILES]}


def exception(source, exc):
    return dict(source=str(source), type=type(exc).__name__, message=str(exc),
                traceback=''.join(traceback.format_exception(type(exc),exc,exc.__traceback__)))


def evidence(path, errors):
    try:
        obj = json.loads(path.read_text())
        json.dumps(obj,allow_nan=False)
        if not isinstance(obj,dict) or not obj:
            raise ValueError('expected nonempty JSON object')
        return obj
    except Exception as exc:
        errors.append(exception(path,exc))
        return {}


def assess(run, fp, scenario, errors=None):
    """Each predicate is isolated so a missing field cannot erase other checks."""
    if errors is None:
        errors = []
    analysis = evidence(run/'stage_G_analysis.json',errors)
    truth = evidence(run/'truth_geometry.json',errors)
    integrity = evidence(run/'integrity.json',errors)
    scene = evidence(fp/'scenario.json',errors)
    shutdown = evidence(fp/'shutdown.json',errors)
    rollback = evidence(fp/'parameter_rollback.json',errors)
    conditions = evidence(fp/'conditions.json',errors)
    try:
        mission = (fp/'mission.log').read_text(errors='replace')
    except Exception as exc:
        errors.append(exception(fp/'mission.log',exc))
        mission = ''
    contacts = truth.get('gazebo_contacts')
    activated = analysis.get('activated_candidate_ids')
    tests = {
        'scenario': lambda: (scene['name'] == base_scenario(scenario) and
                    (scene.get('fixture') == ('open_active_dual_crossing' if scenario in OPEN else ('oscillating_dual_crossing' if scenario == 'MVP03-dual-osc' else 'tracked_crossing')))
                    == (scenario == 'T3-tracked' or scenario in CROSSINGS)),
        'conditions': lambda: (conditions['mode'] == 'governed' and conditions['xy_p_test'] == 2.0),
        'capture': lambda: (re.findall(r'^CAPTURE_EXIT (\S+)', mission, re.M) == ['0'] and
                   integrity['passed'] is True),
        'activation': lambda: (bool(activated) and set(activated) <= set(integrity['permit_ids'])
                      and set(activated) <= set(integrity['activated_ids'])),
        'landed': lambda: (shutdown['explicit_post_capture_landing'] is True and shutdown['landed'] is True),
        'rollback': lambda: (rollback['restored'] is True and math.isclose(
            rollback['value'], conditions['xy_p_before'], abs_tol=1e-6)),
        'goal_stop': lambda: (analysis['goal'] == [6.2 if scenario == 'MVP04-open-active' else (5.3 if scenario in ('MVP03-dual-osc', HIGH) else (4.5 if scenario.startswith('MVP03-') else 2.)), 0., 1.2] and analysis['reached_and_stopped'] is True
                     and math.isfinite(analysis['longest_authorized_goal_stop_s']) and analysis['longest_authorized_goal_stop_s'] >= 2),
        'outputs': lambda: (type(analysis['tracking_output_count']) is int and type(analysis['exact_output_matches']) is int and analysis['tracking_output_count'] == analysis['exact_output_matches'] > 0),
        'permits': lambda: (analysis['unpermitted_position_command_count'] == 0 and
                   all(analysis[key] == [] for key in ('unpermitted_mavros_outputs',
                       'permit_gaps_before_land', 'revocations_after_first_command', 'bridge_stops'))),
        'uninterrupted': lambda: (analysis['auto_land_observed_s'] is None and analysis['first_break'] is None),
        'geometry': lambda: (truth['discrete_geometric_clear'] is True and
                    len(truth['obstacles']) == len(scene['obstacles']) == (2 if scenario in ('MVP03-dual', 'MVP03-dual-osc', *OPEN) else int(base_scenario(scenario) != 'T1'))),
        'axis_limits': lambda: (0 <= truth['maximum_axis_speed_mps'] <= 1 and
                       0 <= truth['maximum_axis_acceleration_from_velocity_mps2'] <= 1),
        'contacts': lambda: (contacts['covered_command_interval'] is True and
                    0 <= contacts['maximum_message_gap_s'] < .01 and contacts['iris_contact_count'] == 0),
        'ulog': lambda: complete(analysis['ulog_required_streams']),
        'tracking': lambda: analysis['actual_tracking_position_error_m']['n'] == analysis['tracking_output_count']
                    and math.isfinite(analysis['actual_tracking_position_error_m']['p95']),
    }
    if scenario == HIGH:
        tests['axis_limits'] = lambda: (
            0 <= truth['maximum_axis_speed_mps'] <= 1.5
            and len(truth['axis_acceleration_mps2']) == 3
            and all(0 <= x <= limit for x,limit in zip(truth['axis_acceleration_mps2'],(2.,2.,1.))))
        base_tracking = tests['tracking']
        tests['tracking'] = lambda: base_tracking() and 0 <= analysis['actual_tracking_position_error_m']['max'] <= .095
    if scenario == 'T2':
        audit = analysis.get('static_audit')
        if not isinstance(audit, dict):
            audit = {}
        if audit.get('error') or audit.get('errors') or audit.get('curve_errors'):
            errors.append(dict(source='stage_G_static', message=str(
                audit.get('error') or audit.get('errors') or audit.get('curve_errors')),
                traceback=audit.get('traceback')))

        def static_wall():
            obstacle, = scene['obstacles']
            actual, = truth['obstacles']
            return (obstacle == audit.get('obstacle') and obstacle['static'] is True
                    and actual['model'] == obstacle['model'] == 'stage_G_static_wall'
                    and obstacle['size'] == [.3,.6,2.] and truth['unexpected_models'] == []
                    and truth['sample_count'] == audit.get('sample_count') > 0)

        def permit_maps():
            ids = audit.get('permit_ids')
            return (bool(ids) and ids == sorted(integrity['permit_ids'])
                    and len(ids) >= audit.get('maps_checked', 0) > 0
                    and 0 <= audit.get('max_map_age_s', -1) <= 1.)

        tests['t2_wall'] = static_wall
        tests['t2_crossing'] = lambda: (
            static_wall() and audit.get('clear_crossing') is True
            and all(value > 0 for value in (truth['obstacles'][0]['minimum_clearance_m'],
                    truth['minimum_sample_clearance_m'], audit.get('minimum_clearance_m', -1)))
            and contacts['message_count'] > 0)
        tests['t2_permit_maps'] = permit_maps
        tests['t2_curves'] = lambda: (permit_maps() and audit.get('curve_errors') == []
            and len(audit['permit_ids']) == audit.get('curves_checked'))
        tests['t2_truth_window'] = lambda: (
            audit.get('sample_count', 0) > 0
            and all(k in audit for k in ('first_truth_s','begin_s','end_s','last_truth_s'))
            and audit['first_truth_s'] <= audit['begin_s'] < audit['end_s'] <= audit['last_truth_s'])
    if scenario in CROSSINGS:
        def crossing():
            config = evidence(fp/'generator_config.json', errors)
            if scenario in ('MVP03-dual-osc', *OPEN):
                obstacle, second = scene['obstacles']
                expected_c1 = [2.2, 0., 1.6] if scenario in OPEN else [2.0, 0., .8]
                expected_c2 = [4.6, 0., 1.6] if scenario in OPEN else [3.6, 0., .8]
                expected_sz = [.6, .6, 3.2] if scenario in OPEN else [.6, .6, 1.6]
                return (scene['generator_start_delay'] == config['start_delay'] == CROSSINGS[scenario]
                        and config['duration'] == 40. and config['loop'] is True
                        and [o['id'] for o in config['obstacles']] == [1, 2]
                        and all(spec['motion'] == 'sinusoidal' and spec['model_name'] == obj['model']
                                and (scenario != HIGH or (
                                    math.isclose(spec['period'], 2*math.pi*1.35/1.5)
                                    and math.isclose(sum(x*x for x in spec['amplitude']),1.35**2)
                                    and spec['phase']==(-1.2 if spec['id']==1 else 1.2)))
                                and spec['size'] == obj['size'] == expected_sz
                                and spec['start'] == obj['start_world'] and obj['static'] is False
                                for spec, obj in zip(config['obstacles'], scene['obstacles']))
                        and obstacle['center_map'] == expected_c1
                        and second['center_map'] == expected_c2)
            if scenario == 'MVP03-dual':
                obstacle, second = scene['obstacles']
                if not (second['static'] is False and second['size'] == [.6,.6,1.6]
                        and second['start_map'] == [3.5,3.,.8] and second['velocity_map'] == [0.,-.5,0.]
                        and [o['id'] for o in config['obstacles']] == [1,2]
                        and all(spec['model_name']==obj['model'] and spec['size']==obj['size']
                                and spec['start']==obj['start_world'] and spec['velocity']==obj['velocity_world']
                                for spec,obj in zip(config['obstacles'],scene['obstacles']))):
                    return False
            else:
                obstacle, = scene['obstacles']
            return (scene['generator_start_delay'] == config['start_delay'] == CROSSINGS[scenario]
                    and config['duration'] == 10. and obstacle['static'] is False
                    and obstacle['size'] == [.6, .6, 1.6] and obstacle['start_map'] == [2.25, -2., .8]
                    and obstacle['velocity_map'] == [0., .5, 0.])
        tests['crossing'] = crossing
    if scenario in OPEN:
        tests['horizontal_bypass'] = lambda: (
            0.80 <= truth['uav_z_min'] and truth['uav_z_max'] <= 1.75
            and truth['uav_abs_y_max'] >= 0.40
            and any(c.get('status') == 'DYNAMIC_CANDIDATE' and c.get('published')
                    for c in analysis.get('cycles', [])))
    if base_scenario(scenario) == 'T3':
        tests['generator'] = lambda: (evidence(fp/'generator_config.json',errors)['seed']==42 and
            evidence(fp/'generator_graph.json',errors)['forbidden_subscribers']=={})
    checks = {}
    for key,test in tests.items():
        try:
            checks[key] = test() is True
        except Exception as exc:
            errors.append(exception(key,exc))
            checks[key] = False
    return checks


def dual_metrics(analysis):
    peak=analysis['actual_tracking_position_error_m']['max']
    return dict(max_tracking_error_m=peak,limit_m=.095,
                tracking_limit_pass=type(peak) in (float,int) and math.isfinite(peak) and 0<=peak<=.095,
                attempt_metrics=analysis.get('attempt_metrics'),
                forward_progress=analysis.get('forward_progress'))


def sections(folder, report, result, cleanup):
    dry = report.get('dry_run',False)
    launched = (folder/'launch_started').exists() or (folder/'data_fingerprint/launch.log').exists()
    attempted = (folder/'mission_started').exists()
    run,fp = folder/'data',folder/'data_fingerprint'
    errors = result.setdefault('errors',[])
    exits = result.get('exits',{})
    details = report['sections'] = {}
    def section(name,status,reason,paths,values,missing=(),issues=()):
        report[name+'_status'] = status
        details[name] = dict(status=status,reason=reason,paths=paths,evidence=values,
                             missing=list(missing),errors=list(issues))
    section('ssh_recovery','NOT_RUN','No real SSH disconnect exercised',[],{})
    section('cleanup',cleanup['status'],'Host process, namespace and port check before unlock',
            ['report.json'],cleanup,issues=cleanup.get('errors',[]))
    flight = archive = gazebo = 'NOT_RUN'
    checks = result.setdefault('checks',{})
    def exited(key):
        return type(exits.get(key)) is int and exits[key]==0
    if attempted and not dry:
        start = len(errors)
        checks.update(assess(run,fp,report['scenario'],errors))
        flight_checks = {k:v for k,v in checks.items() if k not in ('ulog','processes')}
        missing = [e['source']+': '+e['message'] for e in errors[start:]]
        flight = 'PASS' if all(flight_checks.values()) and all(exited(k) for k in ('mission','analysis','truth')) else 'FAIL'
        if report['scenario']=='MVP03-dual-osc':
            try:
                report['dual_metrics']=dual_metrics(json.loads((run/'stage_G_analysis.json').read_text()))
                if not report['dual_metrics']['tracking_limit_pass']:
                    flight='FAIL'
                    missing.append('maximum actual tracking error exceeds 0.095 m or invalid')
            except (OSError,ValueError,KeyError,TypeError) as exc:
                errors.append(exception('dual tracking evidence',exc))
                flight='FAIL'
        section('flight',flight,'Stage G short flight, not full archive signoff',
                ['data/stage_G_analysis.json','data/truth_geometry.json','data/integrity.json',
                 'data_fingerprint/mission.log','data_fingerprint/shutdown.json',
                 'data_fingerprint/conditions.json','data_fingerprint/parameter_rollback.json',
                 'data_fingerprint/scenario.json'],flight_checks,missing,errors[start:])
    else:
        section('flight',flight,'Mission not started',[],{})
    if launched and not dry:
        start = len(errors)
        gz = evidence(folder/'gazebo_exit.json',errors)
        kind,rc = gz.get('kind'),gz.get('returncode')
        gazebo = 'NOT_VERIFIED'
        if kind=='TIMEOUT' or (type(rc) is int and rc!=0):
            gazebo = 'FAIL'
        elif kind=='EXIT' and type(rc) is int and rc==0 and type(gz.get('pid')) is int and gz['pid']>0 and (
                type(gz.get('ended')) in (float,int) and math.isfinite(gz['ended']) and
                type(result.get('launch_stop_requested')) in (int,float) and gz['ended']>=result['launch_stop_requested']
                and isinstance(gz.get('argv'),list)
                and gz.get('argv',[])[:3]==['/usr/bin/gzserver','--seed','42']):
            gazebo = 'PASS'
        try:
            if 'Segmentation fault' in (fp/'launch.log').read_text(errors='replace'):
                errors.append(dict(source='launch.log',message='Segmentation fault in launch group'))
                if gazebo=='PASS':
                    gazebo='NOT_VERIFIED'
        except OSError as exc:
            errors.append(exception(fp/'launch.log',exc))
        section('gazebo_exit',gazebo,'Direct gzserver wait status, independent of roslaunch',
                ['gazebo_exit.json','data_fingerprint/launch.log'],gz,
                ['actual exit'] if gazebo=='NOT_VERIFIED' else [],errors[start:])
    else:
        section('gazebo_exit',gazebo,'Gazebo not launched',[],{})
    if attempted and not dry:
        start = len(errors)
        proof=evidence(run/'ulog_archive.json',errors)
        shutdown=evidence(fp/'shutdown.json',errors)
        files=['data/scene.bag','data/px4.ulg','data/px4_sha256.txt','data/integrity.json',
               'data/stage_G_analysis.json','data/truth_geometry.json','config_sha256.json',
               'commands.json','launch_config.json','data_fingerprint/launch.log',
               'data_fingerprint/gazebo_contacts_valid.log.gz','data_fingerprint/source_sha256.txt',
               'data_fingerprint/executable_sha256.txt','data_fingerprint/px4_before.params',
               'data_fingerprint/parameter_rollback.json','data_fingerprint/scenario.json',
               'data_fingerprint/conditions.json','data_fingerprint/shutdown.json','data_fingerprint/mission.log',
               'data/ulog_archive.json']
        files.extend(PARAM_FILES)
        missing=[name for name in files if not (folder/name).is_file() or not (folder/name).stat().st_size]
        if not any(p.is_file() and p.stat().st_size for p in (folder/'ros_logs').rglob('*.log')):
            missing.append('ros_logs/*.log')
        if not checks.get('ulog'):
            missing.append('ulog_required_streams')
        if not proof.get('closed'):
            missing.append('confirmed ULog close')
        if not shutdown.get('disarmed'):
            missing.append('disarmed')
        if proof.get('traceback'):
            errors.append(dict(source='ulog_archive.json',traceback=proof['traceback']))
        try:
            if shutdown['errors'] or not (0 < shutdown['confirmed_monotonic'] <= result['launch_stop_requested']):
                raise ValueError('invalid disarm or shutdown evidence')
            children=shutdown['children']
            if children['capture']!=dict(stop_requested=False,returncode=0):
                raise ValueError('capture exit not verified')
            for name in (['tf','generator'] if base_scenario(report['scenario']) == 'T3' else ['tf']):
                child=children[name]
                if child['stop_requested'] is not True or child['returncode'] not in (0,-2,130):
                    raise ValueError('unexpected auxiliary exit: '+name)
            src=Path(proof['source'])
            opened,closed=closure(fp/'launch.log')
            config=evidence(folder/'config_sha256.json',errors)
            commands=evidence(folder/'commands.json',errors)
            launch=evidence(folder/'launch_config.json',errors)
            validate_configuration(folder,report,commands,launch,config)
            if capture_hashes(folder)!=result['capture_hashes']:
                raise ValueError('capture changed since analysis input snapshot')
            if proof['streams']!=evidence(run/'stage_G_analysis.json',errors)['ulog_required_streams']:
                raise ValueError('ULog stream counts disagree')
            valid=(bool(config) and fingerprint(folder/'config_sha256.json')==result['config_sha256']
                   and all(Path(path).is_file() and fingerprint(Path(path))==sha for path,sha in config.items())
                   and opened and src==folder/'ros/log'/opened and closed==proof['bytes']
                   and proof['archived'] is True and proof['closed'] is True and proof['parsed'] is True
                   and proof['corruption'] is False and proof['dropouts']==0 and complete(proof['streams'])
                   and proof['bytes']==proof['reported_bytes']==src.stat().st_size>0
                   and src.resolve().parent.parent==(folder/'ros/log').resolve()
                   and fingerprint(src)==fingerprint(run/'px4.ulg')==proof['sha256']
                   and proof['sha256']==(run/'px4_sha256.txt').read_text().split()[0]
                   and shutdown['landed'] is True and shutdown['disarmed'] is True
                   and result.get('close_before_stop') is True and checks['capture']
                   and not list(run.glob('*.active')) and not missing
                   and all(exited(k) for k in ('ulog','analysis','truth','gzip')))
        except Exception as exc:
            errors.append(exception('archive',exc))
            valid=False
        archive='PASS' if valid is True else 'FAIL'
        section('archive',archive,'Verified closure, required streams, hashes, bag and analyses',
                files,dict(ulog=proof,shutdown=shutdown,exits=exits),missing,errors[start:])
    else:
        section('archive',archive,'No capture requested',[],{})
    ok=report.get('exit_code')==0 and cleanup['status']=='PASS' and not errors
    if not dry:
        ok=ok and gazebo==archive=='PASS' and (report.get('scenario')!='MVP03-dual-osc' or flight=='PASS') and checks.get('processes') is True and (
            all(exited(k) for k in ('mission','launch','analysis','truth','gzip','ulog')) and
            type(exits.get('contacts')) is int and exits['contacts'] in (0,-2,130))
    status='PASS' if ok else 'BLOCKED' if report.get('state')=='BLOCKED' else 'FAIL'
    section('infrastructure',status,'Dry-run only' if dry else 'Supervisor, outputs and lifecycle',
            ['supervisor.log','result.json','report.json'],dict(exits=exits,worker_exit=report.get('worker_exit')),
            [key for key in ('launch','mission','contacts','gzip','ulog','analysis','truth')
             if not dry and key not in exits],errors)
    report['sections']=details
    return ok and (dry or flight=='PASS')
