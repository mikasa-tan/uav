"""No ROS or vehicle calls. Host tests exercise the actual CLI in dry mode only."""
import contextlib
import io
import json
from pathlib import Path
import subprocess as sp
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

import sitl
import sitl_report as stage
import sitl_ulog as ulog
from sitl_shutdown import confirm_ground
import os, signal, shutil
from types import SimpleNamespace


class Offline(unittest.TestCase):
    def test_busy_never_starts_worker(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(sitl, 'inspect_host', return_value=['tcp:11311']), \
                patch.object(sitl.sp, 'Popen') as launch:
            report = dict(dry_run=False, timeout_s=5)
            self.assertEqual(sitl.supervise(Path(tmp), report), 75)
            self.assertEqual(report['acceptance'], 'NOT_RUN')
            launch.assert_not_called()

    def test_stale_report_never_restarts(self):
        name = '20261215T000000Z-abcdef012345'
        with tempfile.TemporaryDirectory() as tmp, patch.object(sitl, 'RUNS', Path(tmp)), \
                patch.object(sitl, 'LOCK', Path(tmp)/'lock'), contextlib.redirect_stdout(io.StringIO()) as out:
            (sitl.RUNS/name).mkdir()
            sitl.LOCK.write_text(name)
            sitl.save(sitl.RUNS/name/'report.json', dict(state='RUNNING'))
            self.assertEqual(sitl.query(name, True), 1)
            self.assertEqual(json.loads(out.getvalue())['state'], 'INTERRUPTED')

    def test_existing_development_reports(self):
        for case, expected in [('T3_run04', True), ('T3_run03', False)]:
            run = sitl.HISTORY/case
            checks = stage.assess(run, sitl.HISTORY/(case+'_fingerprint'), case[:2])
            self.assertEqual(all(checks.values()), expected, checks)

    def test_t2_requires_wall_and_permit_map_replay(self):
        run = sitl.HISTORY/'T2_run04'
        fp = sitl.HISTORY/'T2_run04_fingerprint'
        checks = stage.assess(run, fp, 'T2')
        # Historical legacy checks must still pass, but no new audit was recorded.
        self.assertEqual({k for k,v in checks.items() if not v},
                         {'t2_wall', 't2_permit_maps', 't2_truth_window', 't2_curves', 't2_crossing'})
        truth = sitl.read(run/'truth_geometry.json')
        ids = sitl.read(run/'integrity.json')['permit_ids']
        audit = dict(clear_crossing=True, curve_errors=[], permit_ids=ids, curves_checked=len(ids), maps_checked=1, max_map_age_s=.2,
                     obstacle=sitl.read(fp/'scenario.json')['obstacles'][0],
                     sample_count=truth['sample_count'], minimum_clearance_m=.29,
                     first_truth_s=1., begin_s=2., end_s=3., last_truth_s=4.)
        def evaluate(**changes):
            def load(path, errors):
                obj = sitl.read(path)
                if path.name == 'stage_G_analysis.json':
                    obj['static_audit'] = dict(audit, **changes)
                return truth if path.name == 'truth_geometry.json' else obj
            with patch.object(stage, 'evidence', side_effect=load):
                return stage.assess(run, fp, 'T2')
        self.assertTrue(all(evaluate().values()))
        self.assertFalse(evaluate(permit_ids=ids[:-1])['t2_permit_maps'])
        self.assertFalse(evaluate(max_map_age_s=1.1)['t2_permit_maps'])
        self.assertFalse(evaluate(last_truth_s=2.995)['t2_truth_window'])
        self.assertFalse(evaluate(minimum_clearance_m=-.1)['t2_crossing'])
        self.assertFalse(evaluate(curve_errors=['occupied'])['t2_curves'])
        self.assertFalse(evaluate(curves_checked=len(ids)-1)['t2_curves'])
        self.assertEqual([k for k,v in evaluate(clear_crossing=False).items() if not v],
                         ['t2_crossing'])
        del audit['clear_crossing']
        self.assertFalse(evaluate()['t2_crossing'])
        audit['clear_crossing'] = True
        truth['obstacles'][0]['model'] = 'ghost'
        self.assertFalse(evaluate()['t2_wall'])
        truth['obstacles'][0]['model'] = 'stage_G_static_wall'
        truth['sample_count'] = 0
        self.assertFalse(evaluate(sample_count=0)['t2_wall'])

    def test_bad_capture_and_missing_activations(self):
        def load(path, errors):
            obj = sitl.read(path)
            if path.name == 'integrity.json':
                obj['passed'] = False
            if path.name == 'stage_G_analysis.json':
                obj['activated_candidate_ids'] = []
            return obj
        with patch.object(stage, 'evidence', side_effect=load):
            checks = stage.assess(sitl.HISTORY/'T3_run04', sitl.HISTORY/'T3_run04_fingerprint', 'T3')
            self.assertFalse(checks['capture'])
            self.assertFalse(checks['activation'])

    def test_ulog_private_home(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            log = root/'log/2026-12-15/01_02_03.ulg'
            log.parent.mkdir(parents=True)
            log.write_bytes(b'synthetic')
            (root/'launch.log').write_text('Opened full log file: ./log/2026-12-15/01_02_03.ulg\n')
            cmd = ['bash', sitl.TOOLS/'today_sitl_collect_ulog.sh', root, root]
            with patch.dict('os.environ', ROS_HOME=tmp):
                self.assertNotEqual(sp.run(cmd, capture_output=True).returncode, 0)
                with (root/'launch.log').open('a') as f:
                    f.write('closed logfile, bytes written: 9\n')
                self.assertNotEqual(sp.run(cmd,capture_output=True).returncode,0)
                self.assertFalse((root/'px4.ulg').exists())
                shutil.copyfile(sitl.HISTORY/'T3_run04/px4.ulg',log)
                (root/'launch.log').write_text((sitl.HISTORY/'T3_run04_fingerprint/launch.log').read_text(
                    errors='replace').replace('03_17_55.ulg','01_02_03.ulg'))
                sp.run(cmd, check=True, capture_output=True)
                self.assertEqual((root/'px4.ulg').read_bytes(), log.read_bytes())
                with (root/'launch.log').open('a') as f:
                    f.write('Opened full log file: ./log/2026-12-15/01_02_03.ulg\n')
                self.assertNotEqual(sp.run(cmd, capture_output=True).returncode, 0)


class FailurePaths(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.work=Path(tmp.name)

    def test_ground_needs_connected_disarmed_and_recheck(self):
        states=iter([(True,True),(False,False),(True,False),(True,False)])
        ground=iter([True,True,True,False,True,True])
        evidence={}
        def state(until):
            connected,armed=next(states)
            return SimpleNamespace(armed=armed,connected=connected)
        confirm_ground(lambda _:next(ground),state,time.monotonic()+1,evidence)
        self.assertTrue(evidence['disarmed'])
        self.assertEqual(list(states),[])
        with self.assertRaises(TimeoutError):
            confirm_ground(lambda _:True,lambda _:SimpleNamespace(armed=True,connected=True),
                           time.monotonic()+.01,{})

    def test_mission_keeps_shutdown_budget(self):
        from unittest.mock import MagicMock
        import importlib
        modules={k:MagicMock() for k in ('rospy','nav_msgs.msg','geometry_msgs.msg','std_srvs.srv',
                                         'mavros_msgs.srv','mavros_msgs.msg','gazebo_msgs.srv')}
        ros=modules['rospy']
        odom=ros.wait_for_message.return_value
        odom.pose.pose.position.z=1.2
        odom.twist.twist.linear=SimpleNamespace(x=0,y=0,z=0)
        ros.get_param.return_value=True
        ros.ServiceProxy.return_value.return_value.value.real=2.
        ros.Time.now.return_value.to_sec.return_value=15
        fp=self.work
        (fp/'geometry_check.json').write_text('{"passed":true}')
        (fp/'frame_alignment.yaml').write_text('header\n'+json.dumps(dict(transform=dict(
            translation=dict.fromkeys('xyz',0),rotation=dict.fromkeys('xyzw',0)))))
        with patch.dict(sys.modules,modules),patch.dict(os.environ,SITL_DEADLINE='420'), \
                patch.object(sys,'argv',['mission',str(fp),str(fp),'--duration','40']):
            mission=importlib.import_module('stage_G_mission')
            clock=MagicMock()
            clock.monotonic.side_effect=iter([0,1,2,3,6,7,60])
            with patch.object(mission,'time',clock),patch.object(mission,'signal'), \
                    patch.object(mission,'subprocess') as sub,patch.object(mission,'finish') as finish:
                sub.Popen.return_value.stdout=iter(['READY_FOR_GOAL:'])
                sub.Popen.return_value.wait.return_value=0
                finish.return_value=dict(disarmed=True,errors=[])
                sub.Popen.return_value.wait.side_effect=lambda: (setattr(clock.monotonic,'side_effect',lambda:60) or 0)
                mission.main()
                self.assertEqual(finish.call_args.args[-1],420)

    def test_auxiliary_exits(self):
        import sitl_shutdown
        from unittest.mock import Mock
        for early,rc in [(True,1),(False,-11),(False,0)]:
            child=Mock(returncode=rc)
            child.poll.return_value=rc if early else None
            child.wait.return_value=rc
            outcome=sitl_shutdown.finish(self.work,[None,None,child],lambda:True,lambda:True,
                lambda _:True,lambda _:SimpleNamespace(connected=True,armed=False),
                lambda:dict(restored=True),time.monotonic()+1)
            self.assertEqual(outcome['children']['tf']['returncode'],rc)
            self.assertEqual(bool(outcome['errors']),rc!=0)

    def test_ulg_negative(self):
        home=self.work
        src=home/'log/2026-12-15/00_00_00.ulg'
        src.parent.mkdir(parents=True)
        log=home/'launch.log'
        log.write_text('Opened full log file: ./log/2026-12-15/00_00_00.ulg\n')
        self.assertFalse(ulog.wait_closed(log,time.monotonic()+.01))
        self.assertFalse(ulog.collect(home,home,home)['exists'])
        src.write_bytes(b'test')
        fake=SimpleNamespace(data_list=[],initial_parameters={'SDLOG_MISSION':0},file_corruption=False,dropouts=[])
        with patch.dict(sys.modules,pyulog=SimpleNamespace(ULog=lambda _:fake)):
            log.write_text(log.read_text()+'closed logfile, bytes written: 4\n')
            a=ulog.collect(home,home,home)
            self.assertTrue(a['closed'] and a['parsed'])
            self.assertFalse(a['archived'] or a['streams_ok'])
            fake.data_list=[SimpleNamespace(name=k,multi_id=0,data={'timestamp':[1]}) for k in ulog.STREAMS]
            with patch.object(ulog.os,'link',side_effect=PermissionError('archive')):
                self.assertIn('PermissionError',ulog.collect(home,home,home)['traceback'])
            original=shutil.copyfileobj
            def mutate(raw,out):
                original(raw,out)
                src.write_bytes(b'writing')
            (home/'px4.ulg.part').unlink()
            with patch.object(shutil,'copyfileobj',mutate):
                self.assertIn('changed during verification',ulog.collect(home,home,home)['traceback'])
            self.assertFalse(ulog.collect(home,home,home)['closed'])
            self.assertFalse((home/'px4.ulg').exists())

    def test_server_exit(self):
        for body,kind,rc in [('pass','EXIT',0),('sys.exit(17)','EXIT',17),
                              ('os.kill(os.getpid(),11)','SIGNAL',-11)]:
            outcome=self.work/'status.json'
            script='import os,sys,resource;resource.setrlimit(resource.RLIMIT_CORE,(0,0));'+body
            # Simulate an outer launcher which returns zero even when its child crashes.
            code="from sitl_gazebo import observe;from pathlib import Path;observe("+repr([sys.executable,'-c',script])+",Path("+repr(str(outcome))+"))"
            sp.run([sys.executable,'-B','-c',code],cwd=sitl.ROOT/'tools',check=True,timeout=5)
            self.assertEqual((sitl.read(outcome)['kind'],sitl.read(outcome)['returncode']),(kind,rc))

    def test_group_interrupt(self):
        for crash in [True,False]:
            output=self.work/('exit'+str(crash)+'.json')
            flag=self.work/str(crash)
            # Linux pipes core dumps to Apport even with RLIMIT_CORE=0. Keep
            # this synthetic signal test independent of crash reporter latency.
            body="""import signal,os,time,resource,ctypes
resource.setrlimit(resource.RLIMIT_CORE,(0,0))
if ctypes.CDLL(None).prctl(4,0,0,0,0) != 0: raise RuntimeError('PR_SET_DUMPABLE')
signal.signal(signal.SIGINT,lambda *a:os.kill(os.getpid(),11) if %r else None)
open(%r,'w').close()
time.sleep(3)"""%(crash,str(flag))
            code="from sitl_gazebo import observe;from pathlib import Path;observe("+repr([sys.executable,'-c',body])+",Path("+repr(str(output)) +"),.2)"
            proc=sp.Popen([sys.executable,'-B','-c',code],cwd=sitl.ROOT/'tools',start_new_session=True)
            until=time.monotonic()+2
            while not flag.exists() and time.monotonic()<until:time.sleep(.01)
            self.assertTrue(flag.exists())
            os.killpg(proc.pid,signal.SIGINT)  # only this isolated synthetic process group
            proc.wait(timeout=4)
            record=sitl.read(output)
            self.assertEqual(record['kind'],'SIGNAL' if crash else 'TIMEOUT')
            if crash:self.assertEqual(record['signal'],'SIGSEGV')

    def test_partial_report(self):
        root=self.work
        run=root/'data'
        run.mkdir()
        (root/'mission_started').touch()
        (root/'launch_started').touch()
        for bad in ['', 'null','{}','[]','{bad']:
            (run/'stage_G_analysis.json').write_text(bad)
            report=dict(dry_run=False,scenario='T1',state='FAILED',result={'exits':{'analysis':5,'truth':0}})
            result=sitl.finish_report(root,report,1,{'status':'PASS'})
            self.assertEqual(result,1)
            parsed=sitl.read(root/'report.json')
            self.assertEqual(len(parsed['sections']),6)
            self.assertEqual(parsed['gazebo_exit_status'],'NOT_VERIFIED')
            self.assertEqual(parsed['archive_status'],'FAIL')
            self.assertEqual(parsed['cleanup_status'],'PASS')
            self.assertTrue(parsed['result']['errors'][0]['traceback'])

    def test_original_t1(self):
        root=sitl.RUNS/'20261215T083314Z-6be9cd3b3888'
        before=sitl.digest(root/'report.json')
        report=sitl.read(root/'report.json')
        stage.sections(root,report,report['result'],{'status':'PASS'})
        self.assertEqual(report['archive_status'],'FAIL')
        self.assertEqual(report['flight_status'],'PASS')
        self.assertFalse(report['result']['checks']['ulog'])
        self.assertIn('ulog_required_streams',report['sections']['archive']['missing'])
        self.assertEqual(sitl.digest(root/'report.json'),before)


    def test_complete_and_degraded_reports(self):
        source=sitl.HISTORY
        d=self.work
        fp=d/'data_fingerprint'
        run=d/'data'
        fp.mkdir()
        run.mkdir()
        for folder,src,names in [(fp,source/'T3_run04_fingerprint',(
                'launch.log','shutdown.json','conditions.json','scenario.json','parameter_rollback.json',
                'mission.log','generator_config.json','generator_graph.json','px4_before.params','source_sha256.txt',
                'executable_sha256.txt','gazebo_contacts_valid.log.gz')),
                (run,source/'T3_run04',('stage_G_analysis.json','truth_geometry.json','integrity.json','scene.bag'))]:
            for name in names:
                shutil.copyfile(src/name,folder/name)
        raw=d/'ros/log/2026-12-15/03_17_55.ulg'
        raw.parent.mkdir(parents=True)
        shutil.copyfile(source/'T3_run04/px4.ulg',raw)
        with patch.dict(os.environ,ROS_HOME=str(d/'ros')):
            sp.run(['bash',sitl.TOOLS/'today_sitl_collect_ulog.sh',run,fp],check=True,capture_output=True)
        hist=sitl.RUNS/'20261215T083314Z-6be9cd3b3888'
        for name in ['launch_started','mission_started']:
            (d/name).touch()
        for name in stage.PARAM_FILES:
            shutil.copyfile(source/'T3_run04'/Path(name).name,d/name)
        (d/'ros_logs').mkdir()
        shutil.copyfile(next((hist/'ros_logs').glob('stage_G_mission*.log')),d/'ros_logs/mission.log')
        shutil.copyfile(hist/'launch_config.json',d/'launch_config.json')
        commands=json.loads((hist/'commands.json').read_text().replace(str(hist),str(d)))
        commands['mission'][-3:]=['45','--scenario','T3']
        sitl.save(d/'commands.json',commands)
        sitl.save(fp/'shutdown.json',dict(sitl.read(fp/'shutdown.json'),disarmed=True,
            confirmed_monotonic=40,errors=[],children=dict(capture=dict(stop_requested=False,returncode=0),
            tf=dict(stop_requested=True,returncode=0),generator=dict(stop_requested=True,returncode=0))))
        (d/'bin').mkdir()
        shutil.copyfile(hist/'bin/gzserver',d/'bin/gzserver')
        shutil.copyfile(fp/'px4_before.params',d/'initial.params')
        manifest=stage.config_files(d)+[d/'initial.params',stage.PX4/'build/px4_sitl_default/bin/px4']
        sitl.save(d/'config_sha256.json',{str(path):sitl.digest(path) for path in manifest})
        hashes=stage.capture_hashes(d)
        sitl.save(d/'gazebo_exit.json',dict(kind='EXIT',returncode=0,pid=13,ended=42,argv=['/usr/bin/gzserver','--seed','42']))
        def assess(**changes):
            exits=dict.fromkeys(['mission','launch','analysis','truth','gzip','ulog','contacts'],0)
            exits.update(changes)
            result=dict(capture_hashes=hashes,exits=exits,launch_stop_requested=41,checks=dict(processes=True),
                        config_sha256=sitl.digest(d/'config_sha256.json'),close_before_stop=True)
            report=dict(result=result,seed=42,duration_s=45,scenario='T3',dry_run=False,state='COMPLETED')
            sitl.finish_report(d,report,0,{'status':'PASS'})
            self.assertEqual(len(report['sections']),6)
            return report
        # The historical log contains a crash despite valid PX4 closure.
        self.assertEqual(assess()['gazebo_exit_status'],'NOT_VERIFIED')
        # Synthetic clean launcher fixture, using only the two real logger lines.
        log=fp/'launch.log'
        log.write_text(''.join(line for line in log.read_text(errors='replace').splitlines(True)
                               if 'Opened full log file:' in line or 'closed logfile, bytes written:' in line))
        clean=assess()
        self.assertEqual(clean['acceptance'],'PASS',clean['sections']['archive']['errors'])
        for name in ['commands.json','launch_config.json','config_sha256.json']:
            path=d/name
            saved=path.read_bytes()
            path.write_text('{}')
            self.assertEqual(assess()['archive_status'],'FAIL')
            path.write_bytes(saved)
        for name in ['data/scene.bag','data_fingerprint/gazebo_contacts_valid.log.gz']:
            path=d/name
            saved=path.read_bytes()
            path.write_bytes(saved[:-1])
            self.assertEqual(assess()['archive_status'],'FAIL')
            path.write_bytes(saved)
        for value in ['{"ended":1e999}','{"kind":"EXIT","returncode":0,"pid":1,"ended":42,"argv":null}']:
            (d/'gazebo_exit.json').write_text(value)
            bad=assess()
            self.assertEqual(bad['cleanup_status'],'PASS')
            self.assertEqual(bad['gazebo_exit_status'],'NOT_VERIFIED')
            self.assertEqual(bad['acceptance'],'FAIL')
        self.assertEqual(assess(analysis=2)['acceptance'],'FAIL')
        sitl.save(d/'gazebo_exit.json',dict(kind='SIGNAL',returncode=-11))
        self.assertEqual(assess()['gazebo_exit_status'],'FAIL')
        self.assertEqual(assess()['archive_status'],'PASS')
        (run/'scene.bag').write_bytes(b'')
        self.assertEqual(assess()['archive_status'],'FAIL')

    def test_landing_failure_does_not_restore(self):
        import sitl_shutdown
        from unittest.mock import Mock
        restore=Mock()
        child=Mock()
        child.poll.return_value=None
        child.wait.side_effect=sp.TimeoutExpired('dummy',.1)
        outcome=sitl_shutdown.finish(self.work,[child],lambda:True,lambda:None,lambda _:False,
            lambda _:None,restore,time.monotonic()+.01)
        restore.assert_not_called()
        self.assertFalse(outcome['disarmed'])
        self.assertEqual(len(outcome['errors']),2)

    def test_supervisor_handles_bad_worker_data(self):
        for value in ('[]','{"status":"PASS","n":NaN}','{'):
            with tempfile.TemporaryDirectory() as tmp,patch.object(sitl,'inspect_host',return_value=[]), \
                    patch.object(sitl,'sandbox',return_value=['/bin/true']):
                folder=Path(tmp)
                (folder/'result.json').write_text(value)
                self.assertEqual(sitl.supervise(folder,dict(dry_run=True,timeout_s=3)),1)
                report=sitl.read(folder/'report.json')
                self.assertEqual(len(report['sections']),6)
                self.assertIn('traceback',report['result']['errors'][0])


@unittest.skipUnless('--host' in sys.argv, 'requires Ubuntu host and bubblewrap')
class HostDry(unittest.TestCase):
    def cli(self, *args, expected=0):
        p = sp.run([sitl.ROOT/'tools/sitl.py', *args], capture_output=True, text=True, timeout=35)
        print(args, p.returncode, p.stdout.strip(), p.stderr.strip(), flush=True)
        self.assertEqual(p.returncode, expected)
        return json.loads(p.stdout)

    def test_detach_timeout_and_reacquire(self):
        sentinel = sp.Popen(['/bin/sleep', '60'], start_new_session=True)
        try:
            first = self.cli('run','--dry-run','--detach','--dry-hold','7','--timeout','25')['run_id']
            time.sleep(2)
            self.assertEqual(self.cli('status',first)['state'], 'RUNNING')
            self.assertEqual(self.cli('run','--dry-run', expected=75)['owner'], first)
            final=self.cli('recover',first)
            self.assertEqual(final['acceptance'], 'NOT_RUN')
            self.assertEqual(final,self.cli('recover',first))
            self.assertEqual(final['cleanup_status'],'PASS')
            self.assertEqual(final['ssh_recovery_status'],'NOT_RUN')
            slow = self.cli('run','--dry-run','--dry-hold','12','--timeout','4',expected=124)['run_id']
            report = self.cli('status',slow,expected=124)
            self.assertEqual(report['state'], 'TIMEOUT')
            self.assertEqual(report['cleanup_status'],'PASS')
            self.assertEqual(len(report['sections']),6)
            self.assertEqual(report['result']['dry_child_exit'], -2)
            last = self.cli('run','--dry-run','--scenario','T3-tracked','--timeout','25')['run_id']
            self.assertEqual(len({first, slow, last}), 3)
            self.assertEqual(self.cli('recover', last)['result']['status'], 'PASS')
            self.assertIsNone(sentinel.poll())
            for name in (first, slow, last):
                self.assertFalse((sitl.RUNS/name/'data').exists())
                self.assertFalse((sitl.RUNS/name/'data_fingerprint/launch.log').exists())
        finally:
            sentinel.terminate()
            sentinel.wait()


if __name__ == '__main__':
    unittest.main(argv=[s for s in sys.argv if s != '--host'], verbosity=2)
