import contextlib,hashlib,io,json,sys,tempfile,types,unittest,zipfile
from pathlib import Path
from unittest.mock import patch
from test_phase0204 import compact_message
from test_static_free_space import message
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import analyze_phase0204 as analyzer
import phase0204_provenance as provenance


class ReturnToolsTests(unittest.TestCase):
    def analyze(self,trace,different=False):
        raw=message();compact,_=compact_message(raw)
        if different:compact.collision=bytes([1])*len(compact.collision)
        event=dict(event='cycle',goal_epoch=1,candidate_id=-1,status='REJECTED',cycle_ms=20.,queue_delay_ms=1.,missed_releases=0)
        prepare=dict(event='map_prepare',map_prepare_ms=1.,revision=1)
        stamp=types.SimpleNamespace(to_sec=lambda:10.)
        rows=[('/ego_shadow/collision_snapshot',compact,stamp),('/ego_shadow/voxel_snapshot',raw,stamp)]
        for value in (event,prepare):rows.append(('/ego_shadow/dynamic_candidate_refiner/submission_events',types.SimpleNamespace(data=json.dumps(value)),stamp))
        class Bag:
            def __init__(self,*args):pass
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def read_messages(self,topics):return iter(rows)
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);(root/'scene_0.bag').touch()
            with patch.dict(sys.modules,{'rosbag':types.SimpleNamespace(Bag=Bag)}),patch.object(sys,'argv',['analyzer','--directory',tmp,'--trace',trace]),contextlib.redirect_stdout(io.StringIO()):
                try:analyzer.main();exit_code=0
                except SystemExit as error:exit_code=error.code
            return exit_code,json.loads((root/'phase0204_metrics.json').read_text()),json.loads((root/'phase01_metrics.json').read_text())

    def test_trace_off_and_reversed_topic_arrival(self):
        code,report,phase=self.analyze('false')
        self.assertEqual(code,0);self.assertEqual(phase['status'],'TRACE_DISABLED')
        self.assertEqual(report['voxel_equivalence'][0]['different_voxels'],0)

    def test_trace_on_missing_phases_cannot_pass_collection(self):
        code,report,_=self.analyze('true')
        self.assertEqual(code,2);self.assertEqual(report['status'],'INCOMPLETE_OR_INVALID')

    def test_voxel_mismatch_is_reported_as_invalid(self):
        code,report,_=self.analyze('false',different=True)
        self.assertEqual(code,2);self.assertEqual(report['equivalence_status'],'DIFFERENCE_FOUND')

    def test_provenance_archives_untracked_source_and_input_digest(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);(root/'src').mkdir();(root/'input').mkdir()
            (root/'src/new_untracked.py').write_text('value=1\n')
            (root/'input/scene_0.bag').write_bytes(b'fixture')
            with patch.object(provenance.subprocess,'run',return_value=types.SimpleNamespace(stdout=b'fixture')),patch.object(provenance.platform,'platform',return_value='test-platform'):
                provenance.capture(root,root/'return',root/'input')
            data=json.loads((root/'return/source_manifest.json').read_text())
            self.assertIn('src/new_untracked.py',data)
            with zipfile.ZipFile(root/'return/source.zip') as archive:self.assertIn('src/new_untracked.py',archive.namelist())
            bags=json.loads((root/'return/input_bags.json').read_text())
            self.assertEqual(bags[0]['sha256'],hashlib.sha256(b'fixture').hexdigest())
