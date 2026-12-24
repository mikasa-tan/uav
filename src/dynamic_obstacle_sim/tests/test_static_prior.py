import copy
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import threading
import types
import unittest
from concurrent.futures import Future
from unittest.mock import Mock, patch

import numpy as np
from dynamic_obstacle_sim.static_prior import (
    TAG, REASON, parse_info, model_geometry, transform, check_scene, prior_identity,
    alignment_map_id, rasterize, fuse)
from dynamic_obstacle_sim.static_free_space import FreeGrid
from test_static_free_space import message, constrained


POSE = 'position { x: 0 y: 0 z: 0 } orientation { x: 0 y: 0 z: 0 w: 1 }'
INFO = '''name: "wall" id: 12 is_static: true pose { %s }
scale { x: 2 y: 1 z: 1 }
link { name: "wall::link" pose { %s }
  collision { name: "wall::link::collision" id: 14 pose { %s }
    geometry { type: BOX box { size { x: 0.2 y: 2 z: 2 } } }
  }
}''' % (POSE, POSE, POSE)


class PriorTests(unittest.TestCase):
    def test_runtime_model_composes_all_pose_levels_and_keeps_live_size(self):
        info = INFO.replace('pose { '+POSE+' }', 'pose { '+POSE.replace('x: 0 y: 0 z: 0','x: 3 y: 0 z: 0',1)+' }', 1)
        model = model_geometry(info, 'wall')
        np.testing.assert_allclose(np.array(model['boxes'][0]['world_from_box'])[:3,3], [3,0,0])
        self.assertEqual(model['boxes'][0]['size'], [.2,2,2])  # Do not multiply by model scale again.
        self.assertEqual(model['link_name'], 'wall::link')

    def test_rejects_partial_unsupported_or_ambiguous_geometry(self):
        for text in ('', INFO[:-1], INFO+'}', INFO.replace('type: BOX','type: MESH'),
                     INFO.replace('is_static: true','is_static: false'),
                     INFO.replace('x: 0.2','x: nan'), INFO+'model { name: "nested" }',
                     INFO+'joint { name: "moving" }', INFO+'id: 13'):
            with self.assertRaises((ValueError, SyntaxError)): model_geometry(text,'wall')
        with self.assertRaises(ValueError): model_geometry(INFO, 'floor')
        parsed = parse_info('name: "a\\\"b" value: 1 value: 2')
        self.assertEqual(parsed['name'], ['a"b']); self.assertEqual(parsed['value'], ['1','2'])

    def test_inventory_movement_and_epoch_identity(self):
        model = model_geometry(INFO,'wall')
        states = dict(wall=np.eye(4), iris=np.eye(4))
        check_scene([model],states,['iris','room_obstacle_0'])
        with self.assertRaisesRegex(ValueError,'inventory'): check_scene([model],dict(states, added=np.eye(4)),['iris'])
        states['wall'][0,3] = .01
        with self.assertRaisesRegex(ValueError,'moved'): check_scene([model],states,['iris'])
        bounds = [[-2,-2,-2],[2,2,2]]
        first = prior_identity('raw:1',[model],np.eye(4),bounds,.05)
        self.assertEqual(alignment_map_id(first, REASON),'raw:1')
        self.assertNotEqual(first,prior_identity('raw:2',[model],np.eye(4),bounds,.05))
        changed = copy.deepcopy(model); changed['boxes'][0]['size'][0] += .1
        self.assertNotEqual(first,prior_identity('raw:1',[changed],np.eye(4),bounds,.05))
        for identity, reason in [(first,'raw_depth_evidence'),('raw:1'+TAG+'bad',REASON),('raw:1',REASON)]:
            with self.assertRaises(ValueError): alignment_map_id(identity,reason)

    def test_full_voxel_boundary_and_observed_occupied_override(self):
        bounds = [[-.9,-.9,-.9],[.9,.9,.9]]
        inside, occupied = rasterize([-1,-1,-1],[20,20,20],.1,[],np.eye(4),bounds,.05)
        raw = np.full(8000,-1,np.int8)
        selected = np.flatnonzero(inside)
        raw[selected[0]] = 100
        out = fuse(raw,inside,occupied)
        self.assertEqual(out[selected[0]],100)
        self.assertTrue(np.all(out[~inside]==-1))
        self.assertEqual(int((out==0).sum()),len(selected)-1)
        self.assertEqual(raw[selected[1]],-1)
        self.assertFalse(inside.reshape(20,20,20)[0,10,10])

    def test_rotated_wall_translation_contact_and_source_proof(self):
        model = model_geometry(INFO,'wall')
        tf = transform([1,0,0],[0,0,np.sin(np.pi/4),np.cos(np.pi/4)])
        inside, occupied = rasterize([-2,-2,-2],[40,40,40],.1,[model],tf,[[-2,-2,-2],[2,2,2]],0.)
        cells = fuse(np.zeros(64000,np.int8),inside,occupied).reshape(40,40,40)
        self.assertEqual(cells[30,20,20],100)  # translated wall center
        self.assertEqual(cells[25,20,20],100)  # long box axis rotated into map x
        self.assertEqual(cells[30,25,20],0)
        identity = prior_identity('raw:1',[model],tf,[[-2,-2,-2],[2,2,2]],0.)
        msg = message(cells,(-2,-2,-2),.1); msg.map_id=identity; msg.reason=REASON
        grid=FreeGrid(msg,.2,.1)
        self.assertEqual(grid.alignment_map_id,'raw:1')
        path=np.array([[.5,-.8,0],[.5,-.4,0],[.5,.4,0],[.5,.8,0]])
        self.assertFalse(grid.verify([(np.eye(4),None)],path)[0])

    def test_legacy_prior_counts_remain_distinct_from_optimistic_clearance(self):
        raw = np.full((50,40,30),-1,np.int8)
        msg = message(raw)
        inside, occupied=rasterize(msg.origin,msg.shape,msg.resolution,[],np.eye(4),[[-4,-3,0],[4,3,4]],.05)
        msg.cells=fuse(msg.cells,inside,occupied)
        msg.map_id=prior_identity('raw:1',[],np.eye(4),[[-4,-3,0],[4,3,4]],.05); msg.reason=REASON
        grid=FreeGrid(msg,.4,.1)
        self.assertEqual(grid.body_counts([0,0,1.5])['unknown'],0)
        result=constrained(grid)
        self.assertTrue(result['static_verified'],result)
        self.assertFalse(result['execution_authorized'])
        self.assertIn('gazebo_static_prior',result['static_reason'])
        self.assertGreater(grid.body_counts([3.9,0,1.5])['unknown'],0)
        self.assertTrue(grid.free_box(*grid.indices([[3.9,0,1.5]])))
        self.assertFalse(grid.free_box(*grid.indices([[4.9,0,1.5]])))


class NodeTests(unittest.TestCase):
    def load(self):
        ros=types.ModuleType('rospy'); ros.ROSException=type('ROSException',(Exception,),{})
        ros.ServiceException=type('ServiceException',(Exception,),{})
        ros.Time=Mock(); ros.Time.now.return_value.to_sec.return_value=10.1
        ros.Duration=lambda t:t; ros.set_param=Mock()
        ros.get_param=lambda key,default=None: {'/ego_shadow/dynamic_candidate_refiner/alignment_confirmed':True,
            '/ego_shadow/dynamic_candidate_refiner/alignment_map_id':'raw:1'}.get(key,default)
        tf=types.ModuleType('tf2_ros'); tf.TransformException=type('TransformException',(Exception,),{})
        modules={'rospy':ros,'tf2_ros':tf}
        for name,fields in [('gazebo_msgs.msg',['ModelStates']),('gazebo_msgs.srv',['GetWorldProperties','GetModelProperties','GetModelState','GetLinkState']),
                            ('std_msgs.msg',['String']),('plan_env.msg',['VoxelMap']),('dynamic_obstacle_sim.msg',['DynamicObstacleArray'])]:
            module=types.ModuleType(name)
            for field in fields: setattr(module,field,type(field,(),{}))
            modules[name]=module
        path=Path(__file__).resolve().parents[1]/'scripts/static_prior_map.py'
        spec=importlib.util.spec_from_file_location('prior_node_test',path)
        module=importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules,modules): spec.loader.exec_module(module)
        module.Node.frame = 'map'
        module.Node.truth_guard = None
        return module,ros

    def test_audit_auto_selects_world_or_uses_explicit_world_and_checks_ros_pose(self):
        module,ros=self.load(); ros.loginfo=Mock()
        node=module.Node.__new__(module.Node)
        ns=types.SimpleNamespace
        pose=ns(position=ns(x=0.,y=0.,z=0.),orientation=ns(x=0.,y=0.,z=0.,w=1.))
        node.world_srv=Mock(return_value=ns(success=True,model_names=['iris','wall']))
        node.properties=Mock(return_value=ns(success=True,is_static=True,body_names=['wall::link'],geom_names=['collision']))
        node.model_srv=Mock(return_value=ns(success=True,pose=pose))
        node.link_srv=Mock(return_value=ns(success=True,link_state=ns(pose=pose)))
        node.mobile=['iris'];node.bounds=[[-1,-1,-1],[1,1,1]];node.padding=.05
        node.current_states=Mock(return_value={'wall':np.eye(4),'iris':np.eye(4)})
        with tempfile.TemporaryDirectory() as directory, patch.object(module.subprocess,'run',return_value=ns(stdout=INFO)) as run:
            node.audit_path=Path(directory)/'audit.json'
            for world in ('','proposal_a_room'):
                node.world=world;models=node.audit()
                args=run.call_args.args[0]
                self.assertEqual('--world-name' in args,bool(world))
                if world: self.assertEqual(args[-1],world)
                self.assertEqual(len(models),1)
                self.assertFalse(hasattr(node,'models'))  # Worker must not commit live state.
            node.model_srv.return_value.pose=ns(position=ns(x=1.,y=0.,z=0.),orientation=pose.orientation)
            with self.assertRaisesRegex(ValueError,'geometry_disagrees'): node.audit()

    def test_stale_scene_and_invalid_map_publish_no_free_map(self):
        module,ros=self.load(); node=module.Node.__new__(module.Node)
        raw=message(np.zeros((20,20,20),np.int8),(0,0,0),.1); raw.map_id='raw:1'
        node.raw=(raw,module.time.monotonic()); node.last_clock=None; node.output_id=''
        node.pub=Mock(); node.status=Mock(); node.ns='/ego_shadow/dynamic_candidate_refiner'
        raw.valid=False
        node.tick()
        self.assertFalse(node.pub.publish.call_args.args[0].valid)
        self.assertEqual(node.pub.publish.call_args.args[0].cells,[])
        raw.valid=True; node.tf_signature=None
        vector=types.SimpleNamespace(x=0.,y=0.,z=0.,w=1.)
        node.buf=Mock(); node.buf.lookup_transform.return_value.transform=types.SimpleNamespace(translation=vector,rotation=vector)
        node.states=None
        node.tick()
        self.assertIn('states_stale',json.loads(node.status.publish.call_args.args[0])['reason'])
        node.tf_signature=np.eye(4); node.tf_signature[0,3]=1
        node.tick()
        ros.set_param.assert_called_with(node.ns+'/alignment_confirmed',False)

    def test_excluded_dynamic_model_requires_fresh_named_observation(self):
        module,_=self.load(); node=module.Node.__new__(module.Node)
        node.robot='iris'; node.mobile=['iris','room_obstacle_0']; node.observations=None
        node.check_dynamic_coverage({'iris':np.eye(4)},10.)
        with self.assertRaisesRegex(ValueError,'fresh_observations'):
            node.check_dynamic_coverage({'iris':np.eye(4),'room_obstacle_0':np.eye(4)},10.)

    def test_fusion_node_preserves_stamp_and_invalidates_changed_scene(self):
        module,ros=self.load(); node=module.Node.__new__(module.Node)
        raw=message(np.full((20,20,20),-1,np.int8),(-1,-1,-1),.1); raw.map_id='raw:1'
        raw.cells[10*400+10*20+10]=100
        node.raw=(raw,module.time.monotonic()); node.last_clock=None; node.output_id=''
        node.pub=Mock(); node.status=Mock(); node.ns='/ego_shadow/dynamic_candidate_refiner'
        node.tf_signature=None; node.models=[]; node.mobile=['iris']; node.audit_wall=module.time.monotonic()
        node.current_states=Mock(return_value={'iris':np.eye(4)})
        node.check_dynamic_coverage=Mock(); node.bounds=[[-.9,-.9,-.9],[.9,.9,.9]]
        node.padding=.05; node.cache_key=None
        vector=types.SimpleNamespace(x=0.,y=0.,z=0.,w=1.)
        node.buf=Mock(); node.buf.lookup_transform.return_value.transform=types.SimpleNamespace(translation=vector,rotation=vector)
        node.tick()
        out=node.pub.publish.call_args.args[0]
        self.assertTrue(out.valid)
        self.assertIs(out.header,raw.header)
        self.assertEqual(out.revision,raw.revision)
        self.assertEqual(out.reason,REASON)
        self.assertEqual(out.cells[10*400+10*20+10],100)
        self.assertEqual(out.cells[0],-1)
        self.assertEqual(alignment_map_id(out.map_id,out.reason),'raw:1')
        from dynamic_obstacle_sim.truth_input import TruthGuard
        node.frame='sim_world';raw.header.frame_id='sim_world';node.truth_guard=TruthGuard()
        node.truth_guard.update(json.dumps(dict(ready=True,frame='sim_world',session='truth:1',
                                               input_start=9.,image_stamp=10.)),module.time.monotonic())
        ros.get_param=lambda key,default=None: default
        node.buf.reset_mock();node.tick()
        self.assertTrue(node.pub.publish.call_args.args[0].valid)
        node.buf.lookup_transform.assert_not_called()
        node.truth_guard.data['ready']=False;node.tick()
        self.assertFalse(node.pub.publish.call_args.args[0].valid)
        node.truth_guard.data['ready']=True
        node.current_states.return_value['unexpected']=np.eye(4)
        node.tick()
        self.assertFalse(node.pub.publish.call_args.args[0].valid)
        self.assertIsNone(node.models)

    def test_background_audit_keeps_publishing_and_scene_change_still_invalidates(self):
        module,ros=self.load(); node=module.Node.__new__(module.Node)
        raw=message(np.zeros((20,20,20),np.int8),(-1,-1,-1),.1);raw.map_id='raw:1'
        node.raw=(raw,module.time.monotonic());node.last_clock=None;node.output_id=''
        node.pub=Mock();node.status=Mock();node.ns='/ego_shadow/dynamic_candidate_refiner'
        node.tf_signature=None;node.models=[];node.mobile=['iris'];node.audit_wall=module.time.monotonic()-31.
        node.current_states=Mock(return_value={'iris':np.eye(4)})
        node.check_dynamic_coverage=Mock();node.bounds=[[-.9,-.9,-.9],[.9,.9,.9]]
        node.padding=.05;node.cache_key=None
        vector=types.SimpleNamespace(x=0.,y=0.,z=0.,w=1.)
        node.buf=Mock();node.buf.lookup_transform.return_value.transform=types.SimpleNamespace(translation=vector,rotation=vector)
        started,release=threading.Event(),threading.Event()
        def audit():
            started.set();release.wait(2.);return []
        node.audit=audit
        try:
            node.tick()
            self.assertTrue(started.wait(1.))
            self.assertFalse(node.audit_future[1].done())
            self.assertTrue(node.pub.publish.call_args.args[0].valid)
            node.tick()
            self.assertTrue(node.pub.publish.call_args.args[0].valid)
            node.current_states.return_value['unexpected']=np.eye(4)
            node.tick()
            self.assertFalse(node.pub.publish.call_args.args[0].valid)
            self.assertIsNone(node.models)
            future=node.audit_future[1];release.set();future.result(timeout=1.)
            node.models=None
            with patch.object(module.threading,'Thread'):
                with self.assertRaisesRegex(ValueError,'checking_live_static_geometry'): node.refresh_audit()
            self.assertIsNone(node.models)  # Old worker cannot revive invalidated geometry.
        finally: release.set()

    def test_failed_overdue_and_clock_reset_audits_fail_closed(self):
        module,_=self.load();node=module.Node.__new__(module.Node)
        node.models=[];node.mobile=[];node.current_states=Mock(return_value={})
        node.audit_wall=module.time.monotonic()-46.
        node.audit_future=(0,Future())
        with self.assertRaisesRegex(ValueError,'overdue'): node.refresh_audit()
        node.audit_future[1].set_exception(ValueError('bad_geometry'))
        with self.assertRaisesRegex(ValueError,'bad_geometry'): node.refresh_audit()
        self.assertIsNone(node.models)
        old=Future();old.set_result([]);node.audit_future=(0,old);node.audit_epoch=1
        with patch.object(module.threading,'Thread'):
            with self.assertRaisesRegex(ValueError,'checking_live_static_geometry'): node.refresh_audit()
        self.assertIsNone(node.models)

    def test_successful_audit_commits_current_geometry_on_tick_thread(self):
        module,_=self.load();node=module.Node.__new__(module.Node)
        model=model_geometry(INFO,'wall');node.models=[];node.mobile=['iris']
        node.current_states=Mock(return_value={'wall':np.eye(4),'iris':np.eye(4)})
        future=Future();future.set_result([model]);node.audit_future=(0,future)
        node.audit_wall=module.time.monotonic()-31.
        node.refresh_audit()
        self.assertEqual(node.models,[model]);self.assertIsNone(node.audit_future)
        self.assertLess(module.time.monotonic()-node.audit_wall,1.)


if __name__=='__main__': unittest.main()
