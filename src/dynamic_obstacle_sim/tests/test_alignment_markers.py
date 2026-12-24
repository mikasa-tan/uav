"""Offline geometry and freshness checks for the diagnostic display."""
import copy
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch

NS = types.SimpleNamespace


class Stamp:
    def __init__(self, value):
        self.value = value

    def to_sec(self):
        return self.value


class Marker:
    LINE_LIST, ADD = 5, 0

    def __init__(self):
        self.scale = NS(x=0, y=0, z=0)
        self.color = NS(r=0, g=0, b=0, a=0)
        self.points = []


ros = Mock()
ros.Duration.side_effect = Stamp
module_defs = {'rospy': ros}
for name, symbols in {
    'geometry_msgs.msg': {'Point': NS},
    'visualization_msgs.msg': {'Marker': Marker, 'MarkerArray': NS},
    'dynamic_obstacle_sim.msg': {'DynamicObstacleArray': NS},
}.items():
    module_defs.setdefault(name.split('.')[0], types.ModuleType(name.split('.')[0]))
    module_defs[name] = types.ModuleType(name)
    module_defs[name].__dict__.update(symbols)
path = Path(__file__).resolve().parents[1]/'scripts'/'obstacle_alignment_markers.py'
spec = importlib.util.spec_from_file_location('obstacle_alignment_markers', path)
display = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, module_defs):
    spec.loader.exec_module(display)


def message():
    obstacle = NS(id=0, size=NS(x=.6,y=.6,z=1.6),
                  pose=NS(position=NS(x=2,y=0,z=.8), orientation=NS(x=0,y=0,z=0,w=-1)))
    return NS(header=NS(frame_id='world', stamp=Stamp(100)), obstacles=[obstacle])


class AlignmentMarkerTests(unittest.TestCase):
    def test_twelve_local_edges_and_pose_not_applied_twice(self):
        msg = message()
        out = display.box_markers(msg, 'reference', (1,.75,.05)).markers[0]
        self.assertEqual(len(out.points), 24)
        points = [(p.x,p.y,p.z) for p in out.points]
        edges = {tuple(sorted(points[i:i+2])) for i in range(0,24,2)}
        self.assertEqual(len(edges), 12)
        self.assertEqual(len(set(points)), 8)
        self.assertEqual({p[0] for p in points}, {-.3,.3})
        self.assertEqual({p[2] for p in points}, {-.8,.8})
        self.assertEqual(out.pose.position.x, 2)
        self.assertEqual(out.pose.orientation.w, -1)
        self.assertEqual(out.header.frame_id, 'world')
        self.assertEqual(out.header.stamp.to_sec(), 100)
        self.assertAlmostEqual(out.lifetime.to_sec(), .3)
        out.pose.position.x = 99
        self.assertEqual(msg.obstacles[0].pose.position.x, 2)

    def test_namespaces_keep_reference_and_observation_separate(self):
        msg = message()
        a = display.box_markers(msg,'reference',(1,.75,.05)).markers[0]
        msg.header.frame_id = 'map'
        b = display.box_markers(msg,'observation',(0,.8,1)).markers[0]
        self.assertEqual(a.id,b.id)
        self.assertNotEqual(a.ns,b.ns)
        self.assertEqual(b.header.frame_id,'map')
        self.assertEqual((b.color.r,b.color.g,b.color.b,b.color.a),(0,.8,1,1))

    def test_invalid_geometry_and_duplicate_ids(self):
        for field,attr,value in [('size','x',0),('size','z',float('nan')),
                                 ('position','x',float('inf')),('orientation','w',0)]:
            msg=message(); o=msg.obstacles[0]
            target=o.size if field=='size' else getattr(o.pose,field)
            setattr(target,attr,value)
            with self.subTest(field=field,attr=attr), self.assertRaises(ValueError):
                display.box_markers(msg,'reference',(1,.75,.05))
        msg=message(); msg.obstacles.append(copy.deepcopy(msg.obstacles[0]))
        with self.assertRaises(ValueError):
            display.box_markers(msg,'reference',(1,.75,.05))
        msg=message(); msg.obstacles[0].id=2**31
        with self.assertRaises(ValueError):
            display.box_markers(msg,'reference',(1,.75,.05))

    def test_callback_freshness_and_order(self):
        node=display.AlignmentMarkers.__new__(display.AlignmentMarkers)
        node.last_stamp={}; node.publisher=Mock()
        ros.Time.now.return_value=Stamp(100)
        settings=('reference','world',(1,.75,.05))
        for stamp,frame in [(0,'world'),(99,'world'),(100.1,'world'),(100,'map')]:
            msg=message(); msg.header.stamp=Stamp(stamp); msg.header.frame_id=frame
            node.callback(msg,settings)
        node.publisher.publish.assert_not_called()
        node.callback(message(),settings)
        node.callback(message(),settings)
        self.assertEqual(node.publisher.publish.call_count,1)
        msg=message(); msg.header.frame_id='map'
        node.callback(msg,('observation','map',(0,.8,1)))
        self.assertEqual(node.publisher.publish.call_count,2)

    def test_empty_input(self):
        msg=message(); msg.obstacles=[]
        self.assertEqual(display.box_markers(msg,'reference',(1,.75,.05)).markers,[])


if __name__ == '__main__':
    unittest.main()
