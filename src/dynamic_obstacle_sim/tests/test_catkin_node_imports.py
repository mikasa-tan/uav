"""Check the generated catkin entry points, without starting a ROS master.

Run after building and sourcing devel/setup.bash. Each subprocess uses the
devel executable directory as sys.path[0], just as roslaunch does.
"""
from pathlib import Path
import subprocess
import sys
import textwrap
import unittest


WORKSPACE = Path(__file__).resolve().parents[3]
ENTRY_POINTS = WORKSPACE / 'devel/lib/dynamic_obstacle_sim'


class CatkinNodeImportTests(unittest.TestCase):
    @unittest.skipUnless(ENTRY_POINTS.is_dir(), 'requires a built catkin workspace')
    def test_prediction_nodes_import_through_catkin_relays(self):
        for name in ('visual_depth_tracker', 'obstacle_cv_predictor', 'dynamic_candidate_refiner'):
            with self.subTest(node=name):
                result = subprocess.run(
                    [sys.executable, '-c',
                     'import runpy, sys; '
                     'sys.path.insert(0, sys.argv[1]); '
                     'runpy.run_path(sys.argv[2], run_name="catkin_import_test")',
                     str(ENTRY_POINTS), str(ENTRY_POINTS / (name + '.py'))],
                    cwd='/tmp', capture_output=True, text=True, timeout=30)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def run_visual_check(self, code):
        source = WORKSPACE / 'src/dynamic_obstacle_sim/scripts/visual_depth_tracker.py'
        result = subprocess.run(
            [sys.executable, '-c',
             'import runpy, sys\n'
             'from types import SimpleNamespace as NS\n'
             'Node = runpy.run_path(sys.argv[1])["VisualDepthNode"]\n'
             'node = Node.__new__(Node)\n' + textwrap.dedent(code), str(source)],
            cwd='/tmp', capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_input_failures_report_actual_values_without_relaxing_limits(self):
        self.run_visual_check('''
            node.core = NS(frame='sim_world')
            def messages(stamp=10., pose_stamp=10., frame='sim_world', width=640, encoding='16UC1'):
                return (NS(header=NS(stamp=NS(to_sec=lambda: stamp)), width=width, height=480, encoding=encoding),
                        NS(header=NS(stamp=NS(to_sec=lambda: pose_stamp), frame_id=frame)))
            node.check_input(*messages(), 10.1)
            node.check_input(*messages(encoding='32FC1'), 10.1)
            for changes, now, reason in [({},10.201,'depth_age=0.201000s'),
                                         ({},9.99,'depth_age=-0.010000s'),
                                         ({'frame':'map'},10.1,'pose_frame='),
                                         ({'width':320},10.1,'image_size=320x480'),
                                         ({'encoding':'rgb8'},10.1,'encoding='),
                                         ({'pose_stamp':9.96},10.1,'pose_skew=0.040000s')]:
                try:
                    node.check_input(*messages(**changes), now)
                except ValueError as error:
                    assert reason in str(error), str(error)
                else:
                    raise AssertionError('invalid input accepted: '+str(changes))
        ''')

    def test_slow_processing_keeps_only_latest_pair_and_stops_when_idle(self):
        self.run_visual_check('''
            import threading
            node.pending_condition = threading.Condition()
            node.pending_pair = None
            node.stopping = False
            started, release, finished = (threading.Event() for _ in range(3))
            seen = []
            def process(image, pose):
                seen.append((image,pose))
                if image == 1:
                    started.set()
                    assert release.wait(2), 'receiver was blocked by processing'
                else:
                    finished.set()
            node.image = process
            worker = threading.Thread(target=node.process_images, daemon=True)
            worker.start()
            try:
                node.enqueue_image(1,'pose1')
                assert started.wait(2)
                node.enqueue_image(2,'pose2')
                node.enqueue_image(3,'pose3')
                release.set()
                assert finished.wait(2)
                assert seen == [(1,'pose1'),(3,'pose3')], seen
            finally:
                release.set()
                node.stop_worker()
                worker.join(2)
            assert not worker.is_alive(), 'idle worker did not stop'
        ''')

    def test_cpp_detection_to_ros_scene_and_prediction_serializes(self):
        self.run_visual_check('''
            import io,threading,numpy as np,rospy
            from unittest.mock import patch
            from cv_bridge import CvBridge
            from geometry_msgs.msg import PoseStamped,Point,Vector3
            from onboard_detector.msg import DepthDetection,DepthDetections
            from dynamic_obstacle_sim.visual_tracking import VisualTracker
            class Publisher:
                def __init__(self):self.messages=[]
                def publish(self,msg):
                    msg.serialize(io.BytesIO())
                    self.messages.append(msg)
                def get_num_connections(self):return 0
            node.lock=threading.RLock();node.core=VisualTracker('map');node.bridge=CvBridge()
            # __new__ skips __init__; match startup before map/odom arrive.
            node.local_map=None;node.local_odom=None
            node.intrinsics=[320.,320.,320.,240.];node.scale=1000.
            for name in ('scenes','predictions','markers','status','observed_points','track_markers'):
                setattr(node,name,Publisher())
            for i in range(21):
                stamp=rospy.Time.from_sec(10.+i*.05)
                detected=DepthDetections();detected.valid=True;detected.status='ready';detected.sensor_depth_max=5.
                detected.depth=node.bridge.cv2_to_imgmsg(np.full((480,640),4.,np.float32),'32FC1')
                detected.depth.header.stamp=stamp
                labels=np.full((480,640),-2,np.int32);labels[100:110,100:110]=1;labels[0,0]=-1
                detected.labels=node.bridge.cv2_to_imgmsg(labels,'32SC1');detected.labels.header.stamp=stamp
                detected.camera_pose=PoseStamped();detected.camera_pose.header.stamp=stamp
                detected.camera_pose.header.frame_id='map';detected.camera_pose.pose.orientation.w=1.
                d=DepthDetection();d.cluster_id=1;d.point_count=100;d.u_depth_support=1.
                d.position=Point(0.,-.4+.025*i,2.);d.size=Vector3(.6,.6,1.6)
                detected.detections=[d]
                with patch.object(rospy.Time,'now',return_value=stamp):
                    node.image(detected,detected.camera_pose)
                    node.tick(None)
            scene=node.scenes.messages[-1];prediction=node.predictions.messages[-1]
            assert scene.valid and scene.separation_version==6
            assert scene.dynamic_ids==scene.confirmed_dynamic_ids==[1]
            assert prediction.valid and prediction.scene_sequence==scene.sequence
            assert prediction.separation_version==scene.separation_version
            assert prediction.prediction_version==3 and len(prediction.obstacles[0].sizes)==31
            assert len(prediction.time_offsets)==31 and prediction.obstacles[0].radius==0.
            owned=node.bridge.imgmsg_to_cv2(scene.labels,'32SC1')
            assert owned[0,0]==-1 and owned[1,1]==-2 and owned[105,105]==1
        ''')


if __name__ == '__main__':
    unittest.main()
