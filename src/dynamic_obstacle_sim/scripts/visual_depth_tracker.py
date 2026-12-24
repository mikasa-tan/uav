#!/usr/bin/env python3
"""Depth and optical pose -> object-owned map input + box predictions. Shadow only."""
import json
import threading
import time
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, String
from tf.transformations import quaternion_matrix
from visualization_msgs.msg import Marker, MarkerArray
from plan_env.msg import DepthScene, VoxelMap
from nav_msgs.msg import Odometry
from dynamic_obstacle_sim.risk_lifecycle import write_retirements
from onboard_detector.msg import DepthDetections
from dynamic_obstacle_sim.msg import ObstaclePredictionArray
from dynamic_obstacle_sim.visual_tracking import VisualTracker, observed_object_points
from dynamic_obstacle_sim.prediction_ros import prediction_message, prediction_markers


class VisualDepthNode:
    def __init__(self):
        self.core=VisualTracker(rospy.get_param('~planning_frame','map'),
                               obstacle_speed_bound=float(rospy.get_param('~obstacle_speed_bound',1.5)),
                               sensor_depth_max=float(rospy.get_param('~sensor_depth_max',5.)))
        self.core.forward_multi=rospy.get_param('~forward_multi',False)
        self.bridge=CvBridge(); self.lock=threading.RLock()
        self.local_map=None;self.local_odom=None
        compact=bool(rospy.get_param('~compact_map',False))
        map_type=VoxelMap
        if compact:
            from plan_env.msg import CollisionMap
            map_type=CollisionMap
        self.map_sub=rospy.Subscriber('/ego_shadow/collision_status' if compact else '/ego_shadow/voxel_snapshot',map_type,self.local_map_received,queue_size=1)
        self.odom_sub=rospy.Subscriber(rospy.get_param("~odom_topic","/ego_bridge/odom"),Odometry,self.local_odom_received,queue_size=1)
        self.intrinsics=[float(rospy.get_param('~grid_map/'+key)) for key in ('fx','fy','cx','cy')]
        self.scale=float(rospy.get_param('~grid_map/k_depth_scaling_factor',1000.))
        if not np.isfinite(self.scale) or self.scale<=0:
            raise ValueError('invalid_depth_scale')
        self.scenes=rospy.Publisher('/ego_shadow/depth_scene',DepthScene,queue_size=1)
        self.predictions=rospy.Publisher('/ego_shadow/predictions',ObstaclePredictionArray,queue_size=1)
        self.markers=rospy.Publisher('/ego_shadow/candidate_prediction_markers',MarkerArray,queue_size=1)
        self.status=rospy.Publisher('~status',String,queue_size=1)
        self.observed_points=rospy.Publisher('~observed_object_points',PointCloud2,queue_size=1)
        self.track_markers=rospy.Publisher('/ego_shadow/tracked_obstacle_boxes',MarkerArray,queue_size=1)
        # Keep the receive thread free to discard superseded transactions.
        self.pending_condition=threading.Condition()
        self.pending_pair=None
        self.stopping=False
        self.detections=rospy.Subscriber('/ego_shadow/depth_detections',DepthDetections,
            lambda msg:self.enqueue_image(msg,msg.camera_pose),queue_size=1,buff_size=10000000)
        self.worker=threading.Thread(target=self.process_images,daemon=True)
        rospy.on_shutdown(self.stop_worker)
        self.worker.start()
        self.expiry_refresh = rospy.get_param('~expiry_refresh', False)
        self.core.compact_observed_v5 = rospy.get_param('~compact_observed_v5', False)
        self.next_expiry = float('inf')
        self.last_prediction_time = None
        self.timer=rospy.Timer(rospy.Duration(.05),self.tick)
        if self.expiry_refresh:
            self.expiry_timer = rospy.Timer(rospy.Duration(.001), self.refresh_due)

    def local_map_received(self,msg):
        with self.lock:
            self.local_map=msg
            if msg.valid and msg.scene_session==self.core.session and (self.core.map_ack is None or msg.scene_sequence>=self.core.map_ack[0]):
                self.core.map_ack=(msg.scene_sequence,msg.header.stamp.to_sec(),set(msg.active_risk_ids))

    def local_odom_received(self,msg):
        with self.lock:self.local_odom=msg

    def update_local_region(self,now):
        self.core.local_region=None
        m,o=self.local_map,self.local_odom
        if m is None or o is None or not m.valid:return
        if m.header.frame_id!=self.core.frame or o.header.frame_id!=self.core.frame:return
        stamp=min(m.header.stamp.to_sec(),o.header.stamp.to_sec())
        if not 0<=now-stamp<=.5:return
        p=o.pose.pose.position;p=np.array([p.x,p.y,p.z])
        lower=np.maximum(np.asarray(m.origin)+.5,p-3.)
        upper=np.minimum(np.asarray(m.origin)+np.asarray(m.shape)*m.resolution-.5,p+3.)
        if np.isfinite([lower,upper]).all() and np.all(lower<upper):
            self.core.local_position=p
            self.core.local_region=(stamp,lower,upper)

    def enqueue_image(self,image,pose):
        with self.pending_condition:
            self.pending_pair=(image,pose)
            self.pending_condition.notify()

    def process_images(self):
        while True:
            with self.pending_condition:
                self.pending_condition.wait_for(lambda: self.stopping or self.pending_pair is not None)
                if self.stopping:
                    return
                pair=self.pending_pair
                self.pending_pair=None
            # Wait for small clock-delivery skew without changing acquisition stamps.
            began=time.monotonic();received=rospy.Time.now().to_sec()
            stamp=pair[0].header.stamp.to_sec()
            while 0<stamp-rospy.Time.now().to_sec()<=.02 and time.monotonic()-began<.2:
                with self.pending_condition:
                    if self.stopping:return
                    self.pending_condition.wait(.005)
                if rospy.Time.now().to_sec()<received:break
            self.image(*pair)

    def stop_worker(self):
        with self.pending_condition:
            self.stopping=True
            self.pending_condition.notify()

    def check_input(self,image,pose,now):
        stamp=image.header.stamp.to_sec()
        age=now-stamp
        skew=stamp-pose.header.stamp.to_sec()
        failures=[]
        if pose.header.frame_id!=self.core.frame:
            failures.append('pose_frame=%r expected=%r'%(pose.header.frame_id,self.core.frame))
        if (image.width,image.height)!=(640,480):
            failures.append('image_size=%dx%d expected=640x480'%(image.width,image.height))
        if image.encoding not in ('16UC1','32FC1'):
            failures.append('encoding=%r expected=16UC1/32FC1'%image.encoding)
        if not 0<=age<=.2:
            failures.append('depth_age=%.6fs allowed=[0,0.2] now=%.6f stamp=%.6f'%(age,now,stamp))
        if not np.isfinite(skew) or abs(skew)>.03:
            failures.append('pose_skew=%.6fs allowed=+/-0.03'%skew)
        if failures:
            raise ValueError('visual_image_pose_contract: '+'; '.join(failures))

    def image(self, image, pose):
        began=time.perf_counter()
        detected=image
        image=detected.depth
        with self.lock:
            scene=DepthScene()
            scene.separation_version=6
            scene.header=Header(stamp=image.header.stamp,frame_id=self.core.frame)
            scene.session=self.core.session
            try:
                if not detected.valid: raise ValueError('depth_detector:'+detected.status)
                if detected.sensor_depth_max!=self.core.sensor_depth_max:
                    raise ValueError('sensor_range_contract_mismatch')
                stamp=image.header.stamp.to_sec(); now=rospy.Time.now().to_sec()
                self.check_input(image,pose,now)
                q=pose.pose.orientation
                quaternion=np.array([q.x,q.y,q.z,q.w],dtype=float)
                if not np.isfinite(quaternion).all() or np.linalg.norm(quaternion)<1e-6:
                    raise ValueError('invalid_camera_orientation')
                rotation=quaternion_matrix(quaternion/np.linalg.norm(quaternion))[:3,:3]
                p=pose.pose.position
                depth=self.bridge.imgmsg_to_cv2(image,desired_encoding='passthrough').astype(float)
                if image.encoding=='16UC1': depth/=self.scale
                detections=[dict(position=np.array([d.position.x,d.position.y,d.position.z]),
                    size=np.array([d.size.x,d.size.y,d.size.z]),count=d.point_count,
                    u_depth_support=d.u_depth_support) for d in detected.detections]
                if [d.cluster_id for d in detected.detections]!=list(range(1,len(detections)+1)):
                    raise ValueError('non_contiguous_frame_clusters')
                labels=self.bridge.imgmsg_to_cv2(detected.labels,desired_encoding='32SC1')
                if (labels.shape!=depth.shape or labels.min() < -3 or labels.max()>len(detections)
                        or detected.labels.header.stamp!=image.header.stamp):
                    raise ValueError('pixel_provenance_contract')
                if self.observed_points.get_num_connections():
                    last_vis = getattr(self, '_last_observed_pub', -1e9)
                    if stamp - last_vis >= 0.2 - 1e-6 or stamp < last_vis:
                        self._last_observed_pub = stamp
                        points=observed_object_points(depth,labels,rotation,[p.x,p.y,p.z],self.intrinsics)
                        self.publish_observed_points(points,scene.header)
                self.update_local_region(now)
                assignments=self.core.update(detections,stamp)
                if self.core.forward_multi:
                    self.core.classify_visibility(depth,rotation,[p.x,p.y,p.z],self.intrinsics)
                self.core.resolve_visible_absence(depth,rotation,[p.x,p.y,p.z],self.intrinsics)
                lookup=np.full(len(detections)+1,-1,dtype=np.int32)
                lookup[0]=0
                for detection,oid in assignments.items(): lookup[detection+1]=oid
                owned=labels.copy()
                mask=labels>=0
                owned[mask]=lookup[labels[mask]]
                scene.labels=self.bridge.cv2_to_imgmsg(owned,encoding='32SC1')
                scene.labels.header=image.header
                scene.depth=image; scene.camera_pose=pose
                scene.sensor_depth_max=detected.sensor_depth_max
                result=self.core.predict(rospy.Time.now().to_sec())
                write_retirements(scene,self.core.retirements,rospy.Time.from_sec)
                scene.live_track_ids=sorted(self.core.tracks)
                scene.dynamic_ids=self.core.dynamic_ids
                scene.confirmed_dynamic_ids=sorted(self.core.confirmed_ids)
                scene.resolved_risk_ids=sorted(self.core.resolved_ids)
                scene.stationary_ids=[oid for oid,t in self.core.tracks.items() if not t['dynamic']
                    and stamp-t['born']>=1. and len(t['history'])>=5
                    and np.linalg.norm(t['x'][3:])+2*np.sqrt(max(np.diag(t['cov'])[3:]))<.15]
                scene.sequence=self.core.sequence
                # Fusion continues through association gaps; candidates must still
                # avoid the measured pending surfaces and explicit lost-track risks.
                scene.valid=True
                self.status.publish(String(data=json.dumps(dict(
                    session=self.core.session,sequence=self.core.sequence,
                    detections=len(detections),tracks=len(self.core.tracks),dynamic_ids=scene.dynamic_ids,
                    lost_dynamic_ids=[oid for oid in scene.dynamic_ids
                                      if self.core.track_lost(self.core.tracks[oid],rospy.Time.now().to_sec())],
                    reacquiring_dynamic_ids=[oid for oid in scene.dynamic_ids
                                             if self.core.tracks[oid].get('reacquiring',False)],
                    foreground_pixels=int(np.count_nonzero(labels>0)),
                    unassigned_foreground_pixels=int(np.count_nonzero(owned==-1)),
                    ambiguous_association=self.core.ambiguous,
                    association=self.core.association,
                    far_free_ray_pixels=int(np.count_nonzero(labels==-3)),
                    resolved_risk_ids=scene.resolved_risk_ids,
                    track_states={str(oid):dict(state=self.core.track_state(t,stamp),
                        dynamic=t['dynamic'],last_seen=t['seen'],position=t['x'][:3].tolist(),size=t['size'].tolist())
                        for oid,t in self.core.tracks.items()},
                    separation_version=scene.separation_version,
                    retirements=self.core.retirements,retired_dynamic_ids=self.core.retired_dynamic_ids,
                    retired_dynamic_tracks=self.core.retired_dynamic_tracks,
                    status=result['status'],valid=result['valid'],map_input_valid=scene.valid,
                    processing_ms=detected.processing_ms+(time.perf_counter()-began)*1000,
                    detector_ms=detected.processing_ms,
                    tracker_ms=(time.perf_counter()-began)*1000,
                    observation_age=rospy.Time.now().to_sec()-stamp,
                    geometry='world_aabb',execution_authorized=False))))
            except (ValueError, TypeError, CvBridgeError) as exc:
                self.publish_observed_points(np.empty((0,3),dtype=np.float32),scene.header)
                self.core.error=str(exc)
                rospy.logwarn_throttle(2,'Visual separation blocked: %s',str(exc))
                self.status.publish(String(data=json.dumps(dict(
                    session=self.core.session,sequence=self.core.sequence,
                    status=str(exc),valid=False,
                    processing_ms=(time.perf_counter()-began)*1000,
                    observation_age=rospy.Time.now().to_sec()-image.header.stamp.to_sec(),
                    geometry='world_aabb',execution_authorized=False))))
            self.scenes.publish(scene)

    def publish_observed_points(self,points,header):
        points=np.asarray(points,dtype='<f4')
        message=PointCloud2(header=header,height=1,width=len(points),
            fields=[PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1)
                    for i,name in enumerate(('x','y','z'))],
            is_bigendian=False,point_step=12,row_step=12*len(points),
            data=points.tobytes(),is_dense=True)
        self.observed_points.publish(message)

    def publish_prediction(self,result):
        message=prediction_message(result,self.core.frame)
        self.predictions.publish(message)
        self.markers.publish(prediction_markers(message))
        clear=Marker();clear.action=Marker.DELETEALL
        markers=[clear]
        risk={o['id']:o for o in result['obstacles']}
        for oid in self.core.dynamic_ids if result['valid'] else []:
            t=self.core.tracks[oid];state=self.core.track_state(t,result['query_time'])
            m=Marker();m.header=message.header;m.ns='observed' if state=='observed' else 'uncertain'
            m.id=oid;m.type=Marker.CUBE;m.action=Marker.ADD;m.pose.orientation.w=1.
            position=risk[oid]['positions'][0] if oid in risk else t['x'][:3]
            size=risk[oid]['size'] if oid in risk else t['size']
            m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,position)
            m.scale.x,m.scale.y,m.scale.z=map(float,size)
            m.color.r=1.;m.color.g=0. if state=='observed' else .55;m.color.a=.45
            m.lifetime=rospy.Duration(.3);markers.append(m)
            label=Marker();label.header=m.header;label.ns='identity';label.id=oid
            label.type=Marker.TEXT_VIEW_FACING;label.action=Marker.ADD;label.pose=m.pose
            label.scale.z=.14;label.color.r=label.color.g=label.color.b=label.color.a=1.
            label.text='%d %s age=%.2fs v=%.2fm/s'%(oid,state,result['query_time']-t['seen'],np.linalg.norm(t['x'][3:]))
            label.lifetime=rospy.Duration(.3);markers.append(label)
        self.track_markers.publish(MarkerArray(markers=markers))

    def refresh_due(self, event):
        # Do not synthesize retirement or extend the life of the old prediction.
        # Have the tracker evaluate the current scene at the first due clock tick.
        if rospy.Time.now().to_sec() >= self.next_expiry:
            self.tick(event)

    def tick(self,_event):
        with self.lock:
            now=rospy.Time.now().to_sec()
            if self.core.stamp is not None and now<self.core.stamp:
                self.core.error='visual_clock_reset_restart_required'
            if now <= 0 or (self.expiry_refresh and self.last_prediction_time == now):
                return
            result = self.core.predict(now)
            if self.expiry_refresh:
                self.last_prediction_time = now
                self.next_expiry = min((o['observation_time'] + 3.
                                        for o in result['obstacles']), default=float('inf'))
            self.publish_prediction(result)


if __name__=='__main__':
    rospy.init_node('visual_depth_tracker')
    VisualDepthNode()
    rospy.spin()
