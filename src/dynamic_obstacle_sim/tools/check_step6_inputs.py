#!/usr/bin/env python3
"""Read-only input gate before recording; not flight or alignment authorization."""
import argparse
import math
import threading
import time


def issues(messages, now, tf_ok, clock_advanced, require_flight=False):
    result=[]
    if not math.isfinite(now) or now<=0 or not clock_advanced: result.append('clock_not_advancing')
    if not tf_ok: result.append('missing_map_world_tf')
    for name, age in (('raw',.2),('map',.2),('prediction',.2),('grid',1.),('odom',.2)):
        m=messages.get(name)
        if m is None: result.append('missing_'+name); continue
        if not -.01<=now-m['stamp']<=age: result.append('stale_'+name)
        expected='world' if name=='raw' else 'map'
        if m['frame']!=expected: result.append('wrong_frame_'+name)
        if not m['valid']: result.append('invalid_'+name+':'+m['reason'])
    if require_flight:
        state=messages.get('state')
        if not state or now-state['stamp']>3 or not state['valid']:
            result.append('vehicle_not_armed_offboard')
        odom=messages.get('odom')
        if odom and (odom['height']<.8 or odom['speed']>.15): result.append('vehicle_not_stably_airborne')
    return result


def main():
    import rospy, tf2_ros
    from dynamic_obstacle_sim.msg import DynamicObstacleArray, ObstaclePredictionArray
    from plan_env.msg import VoxelMap
    from nav_msgs.msg import Odometry
    from mavros_msgs.msg import State
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--require-flight',action='store_true')
    args=parser.parse_args(rospy.myargv()[1:])
    rospy.init_node('step6_input_check',anonymous=True)
    data={}; lock=threading.Lock()
    def receive(m,key):
        row=dict(stamp=m.header.stamp.to_sec(),frame=m.header.frame_id,valid=True,reason='')
        if key in ('raw','map'): row.update(valid=bool(m.obstacles),reason='empty_test_scene')
        if key=='prediction': row.update(valid=m.valid and m.status=='ready' and bool(m.obstacles),reason=m.status)
        if key=='grid': row.update(valid=m.valid,reason=m.reason)
        if key=='odom':
            v=m.twist.twist.linear
            row.update(height=m.pose.pose.position.z,speed=math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z))
        if key=='state': row.update(valid=m.connected and m.armed and m.mode=='OFFBOARD')
        with lock: data[key]=row
    topics=[('/dynamic_obstacles',DynamicObstacleArray,'raw'),('/dynamic_obstacles/map',DynamicObstacleArray,'map'),
            ('/ego_shadow/predictions',ObstaclePredictionArray,'prediction'),('/ego_shadow/voxel_snapshot',VoxelMap,'grid'),
            ('/ego_bridge/odom',Odometry,'odom'),('/mavros/state',State,'state')]
    subscribers=[rospy.Subscriber(t,c,receive,callback_args=k,queue_size=1) for t,c,k in topics]
    buffer=tf2_ros.Buffer(); listener=tf2_ros.TransformListener(buffer)
    previous=rospy.Time.now().to_sec(); deadline=time.monotonic()+12; stable=None; errors=['waiting_for_inputs']
    while not rospy.is_shutdown() and time.monotonic()<deadline:
        time.sleep(.1); now=rospy.Time.now().to_sec()
        with lock: snapshot=dict(data)
        errors=issues(snapshot,now,buffer.can_transform('map','world',rospy.Time.from_sec(now)),now>previous,args.require_flight)
        previous=now
        if errors: stable=None
        elif stable is None: stable=time.monotonic()
        elif time.monotonic()-stable>=2:
            print('PASS: inputs stayed fresh and valid for 2 wall seconds. Geometry/alignment and candidate execution are NOT certified.')
            return 0
    print('FAIL: '+', '.join(errors or ['inputs_not_stable_for_2_seconds']))
    return 1


if __name__=='__main__': raise SystemExit(main())
