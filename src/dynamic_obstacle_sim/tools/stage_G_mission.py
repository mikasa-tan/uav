#!/usr/bin/env python3
"""SITL-only controlled experiment, preflight gate, capture and parameter rollback."""
import math
import argparse,json,subprocess,sys,time,signal
from pathlib import Path
import os,queue
import rospy
from sitl_shutdown import finish
from nav_msgs.msg import Odometry,Path as Goal
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger,SetBool
from mavros_msgs.srv import SetMode,CommandBool,ParamGet,ParamSet
from mavros_msgs.msg import ParamValue,ExtendedState,State
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose

def call(cmd,**kw):return subprocess.run(cmd,check=True,**kw)
def main():
 a=argparse.ArgumentParser();a.add_argument('fingerprint');a.add_argument('run');a.add_argument('--xy-p',type=float);a.add_argument('--duration',type=int,default=35);a.add_argument('--scenario',choices=['T1','T2','T3','T4'],default='T1')
 a.add_argument('--tracked-crossing',action='store_true',help='Use the predeclared 0.5 m/s transverse fixture')
 a.add_argument('--dual-crossing',action='store_true')
 a.add_argument('--oscillating-crossing',action='store_true')
 a.add_argument('--high-speed',action='store_true')
 a.add_argument('--open-active',action='store_true')
 a.add_argument('--goal-x',type=float,default=2.)
 a.add_argument('--obstacle-x',type=float,default=None)
 a.add_argument('--obstacle-start-y',type=float,default=-1.5)
 a.add_argument('--obstacle-delay',type=float,default=None)
 a.add_argument('--obstacle-duration',type=float,default=None)
 args=a.parse_args()
 fp=Path(args.fingerprint);run=Path(args.run)
 deadline=float(os.environ['SITL_DEADLINE'])
 rospy.init_node('stage_G_mission',anonymous=True,disable_signals=True)
 def cancel(sig,frame):
  raise InterruptedError('mission cancelled by SITL supervisor')
 signal.signal(signal.SIGINT,cancel)
 signal.signal(signal.SIGTERM,cancel)
 if not rospy.get_param('/use_sim_time',False):raise RuntimeError('SITL_REQUIRED')
 rospy.wait_for_service('/gazebo/get_model_state',timeout=30)
 rospy.wait_for_service('/mavros/param/get',timeout=30)
 rospy.wait_for_message('/ego_bridge/odom',Odometry,timeout=30)
 call(['rosrun','mavros','mavparam','dump',str(fp/'px4_before.params')])
 get=rospy.ServiceProxy('/mavros/param/get',ParamGet);setp=rospy.ServiceProxy('/mavros/param/set',ParamSet)
 # Only in the isolated SITL instance. XY_VEL_ALL otherwise overwrites MAX.
 limits={}
 if args.high_speed:
  if not (args.open_active and os.environ.get('SITL_RUN_ID')==run.parent.name
          and rospy.get_param('/ego_shadow/dynamic_candidate_refiner/high_speed_sitl',False)):
   raise RuntimeError('high_speed_profile_mismatch')
  limits=dict(MPC_XY_VEL_ALL=-1.,MPC_XY_VEL_MAX=math.sqrt(2)*1.5,MPC_XY_CRUISE=1.5,
              MPC_Z_VEL_MAX_UP=1.5,MPC_Z_VEL_MAX_DN=1.5,MPC_Z_V_AUTO_UP=1.5,MPC_Z_V_AUTO_DN=1.5,
              MPC_ACC_HOR=2.,MPC_ACC_HOR_MAX=2.,MPC_ACC_UP_MAX=2.,MPC_ACC_DOWN_MAX=2.,
              MPC_JERK_AUTO=6.,MPC_JERK_MAX=6.)
 def read_limits():
  values={}
  for k in limits:
   v=get(k)
   if not v.success:raise RuntimeError('missing '+k)
   values[k]=v.value.real
  return values
 def write_limits(values):
  failed=[]
  for k,v in values.items():
   if not setp(k,ParamValue(real=v)).success:failed.append(k)
  if values:rospy.sleep(.4)
  actual=read_limits()
  failed.extend(k for k in values if not math.isclose(actual[k],values[k],abs_tol=1e-5))
  if failed:raise RuntimeError('PX4 settings failed '+str((failed,actual)))
  return actual
 before=read_limits()
 saved=get('MPC_XY_P');assert saved.success
 tf=None;capture=None;generator=None;generator_log=None
 try:
  applied=write_limits(limits)
  if args.xy_p is not None:
   assert .95<=args.xy_p<=2.
   assert setp('MPC_XY_P',ParamValue(real=args.xy_p)).success
  conditions=dict(mode=rospy.get_param('/ego_shadow/dynamic_candidate_refiner/tracking_mode'),xy_p_before=saved.value.real,xy_p_test=get('MPC_XY_P').value.real,hard_thresholds=[.05,.1,.2])
  conditions.update({k:rospy.get_param('/ego_shadow/dynamic_candidate_refiner/'+k) for k in ['nominal_speed','nominal_acc','nominal_jerk']})
  if limits:conditions.update(px4_before=before,px4_applied=applied)
  (fp/'conditions.json').write_text(json.dumps(conditions,indent=2))
  r=rospy.ServiceProxy('/ego_offboard_bridge/takeoff',Trigger)();assert r.success,r.message
  rospy.sleep(3)
  assert rospy.ServiceProxy('/mavros/set_mode',SetMode)(0,'OFFBOARD').mode_sent
  assert rospy.ServiceProxy('/mavros/cmd/arming',CommandBool)(True).success
  takeoff_deadline=min(deadline,time.monotonic()+45);stable=None
  while time.monotonic()<takeoff_deadline:
   m=rospy.wait_for_message('/ego_bridge/odom',Odometry,timeout=5);v=m.twist.twist.linear
   if abs(m.pose.pose.position.z-1.2)<.04 and sum(x*x for x in (v.x,v.y,v.z))<.03**2:
    if stable is None:stable=time.monotonic()
    if time.monotonic()-stable>3:break
   else:stable=None
  else:raise RuntimeError('stable_takeoff_timeout')
  call([sys.executable,'src/dynamic_obstacle_sim/tools/frame_alignment_probe.py','--output',str(fp/'frame_alignment.json')])
  d=json.loads((fp/'frame_alignment.yaml').read_text().split('\n',1)[1]);t=d['transform'];values=[t['translation'][k] for k in 'xyz']+[t['rotation'][k] for k in 'xyzw']
  tf=subprocess.Popen(['rosrun','tf2_ros','static_transform_publisher']+list(map(str,values))+['map','world'])
  rospy.sleep(1)
  if args.open_active:
   from plan_env.msg import VoxelMap
   m0=rospy.wait_for_message('/ego_shadow/voxel_snapshot',VoxelMap,timeout=8)
   assert m0.valid,f'map_invalid:{m0.reason}'
   ns='/ego_shadow/dynamic_candidate_refiner'
   rospy.set_param(ns+'/alignment_map_id',m0.map_id)
   rospy.set_param(ns+'/alignment_confirmed',True)
   (fp/'geometry_check.json').write_text(json.dumps(dict(passed=True,skipped=True,reason='open_active_reused_validated_extrinsics',map_id=m0.map_id),indent=2))
   print('step6_geometry_target: SKIPPED (open-active reused validated extrinsics)',flush=True)
  else:
   call([sys.executable,'src/dynamic_obstacle_sim/tools/check_step6_geometry.py','--spawn-target','--output',str(fp/'geometry_check.json')])
   assert json.loads((fp/'geometry_check.json').read_text())['passed']
  scenario=dict(name=args.scenario,goal_map=[args.goal_x,0.,1.2],obstacles=[])
  if args.scenario=='T2':
   # A real static Gazebo body seen only through the existing depth pipeline.
   # Geometry is used here to place the test fixture, never as planner input.
   import numpy as np
   from scipy.spatial.transform import Rotation
   rotation=Rotation.from_quat(values[3:]).as_matrix()
   center=rotation.T@(np.array([1.,0.,1.])-np.array(values[:3]))
   pose=Pose();pose.position.x,pose.position.y,pose.position.z=map(float,center);pose.orientation.w=1.
   sdf='''<sdf version="1.6"><model name="stage_G_static_wall"><static>true</static><link name="body"><collision name="collision"><geometry><box><size>0.3 0.6 2.0</size></box></geometry></collision><visual name="visual"><geometry><box><size>0.3 0.6 2.0</size></box></geometry><material><ambient>0.7 0.3 0.1 1</ambient><diffuse>0.7 0.3 0.1 1</diffuse></material></visual></link></model></sdf>'''
   (fp/'scenario.sdf').write_text(sdf)
   spawned=rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)('stage_G_static_wall',sdf,'stage_G',pose,'world')
   assert spawned.success,spawned.status_message
   scenario['obstacles'].append(dict(model='stage_G_static_wall',center_world=center.tolist(),size=[.3,.6,2.],static=True))
   rospy.sleep(5.)
  (fp/'scenario.json').write_text(json.dumps(scenario,indent=2))
  capture=subprocess.Popen(['bash','src/dynamic_obstacle_sim/tools/today_sitl_capture.sh',str(run),str(args.duration),str(fp)],stdout=subprocess.PIPE,text=True,bufsize=1)
  ready=False
  for line in capture.stdout:
   print(line,flush=True)
   if 'READY_FOR_GOAL:' in line:
    ready=True;break
  if not ready:raise RuntimeError('capture_preflight_failed')
  if args.scenario in ('T3','T4'):
   import numpy as np
   import rosgraph
   from scipy.spatial.transform import Rotation
   rotation=Rotation.from_quat(values[3:]).as_matrix()
   start_map=[3.5,1.4,.8] if args.scenario=='T3' else [1.2,-1.2,.8]
   velocity_map=[0.,.04,0.] if args.scenario=='T3' else [0.,.12,0.]
   motion_duration=20.;delay=1.5
   if args.tracked_crossing:
    start_map=[4.1,-1.5,.8] if args.scenario=='T3' else [1.65,-1.5,.8]
    if args.obstacle_x is not None:start_map[0]=args.obstacle_x
    start_map[1]=args.obstacle_start_y
    velocity_map=[0.,.5,0.]
    motion_duration=args.obstacle_duration if args.obstacle_duration is not None else 6.
    delay=args.obstacle_delay if args.obstacle_delay is not None else (1.5 if args.scenario=='T3' else 5.5)
    scenario['fixture']='tracked_crossing'
   start=rotation.T@(np.array(start_map)-np.array(values[:3]))
   velocity=rotation.T@np.array(velocity_map)
   model='stage_G_dynamic_obstacle'
   if args.open_active:
    obs1_center=[args.obstacle_x if args.obstacle_x is not None else 2.2,0.,1.6]
    obs2_center=[4.6,0.,1.6]
    amp_map=[0.,1.35,0.]
    period=2*math.pi*1.35/1.5 if args.high_speed else 20.0
    delay=args.obstacle_delay if args.obstacle_delay is not None else 0.5
    motion_duration=args.obstacle_duration if args.obstacle_duration is not None else 40.0
    amp_world=(rotation.T@np.array(amp_map)).tolist()
    c1_world=(rotation.T@(np.array(obs1_center)-np.array(values[:3]))).tolist()
    c2_world=(rotation.T@(np.array(obs2_center)-np.array(values[:3]))).tolist()
    spec=dict(id=1,model_name=model,motion='sinusoidal',start=c1_world,
              amplitude=amp_world,period=period,phase=-1.2,size=[.6,.6,3.2])
    second=dict(id=2,model_name=model+'_2',motion='sinusoidal',start=c2_world,
                amplitude=amp_world,period=period,phase=1.2,size=[.6,.6,3.2])
    config=dict(frame_id='world',gazebo_reference_frame='world',update_rate=50.,publish_rate=20.,
                duration=motion_duration,loop=True,start_delay=delay,seed=42,spawn_models=True,
                obstacles=[spec,second])
    scenario['fixture']='open_active_dual_crossing'
    scenario['open_world']=True
    scenario['obstacles'].append(dict(model=model,static=False,motion='sinusoidal',size=[.6,.6,3.2],
       center_map=obs1_center,amplitude_map=amp_map,period=period,phase=-1.2,start_world=c1_world))
    scenario['obstacles'].append(dict(model=second['model_name'],static=False,motion='sinusoidal',size=second['size'],
       center_map=obs2_center,amplitude_map=amp_map,period=period,phase=1.2,start_world=c2_world))
   elif args.oscillating_crossing:
    obs1_center=[args.obstacle_x if args.obstacle_x is not None else 2.0,0.,.8]
    obs2_center=[3.6,0.,.8]
    amp_map=[0.,1.8,0.]
    period=24.0
    delay=args.obstacle_delay if args.obstacle_delay is not None else 0.5
    motion_duration=args.obstacle_duration if args.obstacle_duration is not None else 40.0
    amp_world=(rotation.T@np.array(amp_map)).tolist()
    c1_world=(rotation.T@(np.array(obs1_center)-np.array(values[:3]))).tolist()
    c2_world=(rotation.T@(np.array(obs2_center)-np.array(values[:3]))).tolist()
    spec=dict(id=1,model_name=model,motion='sinusoidal',start=c1_world,
              amplitude=amp_world,period=period,phase=0.0,size=[.6,.6,1.6])
    second=dict(id=2,model_name=model+'_2',motion='sinusoidal',start=c2_world,
                amplitude=amp_world,period=period,phase=1.5707963267948966,size=[.6,.6,1.6])
    config=dict(frame_id='world',gazebo_reference_frame='world',update_rate=50.,publish_rate=20.,
                duration=motion_duration,loop=True,start_delay=delay,seed=42,spawn_models=True,
                obstacles=[spec,second])
    scenario['fixture']='oscillating_dual_crossing'
    scenario['obstacles'].append(dict(model=model,static=False,motion='sinusoidal',size=[.6,.6,1.6],
       center_map=obs1_center,amplitude_map=amp_map,period=period,phase=0.0,start_world=c1_world))
    scenario['obstacles'].append(dict(model=second['model_name'],static=False,motion='sinusoidal',size=second['size'],
       center_map=obs2_center,amplitude_map=amp_map,period=period,phase=1.5707963267948966,start_world=c2_world))
   else:
    spec=dict(id=1,model_name=model,motion='constant_velocity',start=start.tolist(),
              velocity=velocity.tolist(),size=[.6,.6,1.6])
    config=dict(frame_id='world',gazebo_reference_frame='world',update_rate=50.,publish_rate=20.,
                duration=motion_duration,loop=False,start_delay=delay,seed=42,spawn_models=True,obstacles=[spec])
    if args.dual_crossing:
     second_start=[3.5,3.,.8]
     second_velocity=[0.,-.5,0.]
     second=dict(spec,id=2,model_name=model+'_2',
                 start=(rotation.T@(np.array(second_start)-np.array(values[:3]))).tolist(),
                 velocity=(rotation.T@np.array(second_velocity)).tolist())
     config['obstacles'].append(second)
    scenario['obstacles'].append(dict(model=model,static=False,size=[.6,.6,1.6],
       start_map=start_map,velocity_map=velocity_map,start_world=start.tolist(),velocity_world=velocity.tolist()))
    if args.dual_crossing:
     scenario['obstacles'].append(dict(model=second['model_name'],static=False,size=second['size'],
       start_map=second_start,velocity_map=second_velocity,start_world=second['start'],velocity_world=second['velocity']))
   rospy.set_param('/stage_G_generator',config)
   (fp/'generator_config.json').write_text(json.dumps(config,indent=2))
   generator_log=(fp/'generator.log').open('w')
   generator=subprocess.Popen([sys.executable,'src/dynamic_obstacle_sim/scripts/dynamic_obstacle_generator.py',
                              '__name:=stage_G_generator'],stdout=generator_log,stderr=subprocess.STDOUT)
   rospy.wait_for_service('/dynamic_obstacles/restart',timeout=15)
   # The online stack must consume depth observations, not the generator's
   # perfect state or noisy synthetic observation. Save the actual graph.
   graph=rosgraph.Master(rospy.get_name()).getSystemState()
   forbidden=dict((topic,nodes) for topic,nodes in graph[1]
                  if topic in ('/dynamic_obstacles','/dynamic_obstacles/ground_truth')
                  and any(not n.startswith('/record_') for n in nodes))
   (fp/'generator_graph.json').write_text(json.dumps(dict(system_state=graph,forbidden_subscribers=forbidden),indent=2))
   assert not forbidden,forbidden
   restarted=rospy.ServiceProxy('/dynamic_obstacles/restart',Trigger)()
   assert restarted.success,restarted.message
   scenario['generator_restart_ros']=rospy.Time.now().to_sec()
   scenario['generator_start_delay']=delay
   (fp/'scenario.json').write_text(json.dumps(scenario,indent=2))
  pub=rospy.Publisher('/ego_shadow/waypoints',Goal,queue_size=1,latch=True)
  rospy.sleep(.2)
  r=rospy.ServiceProxy('/ego_offboard_bridge/follow',SetBool)(True);assert r.success,r.message
  goal=Goal();goal.header.frame_id='map';goal.header.stamp=rospy.Time.now();p=PoseStamped();p.pose.position.x=args.goal_x;p.pose.position.z=1.2;p.pose.orientation.w=1.;goal.poses=[p];pub.publish(goal)
  print('G1_GOAL_PUBLISHED',goal.header.stamp.to_sec(),flush=True)
  # End MVP03 tracking as soon as the full recording closes. Bag validation
  # can take several seconds. Keep the normal shutdown and integrity checks.
  for line in capture.stdout:
   print(line,flush=True)
   if line.strip()=='RECORDER_CLOSED' and args.goal_x in (4.5, 5.3) and args.scenario in ('T1','T3'):
    hold=rospy.ServiceProxy('/ego_offboard_bridge/follow',SetBool)(False)
    if not hold.success:raise RuntimeError('post_capture_hold_failed')
    print('MVP03_CAPTURE_HOLD',rospy.Time.now().to_sec(),flush=True)
  code=capture.wait();print('CAPTURE_EXIT',code,flush=True)
 finally:
  # Do not let rospy shut down before the bounded landing handshake.
  signal.signal(signal.SIGINT,signal.SIG_IGN)
  def fresh(topic,kind,until):
   start=rospy.Time.now()
   messages=queue.SimpleQueue()
   sub=rospy.Subscriber(topic,kind,messages.put,queue_size=1)
   try:
    while time.monotonic()<until:
     msg=messages.get(timeout=min(4.,max(.01,until-time.monotonic())))
     if msg.header.stamp>start:return msg
   finally:
    sub.unregister()
   raise TimeoutError(topic)
  def restore():
   restored=setp('MPC_XY_P',saved.value)
   current=get('MPC_XY_P')
   rollback=dict(restored=restored.success and current.success,value=current.value.real)
   if before:rollback['px4_restored']=write_limits(before)
   return rollback
  outcome=finish(fp,[capture,generator,tf],
    lambda:rospy.ServiceProxy('/mavros/set_mode',SetMode)(0,'AUTO.LAND').mode_sent,
    lambda:rospy.ServiceProxy('/ego_offboard_bridge/follow',SetBool)(False).success,
    lambda until:fresh('/mavros/extended_state',ExtendedState,until).landed_state==ExtendedState.LANDED_STATE_ON_GROUND,
    lambda until:fresh('/mavros/state',State,until),restore,deadline)
  if generator_log is not None:generator_log.close()
 if code or outcome['errors'] or not outcome['disarmed']:raise RuntimeError('capture or shutdown failed')
if __name__=='__main__':main()
