#!/usr/bin/env python3
"""Exercise the real C++ server on an isolated ROS master; never address flight topics."""
import argparse
import json
from pathlib import Path
import sys
import threading
import time

import rospy
from ego_planner.msg import Bspline, CandidateExecutionPermit
from geometry_msgs.msg import Point
from quadrotor_msgs.msg import PositionCommand
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Int64, String


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--permits',action='store_true')
    parser.add_argument('--output',default='candidate_handover_check.json')
    args=parser.parse_args(rospy.myargv()[1:])
    rospy.init_node('candidate_handover_check',anonymous=False)
    result=dict(passed=False,execution_authorized=False,cases=[])
    commands=[];events=[];lock=threading.Lock()
    def command(msg):
        with lock:
            commands.append(dict(stamp=msg.header.stamp.to_sec(),id=msg.trajectory_id,
                                 position=[msg.position.x,msg.position.y,msg.position.z],
                                 frame=msg.header.frame_id,flag=msg.trajectory_flag))
    def event(msg):
        with lock: events.append(msg.data)
    def snapshot():
        with lock: return list(commands),list(events)
    def wait_for(predicate, label, timeout=4.):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline and not rospy.is_shutdown():
            if predicate(): return
            time.sleep(.01)
        raise AssertionError('timeout: '+label)
    def check(condition,label):
        if not condition: raise AssertionError(label)
        result['cases'].append(dict(name=label,passed=True))
    try:
        if not rospy.get_param('/use_sim_time',False):
            raise RuntimeError('Use candidate_handover_test.launch on an isolated master.')
        code,_,state=rospy.get_master().getSystemState()
        nodes={node for group in state for _,owners in group for node in owners}
        allowed={'/rosout','/candidate_handover_check','/candidate_handover_test/traj_server'}
        if code!=1 or nodes-allowed:
            raise RuntimeError('Refusing to publish /clock on a shared master: '+str(sorted(nodes-allowed)))
        server='/candidate_handover_test/traj_server'
        if not rospy.get_param(server+'/strict_candidate_mode',False):
            raise RuntimeError('Strict candidate mode is required.')
        if bool(rospy.get_param(server+'/require_execution_permit',False))!=args.permits:
            raise RuntimeError('Permit launch/check modes must match')
        permits=rospy.Publisher(server+'/execution_permit',CandidateExecutionPermit,queue_size=10)
        trajectory=rospy.Publisher('/candidate_handover_test/input',Bspline,queue_size=10)
        cancel=rospy.Publisher(server+'/cancel_before_id',Int64,queue_size=10)
        clock=rospy.Publisher('/clock',Clock,queue_size=10,latch=True)
        subs=[rospy.Subscriber('/candidate_handover_test/position_cmd',PositionCommand,command),
              rospy.Subscriber(server+'/status',String,event)]
        wait_for(lambda:trajectory.get_num_connections() and cancel.get_num_connections(),'server connections')
        def at(t):
            # Wall sleeps intentionally allow callbacks while ROS time is held fixed.
            for _ in range(4):
                clock.publish(Clock(clock=rospy.Time.from_sec(t)));time.sleep(.02)
        def curve(cid,start,x=2.):
            msg=Bspline(order=3,traj_id=cid,start_time=rospy.Time.from_sec(start))
            msg.knots=[(i-3)*.2 for i in range(12)]
            msg.pos_pts=[Point(x,0.,1.) for _ in range(8)]
            return msg
        def send(msg,expected='queued'):
            before=len(snapshot()[1]);trajectory.publish(msg)
            wait_for(lambda:any(e.startswith('event='+expected+';') for e in snapshot()[1][before:]),expected)
        def revoke(cutoff):
            before=len(snapshot()[1]);cancel.publish(Int64(data=cutoff))
            wait_for(lambda:any(e.startswith('event=cancelled_before_id_'+str(cutoff)+';')
                                for e in snapshot()[1][before:]),'cancel')
        at(98.);at(99.1);at(100.)
        wait_for(lambda:any(('event=ready;' in e or 'event=state;' in e) and ';strict=1' in e for e in snapshot()[1]),'server ready')
        if args.permits:
            def lease(cid,start):
                m=CandidateExecutionPermit();m.header.frame_id='sim_world';m.header.stamp=rospy.Time.now()
                m.candidate_id=cid;m.goal_epoch=1;m.start_time=rospy.Time.from_sec(start)
                m.end_time=rospy.Time.from_sec(start+1.);m.valid_until=rospy.Time.from_sec(start+.1)
                before=len(snapshot()[1]);permits.publish(m)
                wait_for(lambda:any('event=permit_received;' in x for x in snapshot()[1][before:]),'permit received')
            send(curve(0,100.2));at(100.2)
            check(not snapshot()[0],'curve without a matching permit never activates')
            lease(0,100.2);at(100.21)
            wait_for(lambda:any(c['id']==0 for c in snapshot()[0]),'permitted activation')
            send(curve(1,100.3));lease(1,100.3)
            before=len(snapshot()[0]);at(100.29)
            check(all(c['id']==0 for c in snapshot()[0][before:]),'pending ID does not replace active command')
            at(100.3);wait_for(lambda:any(c['id']==1 for c in snapshot()[0]),'continuous permitted handover')
            send(curve(2,100.35,4.),'handover_c2_discontinuity')
            at(100.4);before=len(snapshot()[0]);at(100.42)
            check(len(snapshot()[0])==before,'expired short permit never authorizes remaining 3 s curve')
            send(curve(2,100.5));revoke(3)
            send(curve(2,100.55),'revoked_id')
            fast=curve(3,100.6)
            for i,point in enumerate(fast.pos_pts):point.x=2.+i*.24
            send(fast,'candidate_axis_limit')
            samples,logs=snapshot()
            check(all(c['id'] in (0,1) for c in samples),'no revoked or unpermitted ID was executed')
        else:
            send(curve(0,100.2))
            at(100.1);check(not snapshot()[0],'first future candidate emits no command before start')
            at(100.2);wait_for(lambda:any(c['id']==0 for c in snapshot()[0]),'first activation')
            send(curve(1,100.6,3.))
            before=len(snapshot()[0]);at(100.4)
            samples=snapshot()[0][before:]
            check(bool(samples) and all(c['id']==0 and abs(c['position'][0]-2.)<1e-9 for c in samples),
                  'current curve continues while next curve is pending')
            send(curve(1,100.6,99.),'duplicate_or_out_of_order_id')
            send(curve(0,100.7,99.),'duplicate_or_out_of_order_id')
            send(curve(2,100.5,99.),'out_of_order_start')
            at(100.6);wait_for(lambda:any(c['id']==1 for c in snapshot()[0]),'second activation')
            check(all(abs(c['position'][0]-3.)<1e-9 for c in snapshot()[0] if c['id']==1),
                  'duplicate and reordered messages do not replace pending payload')
            at(100.7)
            send(curve(2,100.65),'late_on_arrival')
            send(curve(2,102.),'start_too_far_ahead')
            send(curve(2,100.8,4.))
            at(100.9)
            check(any('event=activation_deadline_missed;' in e for e in snapshot()[1]) and
                  not any(c['id']==2 for c in snapshot()[0]),'missed activation deadline does not retime curve')
            at(101.7);before=len(snapshot()[0]);at(101.8)
            check(len(snapshot()[0])==before,'expired strict curve does not publish indefinite endpoint hold')
            send(curve(3,100.8),'expired_on_arrival')
            send(curve(3,102.,5.));revoke(4)
            send(curve(3,102.1,99.),'revoked_id')
            at(102.1)
            check(not any(c['id']==3 for c in snapshot()[0]),'revoked pending and delayed messages never activate')
            send(curve(4,102.4,6.));revoke(4);at(102.4)
            wait_for(lambda:any(c['id']==4 for c in snapshot()[0]),'new post-revocation activation')
            revoke(5);before=len(snapshot()[0]);at(102.5)
            check(len(snapshot()[0])==before,'active cancellation stops private command output')
            at(2.);at(2.02)
            send(curve(4,2.2),'revoked_id')
            send(curve(5,2.2,7.))
            malformed=curve(6,2.3);malformed.pos_pts[0].x=float('nan')
            send(malformed,'invalid_control_point')
            malformed=curve(6,2.3);malformed.knots[3]=malformed.knots[2]
            send(malformed,'invalid_knots')
            send(curve(2**32,2.3),'invalid_spline_shape_or_id')
            at(2.2);wait_for(lambda:any(c['id']==5 for c in snapshot()[0]),'post-clock-reset activation')
            samples,logs=snapshot();starts={0:100.2,1:100.6,4:102.4,5:2.2}
            check(all(c['stamp']>=starts[c['id']]-1e-9 for c in samples),'no command precedes its original start')
            check(all(c['frame']=='sim_world' and c['flag']==PositionCommand.TRAJECTORY_STATUS_READY
                      and c['position'][0]>=2. and abs(c['position'][2]-1.)<1e-9 for c in samples),
                  'all published samples have the expected payload and frame, never zero position')
            check(any('event=clock_reset;' in e for e in logs),'server observes clock reset')
        result.update(passed=True,command_count=len(samples))
    except Exception as error:
        result['error']=str(error)
    finally:
        result['commands'],result['events']=snapshot()
        output_path=Path(args.output)
        output_path.parent.mkdir(parents=True,exist_ok=True)
        output_path.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps({k:v for k,v in result.items() if k not in ('commands','events')},ensure_ascii=False,indent=2))
    return 0 if result['passed'] else 1


if __name__=='__main__': sys.exit(main())
