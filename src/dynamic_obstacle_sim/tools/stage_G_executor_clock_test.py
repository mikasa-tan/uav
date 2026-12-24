"""Isolated ROS executor regression. Never attach to a flight ROS master."""
import json
import os
import signal
import subprocess
import time

import rosnode
import rospy
from ego_planner.msg import Bspline, CandidateExecutionPermit
from geometry_msgs.msg import Point
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String, Int64


def main():
    nodes = rosnode.get_node_names()
    if any('mavros' in n or 'bridge' in n or 'refiner' in n for n in nodes):
        raise RuntimeError('isolated master required')
    rospy.set_param('/use_sim_time', True)
    rospy.init_node('stage_G_executor_clock_test', anonymous=True)
    clock = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
    spline = rospy.Publisher('/stage_G_executor_input', Bspline, queue_size=1)
    permit = rospy.Publisher('/stage_G_executor/execution_permit', CandidateExecutionPermit, queue_size=1)
    cancel = rospy.Publisher('/stage_G_executor/cancel_before_id', Int64, queue_size=1)
    events = []
    sub = rospy.Subscriber('/stage_G_executor/status', String,
        lambda m: events.append(dict(p.split('=', 1) for p in m.data.split(';'))))
    proc = subprocess.Popen(['rosrun', 'ego_planner', 'traj_server',
        '__name:=stage_G_executor', '_strict_candidate_mode:=true',
        '_require_execution_permit:=true', 'planning/bspline:=/stage_G_executor_input',
        '/position_cmd:=/stage_G_executor_command'], stdout=subprocess.DEVNULL)

    def tick(stamp):
        clock.publish(Clock(rospy.Time.from_sec(stamp)))
        time.sleep(.05)

    def wait(check):
        until = time.monotonic()+2
        while not check() and time.monotonic()<until:
            time.sleep(.002)
        assert check(), events[-10:]

    def submit(cid, start, grant=True):
        curve = Bspline(order=3, traj_id=cid, start_time=rospy.Time.from_sec(start))
        curve.pos_pts = [Point(0., 0., 1.2) for _ in range(33)]
        curve.knots = [(i-3)*.1 for i in range(37)]
        if grant:
            lease = CandidateExecutionPermit()
            lease.header.frame_id = 'map'
            lease.candidate_id = cid
            lease.goal_epoch = 1
            lease.start_time = curve.start_time
            lease.end_time = rospy.Time.from_sec(start+3.)
            lease.valid_until = rospy.Time.from_sec(start+.1)
            permit.publish(lease)
        spline.publish(curve)
        wait(lambda: any(e['event']=='queued' and e['pending_id']==str(cid) for e in events))

    try:
        tick(10.)
        time.sleep(1.)
        tick(12.)
        wait(lambda: spline.get_num_connections() and any(e['event']=='ready' for e in events))
        tick(20.)
        submit(1, 20.105)
        tick(20.101)
        assert events[-1]['active_id']=='-1'
        # Frozen clock just beyond the start: activation must not depend on a
        # subsequent /clock message or a new trajectory arriving.
        tick(20.106)
        wait(lambda: events[-1]['active_id']=='1')
        assert float(events[-1]['active_slot_start'])==20.105
        submit(2, 20.205, grant=False)
        tick(20.206)
        wait(lambda: events[-1]['active_id']=='-1')
        assert events[-1]['pending_id']=='2'  # Missing permit never activates.
        cancel.publish(Int64(3))
        wait(lambda: events[-1]['pending_id']=='-1')
        tick(1.)
        assert events[-1]['active_id']=='-1'
        assert any(e['event']=='clock_reset' for e in events)
        print(json.dumps({'status':'PASS', 'scope':'isolated real traj_server ROS process; no flight',
            'checks':['no early activation','paused-clock due activation','unchanged slot time',
                'no activation without permit','expiry','cancel','clock reset'], 'events':events}, indent=2))
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)


if __name__ == '__main__':
    main()
