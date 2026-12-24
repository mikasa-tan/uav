#!/usr/bin/env python3
"""ROS 1 / PX4 / MAVROS terminal teleop for Gazebo Classic.

Run: /usr/bin/python3 px4_keyboard_control.py --model iris
O: OFFBOARD + arm; T: takeoff; WASD: horizontal; I/K: up/down;
J/L: yaw; U/P: left/right roll pulse; SPACE: hold; G: land; Q: exit.
Roll is a bounded attitude pulse, NOT a 360-degree flip.
Ctrl+C exits immediately; PX4's configured OFFBOARD-loss response then applies.

Usage:
  1. Start your existing PX4 Gazebo launch (including MAVROS).
  2. Stop other offboard / planner control publishers.
  3. source /opt/ros/noetic/setup.bash and your workspace devel/setup.bash.
  4. /usr/bin/python3 px4_keyboard_control.py --model iris
  5. Focus this terminal, wait two seconds, O, T, then movement keys.
  6. G to land, wait armed=False, Q to exit.

Keys are position increments (default 0.1 m), not velocity commands.
Hold a key for keyboard auto-repeat; no simultaneous key combinations.
Space captures the current local position as the hold target.
Roll U/P is a 15-degree, 0.3-second attitude pulse by default.
Its thrust estimate is approximate; it does not maintain position/altitude.
Use --hover-thrust to match your simulated vehicle. Max roll is 25 degrees.
Requires MAVROS setpoint_raw plugin and thrust_scaling=1.0 at MAVROS startup.
MAVROS positions are local ENU estimates; Gazebo positions are world truth.
Missing Gazebo model states do not block MAVROS control.
Stale MAVROS telemetry stops setpoints; PX4 configured failsafe applies.
This controller has no obstacle avoidance and has not been SITL flight-tested.
Position control and attitude control are mutually exclusive.
"""
import argparse
import copy
import math
import select
import sys
import termios
import threading
import time
import tty


def quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
            cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)


def euler(q):
    return (math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y)),
            math.asin(max(-1., min(1., 2*(q.w*q.y-q.z*q.x)))),
            math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))


class Controller:
    def __init__(self, args):
        self.a = args
        self.ns = '/' + args.namespace.strip('/')
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.state = State()
        self.pose = None
        self.pose_at = self.state_at = self.world_at = 0.
        self.world_pose = None
        self.models = []
        self.target = None
        self.home_z = None
        self.roll = 0.
        self.roll_end = self.roll_cooldown = 0.
        self.stream_start = None
        self.status = 'Waiting for MAVROS pose/state. Focus this terminal.'
        self.busy = False
        self.worker = None
        self.pos_pub = rospy.Publisher(self.ns+'/setpoint_position/local', PoseStamped, queue_size=1)
        self.att_pub = rospy.Publisher(self.ns+'/setpoint_raw/attitude', AttitudeTarget, queue_size=1)
        rospy.Subscriber(self.ns+'/state', State, self.on_state, queue_size=1)
        rospy.Subscriber(self.ns+'/local_position/pose', PoseStamped, self.on_pose, queue_size=1)
        rospy.Subscriber(args.gazebo_topic, ModelStates, self.on_world, queue_size=1)
        self.publisher = threading.Thread(target=self.publish_loop, daemon=True)
        self.publisher.start()

    def on_state(self, msg):
        with self.lock:
            self.state, self.state_at = msg, time.monotonic()

    def on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values):
            return
        if abs(sum(v*v for v in values[3:])-1.) > .1:
            return
        with self.lock:
            self.pose, self.pose_at = msg, time.monotonic()
            if self.target is None:
                self.hold()
            if self.home_z is None or not self.state.armed:
                self.home_z = p.z

    def on_world(self, msg):
        with self.lock:
            self.models = msg.name
            if self.a.model in msg.name:
                self.world_pose = msg.pose[msg.name.index(self.a.model)]
                self.world_at = time.monotonic()
            else:
                self.world_pose = None

    def fresh(self):
        now = time.monotonic()
        return (self.pose is not None and self.state.connected
                and now-self.pose_at < 1. and now-self.state_at < 3.)

    def flying(self):
        return self.fresh() and self.state.armed and self.state.mode == 'OFFBOARD'

    def hold(self):
        # Call with lock held. Position hold is a controller request, not an instant stop.
        self.roll = 0.
        if self.pose is not None:
            self.target = copy.deepcopy(self.pose)
            self.set_orientation(self.target.pose.orientation, 0., euler(self.pose.pose.orientation)[2])

    @staticmethod
    def set_orientation(q, roll, yaw):
        q.x, q.y, q.z, q.w = quat(roll, 0., yaw)

    def publish_loop(self):
        try:
            while not self.stop.is_set() and not rospy.is_shutdown():
                with self.lock:
                    now = time.monotonic()
                    if self.fresh() and self.pos_pub.get_num_connections() > 0:
                        if self.stream_start is None:
                            self.hold()
                            self.stream_start = now
                        if self.roll and (now >= self.roll_end or not self.flying()):
                            self.hold()
                            self.status = 'Roll pulse ended; position hold requested.'
                        # Outside OFFBOARD follow actual position, avoiding an old target on re-entry.
                        if self.state.mode != 'OFFBOARD':
                            self.hold()
                        if self.roll:
                            m = AttitudeTarget()
                            m.header.stamp = rospy.Time.now()
                            m.type_mask = (AttitudeTarget.IGNORE_ROLL_RATE |
                                           AttitudeTarget.IGNORE_PITCH_RATE |
                                           AttitudeTarget.IGNORE_YAW_RATE)
                            yaw = euler(self.target.pose.orientation)[2]
                            self.set_orientation(m.orientation, self.roll, yaw)
                            m.thrust = min(.85, self.a.hover_thrust / math.cos(self.roll))
                            self.att_pub.publish(m)
                        else:
                            m = copy.deepcopy(self.target)
                            m.header.stamp = rospy.Time.now()
                            self.pos_pub.publish(m)
                    else:
                        # Stale telemetry: stop commanding; PX4 configured offboard-loss behavior applies.
                        self.stream_start = None
                        self.roll = 0.
                self.stop.wait(1./30.)
        except Exception as exc:
            with self.lock:
                self.status = 'Publisher failed: '+str(exc)
            self.stop.set()

    def request(self, action):
        with self.lock:
            if self.busy:
                self.status = 'Service request in progress; wait.'
                return
            if action == 'arm':
                if (not self.fresh() or self.stream_start is None
                        or time.monotonic()-self.stream_start < 2.):
                    self.status = 'Need fresh telemetry and 2 seconds of setpoint streaming.'
                    return
                self.hold()
            self.busy = True
            self.status = 'Requesting '+action+' ...'
        self.worker = threading.Thread(target=self.service_job, args=(action,), daemon=True)
        self.worker.start()

    def wait_state(self, predicate, timeout=4.):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline and not self.stop.is_set():
            with self.lock:
                if self.fresh() and predicate(self.state):
                    return True
            self.stop.wait(.05)
        return False

    def service_job(self, action):
        try:
            rospy.wait_for_service(self.ns+'/set_mode', timeout=3.)
            mode = rospy.ServiceProxy(self.ns+'/set_mode', SetMode)
            requested = 'OFFBOARD' if action == 'arm' else 'AUTO.LAND'
            if not mode(base_mode=0, custom_mode=requested).mode_sent:
                raise RuntimeError('mode request rejected; inspect PX4 console')
            if not self.wait_state(lambda s: s.mode == requested):
                raise RuntimeError('mode not confirmed by /state')
            if action == 'arm':
                rospy.wait_for_service(self.ns+'/cmd/arming', timeout=3.)
                arm = rospy.ServiceProxy(self.ns+'/cmd/arming', CommandBool)
                if not arm(value=True).success:
                    raise RuntimeError('arming rejected; inspect preflight checks in PX4 console')
                if not self.wait_state(lambda s: s.armed and s.mode == 'OFFBOARD'):
                    raise RuntimeError('armed OFFBOARD not confirmed')
            with self.lock:
                self.status = 'Armed OFFBOARD. Press T to take off.' if action == 'arm' else 'AUTO.LAND confirmed; wait until armed=False.'
        except Exception as exc:
            with self.lock:
                self.status = 'Request failed: '+str(exc)
        finally:
            with self.lock:
                self.busy = False

    def key(self, key):
        if key == '\x03':
            # Explicit process exit: PX4 offboard-loss settings determine aircraft behavior.
            return True
        key = key.lower()
        if key == 'o':
            self.request('arm')
            return False
        if key == 'g':
            with self.lock:
                self.hold()
            self.request('land')
            return False
        with self.lock:
            if key == 'q':
                if self.state.armed or self.busy or not self.fresh():
                    self.status = 'Exit blocked: press G, wait for fresh armed=False, then Q.'
                    return False
                return True
            if key == ' ':
                self.hold()
                self.status = 'Position hold requested.'
                return False
            if not self.flying():
                self.status = 'Movement requires armed OFFBOARD and fresh pose. Press O first.'
                return False
            if self.busy:
                return False
            if key in ('u', 'p'):
                self.start_roll(-1. if key == 'u' else 1.)
                return False
            if key not in 'twasdikjl':
                return False
            if self.roll:
                self.hold()
            p, actual = self.target.pose.position, self.pose.pose.position
            yaw = euler(self.target.pose.orientation)[2]
            if key == 't':
                p.z = self.home_z+self.a.takeoff_height
            elif key in ('j', 'l'):
                yaw += math.radians(5.)*(1 if key == 'j' else -1)
                self.set_orientation(self.target.pose.orientation, 0., yaw)
            else:
                # Translation is relative to ACTUAL heading, not Gazebo viewer orientation.
                heading = euler(self.pose.pose.orientation)[2]
                fwd = {'w': 1, 's': -1}.get(key, 0)*self.a.step
                left = {'a': 1, 'd': -1}.get(key, 0)*self.a.step
                dx = p.x + fwd*math.cos(heading)-left*math.sin(heading)-actual.x
                dy = p.y + fwd*math.sin(heading)+left*math.cos(heading)-actual.y
                scale = min(1., .6/max(math.hypot(dx, dy), 1e-9))
                p.x, p.y = actual.x+dx*scale, actual.y+dy*scale
                p.z += {'i': 1, 'k': -1}.get(key, 0)*self.a.step
                p.z = max(actual.z-.6, min(actual.z+.6, p.z))
            p.z = max(self.home_z, min(self.home_z+self.a.max_height, p.z))
            self.status = 'Position target updated; release keys to hold target.'
        return False

    def start_roll(self, sign):
        now = time.monotonic()
        if self.home_z is None or self.pose.pose.position.z-self.home_z < .7:
            self.status = 'Take off above 0.7 m before roll pulse.'
            return
        if now < self.roll_cooldown:
            return
        scaling = rospy.get_param(self.ns+'/setpoint_raw/thrust_scaling', None)
        if scaling is None or abs(float(scaling)-1.) > 1e-6:
            self.status = 'Roll requires MAVROS setpoint_raw/thrust_scaling=1.0 at startup.'
            return
        if self.att_pub.get_num_connections() == 0:
            self.status = 'No subscriber to setpoint_raw/attitude; check MAVROS plugin.'
            return
        self.hold()
        self.roll = sign*math.radians(self.a.roll_deg)
        self.roll_end = now+self.a.roll_duration
        self.roll_cooldown = self.roll_end+1.5
        self.status = 'Bounded roll pulse. SPACE returns to position hold.'

    def display(self):
        with self.lock:
            s = self.state
            lines = ['PX4 / Gazebo keyboard control (SITL)',
                     'O arm+OFFBOARD | T takeoff | WASD move | I/K up/down | J/L yaw',
                     'U/P left/right roll | SPACE hold | G land | Q exit after disarm',
                     'connected={} armed={} mode={} telemetry={}'.format(s.connected,s.armed,s.mode,'FRESH' if self.fresh() else 'STALE/WAITING')]
            if self.pose:
                p = self.pose.pose.position
                rpy = tuple(math.degrees(v) for v in euler(self.pose.pose.orientation))
                lines += ['MAVROS local ENU [m]: x={:.3f} y={:.3f} z={:.3f}'.format(p.x,p.y,p.z),
                          'Roll/Pitch/Yaw [deg]: {:.1f} / {:.1f} / {:.1f}'.format(*rpy)]
            if self.world_pose:
                p = self.world_pose.position
                lines += ['Gazebo world [m]: x={:.3f} y={:.3f} z={:.3f} ({})'.format(p.x,p.y,p.z,'fresh' if time.monotonic()-self.world_at<1 else 'STALE')]
            else:
                lines += ['Gazebo model {!r} not found; available: {}'.format(self.a.model,', '.join(self.models[:15]))]
            if self.target:
                p = self.target.pose.position
                lines += ['Local target [m]: {:.3f}, {:.3f}, {:.3f}'.format(p.x,p.y,p.z)]
            lines += [self.status]
        sys.stdout.write('\x1b[H\x1b[J'+'\n'.join(lines)+'\n')
        sys.stdout.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--model', default='iris', help='Exact Gazebo model instance name')
    parser.add_argument('--namespace', default='/mavros')
    parser.add_argument('--gazebo-topic', default='/gazebo/model_states')
    parser.add_argument('--step', type=float, default=.1, help='Position increment per key event (m)')
    parser.add_argument('--takeoff-height', type=float, default=1.2, help='Above initial local z (m)')
    parser.add_argument('--max-height', type=float, default=2., help='Maximum target above initial z (m)')
    parser.add_argument('--roll-deg', type=float, default=15., help='Roll pulse magnitude, 1..25 degrees')
    parser.add_argument('--roll-duration', type=float, default=.3, help='Pulse duration, 0.1..0.6 seconds')
    parser.add_argument('--hover-thrust', type=float, default=.5, help='Approximate normalized hover thrust for roll only')
    # ROS imports delayed so --help works without ROS and math can be unit-tested.
    argv = [s for s in sys.argv[1:] if ':=' not in s]
    a = parser.parse_args(argv)
    if not (0<a.step<=.3 and 0<a.takeoff_height<=a.max_height and
            1<=a.roll_deg<=25 and .1<=a.roll_duration<=.6 and .1<=a.hover_thrust<=.7):
        parser.error('Invalid step/height/roll/thrust range; see --help')
    if not sys.stdin.isatty():
        parser.error('Run directly in an interactive terminal, not a background roslaunch node.')
    global rospy, PoseStamped, AttitudeTarget, State, ModelStates, CommandBool, SetMode
    import rospy
    from geometry_msgs.msg import PoseStamped
    from mavros_msgs.msg import AttitudeTarget, State
    from gazebo_msgs.msg import ModelStates
    from mavros_msgs.srv import CommandBool, SetMode
    rospy.init_node('px4_keyboard_control', disable_signals=True)
    if not rospy.get_param('/use_sim_time', False):
        parser.error('This script is for Gazebo SITL; /use_sim_time must be true.')
    ctl = Controller(a)
    old = termios.tcgetattr(sys.stdin.fileno())
    try:
        tty.setraw(sys.stdin.fileno())
        # Preserve normal newline output while keeping key input unbuffered.
        attrs = termios.tcgetattr(sys.stdin.fileno())
        attrs[1] |= termios.OPOST | termios.ONLCR
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSANOW, attrs)
        next_ui = 0.
        while not rospy.is_shutdown() and not ctl.stop.is_set():
            if select.select([sys.stdin], [], [], .03)[0]:
                if ctl.key(sys.stdin.read(1)):
                    break
            if time.monotonic() >= next_ui:
                ctl.display()
                next_ui = time.monotonic()+.2
    finally:
        ctl.stop.set()
        ctl.publisher.join(timeout=1.)
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old)
        rospy.signal_shutdown('terminal controller stopped')
        print('\nController stopped. No in-flight disarm command was sent.')


if __name__ == '__main__':
    main()
