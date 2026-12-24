#!/usr/bin/python3
"""SITL operator panel; all vehicle setpoints remain owned by offboard_bridge."""
import copy
import math
import os
import sys
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
from tkinter import ttk

# The font preview needs only Tk; it never connects to ROS or controls a vehicle.
if not (__name__ == '__main__' and '--font-preview' in sys.argv):
    import rosgraph
    import rospy
    from geometry_msgs.msg import PoseStamped
    from mavros_msgs.msg import ExtendedState, ParamValue, PositionTarget, State
    from mavros_msgs.srv import CommandBool, ParamGet, ParamSet, SetMode
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Log
    from sensor_msgs.msg import Image
    from std_srvs.srv import SetBool, Trigger


class Cancelled(Exception):
    pass


class Mission:
    def __init__(self):
        self.lock = threading.RLock()
        self.rpc_lock = threading.Lock()
        self.generation = 0
        self.action = None
        self.busy = False
        self.invalid_clock = False
        self.last_clock = 0.0
        self.data, self.received = {}, {}
        self.stream_start = None
        self.home = self.last_goal = None
        self.status = '等待仿真就绪；点击“起飞”才会解锁。'
        self.warning = ''
        self.z = float(rospy.get_param('~takeoff_z', 1.2))
        if not math.isfinite(self.z):
            raise ValueError('takeoff_z must be finite')
        self.pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        for key, topic, kind in (
                ('state', '/mavros/state', State),
                ('extended', '/mavros/extended_state', ExtendedState),
                ('odom', '/ego_bridge/odom', Odometry),
                ('depth', '/ego_bridge/depth', Image),
                ('stream', '/mavros/setpoint_raw/local', PositionTarget)):
            rospy.Subscriber(topic, kind, lambda msg, key=key: self.update(key, msg), queue_size=1,
                             buff_size=8*1024*1024 if key == 'depth' else 65536)
        rospy.Subscriber('/ego_panel/goal', PoseStamped,
                         lambda msg: self.submit('goal', msg), queue_size=1)
        rospy.Subscriber('/rosout', Log, self.log_cb, queue_size=10)

    def update(self, key, msg):
        with self.lock:
            wall = time.monotonic()
            if key == 'stream':
                t = msg.header.stamp.to_sec()
                prev = self.data.get(key)
                if (prev is None or self.stream_start is None or
                        not 0 < t - prev.header.stamp.to_sec() <= 0.2 or
                        wall - self.received[key] > 0.5):
                    self.stream_start = t
            self.data[key], self.received[key] = msg, wall

    def log_cb(self, msg):
        if msg.name == '/ego_offboard_bridge' and msg.msg.startswith('HOLD:'):
            with self.lock:
                self.warning = msg.msg

    def fresh(self, key, wall_limit, sim_limit=None):
        msg = self.data.get(key)
        if msg is None or time.monotonic() - self.received[key] > wall_limit:
            return False
        if sim_limit is not None:
            t = msg.header.stamp.to_sec()
            return t > 0 and -0.05 <= rospy.Time.now().to_sec() - t <= sim_limit
        return True

    def problem(self):
        with self.lock:
            if self.invalid_clock:
                return '仿真时间已回退，请落地后重启整套流程。'
            if not self.fresh('state', 3) or not self.data['state'].connected:
                return '等待 MAVROS 连接和新状态。'
            if not self.fresh('odom', 0.5, 0.3):
                return '缺少新鲜位姿。'
            odom = self.data['odom']
            p, v = odom.pose.pose.position, odom.twist.twist.linear
            if odom.header.frame_id != 'map' or not all(math.isfinite(x) for x in (p.x, p.y, p.z, v.x, v.y, v.z)):
                return '位姿或速度无效，或坐标系不是 map。'
            if not self.fresh('depth', 0.75, 0.5):
                return '缺少与位姿配对的新鲜深度图。'
        return ''

    @staticmethod
    def require(condition, message):
        if not condition:
            raise RuntimeError(message)

    def check(self, token):
        with self.lock:
            if (token != self.generation or rospy.is_shutdown() or
                    (self.invalid_clock and self.action not in ('hold', 'land'))):
                raise Cancelled()

    def call(self, token, name, kind, **kwargs):
        # Serialize side effects so a cancelled takeoff cannot arm after a hold/land.
        with self.rpc_lock:
            self.check(token)
            rospy.wait_for_service(name, timeout=3.0)
            self.check(token)
            reply = rospy.ServiceProxy(name, kind)(**kwargs)
            self.require(getattr(reply, 'success', getattr(reply, 'mode_sent', True)),
                         name + ': ' + getattr(reply, 'message', '请求被拒绝，请查看 PX4 日志。'))
            self.check(token)
            return reply

    def wait(self, token, predicate, timeout, message, stable=0.0):
        with self.lock:
            self.status = message
        deadline, since = time.monotonic() + timeout, None
        while time.monotonic() < deadline:
            self.check(token)
            if predicate():
                if since is None:
                    since = (time.monotonic(), rospy.Time.now().to_sec())
                if min(time.monotonic() - since[0], rospy.Time.now().to_sec() - since[1]) >= stable:
                    return
            else:
                since = None
            time.sleep(0.05)
        raise RuntimeError(message + ' 超时。' + self.problem())

    def owners(self):
        pubs = dict(rosgraph.Master(rospy.get_name()).getSystemState()[0])
        self.require(set(pubs.get('/mavros/setpoint_raw/local', [])) == {'/ego_offboard_bridge'},
                     'raw/local 必须只有 ego_offboard_bridge 发布；请关闭旧控制程序。')
        for topic in ('setpoint_position/local', 'setpoint_velocity/cmd_vel',
                      'setpoint_velocity/cmd_vel_unstamped', 'setpoint_raw/attitude',
                      'setpoint_raw/global', 'setpoint_attitude/attitude',
                      'setpoint_attitude/cmd_vel', 'setpoint_attitude/thrust', 'setpoint_accel/accel'):
            self.require(not pubs.get('/mavros/' + topic), '另有控制源正在发布 /mavros/' + topic)
        self.require('/ego_planner_node' in pubs.get('/planning/bspline', []) and
                     '/traj_server' in pubs.get('/planning/pos_cmd', []), '规划器或轨迹服务器尚未启动。')

    def flying(self):
        with self.lock:
            return (self.fresh('state', 3) and self.data['state'].connected and
                    self.data['state'].armed and self.data['state'].mode == 'OFFBOARD')

    def settled(self):
        with self.lock:
            if self.problem() or not self.flying():
                return False
            odom = self.data['odom']
            v = odom.twist.twist.linear
            return abs(odom.pose.pose.position.z - self.z) <= 0.15 and math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z) < 0.15

    def pose_goal(self):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose = copy.deepcopy(self.data['odom'].pose.pose)
        goal.pose.position.z = self.z
        return goal

    def validate_goal(self, goal):
        self.require(goal is not None, '尚未保存该位置。')
        p = goal.pose.position
        self.require(goal.header.frame_id == 'map' and
                     all(math.isfinite(v) for v in (p.x, p.y, p.z)),
                     '目标必须是 map 坐标系中的有限坐标。')
        prefix = '/ego_planner_node/grid_map/'
        try:
            sx, sy, sz, ground, resolution = (
                float(rospy.get_param(prefix + key)) for key in
                ('map_size_x', 'map_size_y', 'map_size_z', 'ground_height', 'resolution'))
        except (KeyError, TypeError, ValueError):
            raise RuntimeError('未读到规划器地图范围，请先启动统一流程。')
        self.require(all(math.isfinite(v) for v in (sx, sy, sz, ground, resolution)) and
                     resolution > 0 and min(sx, sy, sz) > 2 * resolution, '规划器地图范围无效。')
        top = ground + sz
        self.require(-sx/2 + resolution <= p.x <= sx/2 - resolution and
                     -sy/2 + resolution <= p.y <= sy/2 - resolution and
                     ground + resolution <= p.z <= top - resolution,
                     '坐标超出规划地图或高度范围：X [{:.2f}, {:.2f}]，Y [{:.2f}, {:.2f}]，Z [{:.2f}, {:.2f}]。'.format(
                         -sx/2 + resolution, sx/2 - resolution, -sy/2 + resolution, sy/2 - resolution,
                         ground + resolution, top - resolution))

    def coordinate_goal(self, values):
        self.require(len(values) == 2, '每个点需要输入 X、Y 两个坐标。')
        try:
            x, y = (float(v) for v in values)
        except (TypeError, ValueError):
            raise RuntimeError('X、Y 必须填写数字，例如 0.0、-2.5。')
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = x, y, self.z
        goal.pose.orientation.w = 1.0
        self.validate_goal(goal)
        return goal

    def reached(self, goal):
        with self.lock:
            if not self.settled():
                return False
            p, target = self.data['odom'].pose.pose.position, goal.pose.position
            return math.sqrt(sum((getattr(p, axis) - getattr(target, axis))**2
                                 for axis in ('x', 'y', 'z'))) <= 0.20

    def go_to(self, token, goal, label):
        # EGO rejects very short paths; hold if already inside the arrival tolerance.
        tracking = not self.reached(goal)
        if tracking:
            self.send_goal(token, goal)
        else:
            self.call(token, '/ego_offboard_bridge/hold', Trigger)
        last_status = -math.inf
        def arrived():
            nonlocal last_status
            problem = self.problem()
            self.require(not problem, problem)
            self.require(self.flying(), '飞控已退出已解锁的 OFFBOARD 状态，任务已中止。')
            if tracking and time.monotonic() - last_status >= 0.25:
                self.call(token, '/ego_offboard_bridge/following_status', Trigger)
                last_status = time.monotonic()
            return self.reached(goal)
        self.wait(token, arrived, 120, '正在前往{} ({:.2f}, {:.2f}, {:.2f})，等待到达并稳定……'.format(
            label, goal.pose.position.x, goal.pose.position.y, self.z), stable=1.0)
        if tracking:
            self.call(token, '/ego_offboard_bridge/following_status', Trigger)
            self.call(token, '/ego_offboard_bridge/hold', Trigger)

    def coordinate_route(self, token, coordinates):
        self.require(len(coordinates) == 2, '需要填写起点和终点。')
        # Validate both points before enabling any movement.
        start, end = (self.coordinate_goal(values) for values in coordinates)
        self.require(self.settled(), '请先起飞并在目标高度稳定悬停，再执行坐标任务。' + self.problem())
        self.owners()
        self.check(token)
        rospy.wait_for_service('/ego_offboard_bridge/following_status', timeout=3.0)
        self.call(token, '/ego_offboard_bridge/hold', Trigger)
        self.go_to(token, start, '起点')
        with self.lock:
            self.check(token)
            self.home, self.last_goal = copy.deepcopy(start), copy.deepcopy(end)
        self.go_to(token, end, '终点')
        with self.lock:
            self.check(token)
            self.status = '已到达输入终点并悬停；可返回起点或再次执行坐标任务。'

    def require_grounded_sitl(self):
        self.require(rospy.get_param('/use_sim_time', False), '本面板仅用于当前 Gazebo SITL 仿真。')
        with self.lock:
            self.require(self.fresh('state', 3) and self.data['state'].connected and
                         not self.data['state'].armed,
                         '配置 OFFBOARD 前必须连接飞控并确认未解锁。')
            self.require(self.fresh('extended', 3) and
                         self.data['extended'].landed_state == ExtendedState.LANDED_STATE_ON_GROUND,
                         '配置 OFFBOARD 前必须确认已落地。')

    def prepare_offboard_rc_loss(self, token):
        # This SITL panel controls through MAVROS, not through QGC stick input.
        # Exempt only OFFBOARD from RC loss; retain all other exception bits and
        # PX4's independent offboard-setpoint-loss handling.
        self.require_grounded_sitl()
        param_id = 'COM_RCL_EXCEPT'
        current = int(self.call(token, '/mavros/param/get', ParamGet,
                                param_id=param_id).value.integer)
        self.require(0 <= current <= 31, 'COM_RCL_EXCEPT 返回了无效位掩码。')
        desired = current | (1 << 2)
        if current != desired:
            self.require_grounded_sitl()
            reply = self.call(token, '/mavros/param/set', ParamSet, param_id=param_id,
                              value=ParamValue(integer=desired, real=0.0))
            self.require(reply.value.integer == desired, 'COM_RCL_EXCEPT 写入值不匹配，取消起飞。')
        actual = int(self.call(token, '/mavros/param/get', ParamGet,
                               param_id=param_id).value.integer)
        self.require(actual == desired, 'COM_RCL_EXCEPT 回读不一致，取消起飞。')
        self.require_grounded_sitl()
        rospy.loginfo('SITL OFFBOARD RC-loss exception verified: COM_RCL_EXCEPT=%d', actual)
        return actual

    def takeoff(self, token):
        self.require(rospy.get_param('/use_sim_time', False), '本面板仅用于当前 Gazebo SITL 仿真。')
        self.wait(token, lambda: not self.problem(), 30, '等待定位、深度和飞控连接……')
        self.owners()
        with self.lock:
            self.require(not self.data['state'].armed, '已解锁；请悬停后点击目标，或先降落。')
            self.require(self.fresh('extended', 3) and
                         self.data['extended'].landed_state == ExtendedState.LANDED_STATE_ON_GROUND,
                         '尚未确认落地，不能执行起飞流程。')
            self.require(self.z - self.data['odom'].pose.pose.position.z > 0.3,
                         '起飞高度应至少高于当前地面位置 0.3 m。')
        self.prepare_offboard_rc_loss(token)
        self.call(token, '/ego_offboard_bridge/takeoff', Trigger)
        def stream_ready():
            with self.lock:
                return (not self.problem() and self.fresh('stream', 0.5, 0.2) and
                        self.stream_start is not None and
                        self.data['stream'].header.stamp.to_sec() - self.stream_start >= 2.0)
        self.wait(token, stream_ready, 10, '等待连续两秒控制设定值……')
        self.call(token, '/mavros/set_mode', SetMode, base_mode=0, custom_mode='OFFBOARD')
        self.wait(token, lambda: not self.problem() and self.data['state'].mode == 'OFFBOARD',
                  6, '等待 OFFBOARD 模式确认……')
        self.call(token, '/mavros/cmd/arming', CommandBool, value=True)
        self.wait(token, self.settled, 40, '起飞中，等待高度和速度稳定……', stable=1.0)
        with self.lock:
            self.home = self.pose_goal()
            self.last_goal = None
            self.warning = ''
            self.status = '起飞完成，已保存起飞位置。填写起点和终点 X/Y，点击“执行起点→终点”。'

    def send_goal(self, token, goal, remember=False):
        self.require(goal is not None, '尚未保存该位置。')
        goal = copy.deepcopy(goal)
        goal.pose.position.z = self.z
        self.validate_goal(goal)
        self.require(self.settled(), '请先在起飞高度稳定悬停；需要时点击“悬停”。' + self.problem())
        self.owners()
        self.require(self.pub.get_num_connections() > 0, '目标桥接节点尚未连接。')
        self.call(token, '/ego_offboard_bridge/follow', SetBool, data=True)
        # Keep publication ordered with cancellation and urgent operator actions.
        with self.lock:
            self.check(token)
            goal.header.stamp = rospy.Time.now()
            self.pub.publish(goal)
            if remember:
                self.last_goal = goal
            self.status = '目标已发送：({:.2f}, {:.2f}, {:.2f})；请观察实际飞行。'.format(
                goal.pose.position.x, goal.pose.position.y, self.z)
            self.warning = ''

    def execute(self, token, action, goal):
        if action == 'takeoff':
            self.takeoff(token)
        elif action == 'route':
            self.coordinate_route(token, goal)
        elif action in ('goal', 'home', 'repeat'):
            with self.lock:
                target = goal if action == 'goal' else copy.deepcopy(self.home if action == 'home' else self.last_goal)
            self.send_goal(token, target, remember=(action == 'goal'))
        elif action == 'save':
            self.require(self.settled(), '请先在起飞高度稳定悬停，再保存起点。')
            with self.lock:
                self.check(token)
                self.home = self.pose_goal()
                self.status = '已将当前位置保存为起点。'
        elif action == 'hold':
            self.call(token, '/ego_offboard_bridge/hold', Trigger)
            self.status = '已请求悬停；控制桥继续发送设定值。'
        elif action == 'land':
            self.require(self.fresh('state', 3) and self.data['state'].connected, '没有新鲜飞控状态。')
            # Landing must still be available if the planning/control bridge is unavailable.
            try:
                self.call(token, '/ego_offboard_bridge/hold', Trigger)
            except (rospy.ROSException, rospy.ServiceException, RuntimeError) as error:
                rospy.logwarn('Hold before landing failed: %s', error)
            self.call(token, '/mavros/set_mode', SetMode, base_mode=0, custom_mode='AUTO.LAND')
            self.wait(token, lambda: self.fresh('state', 3) and
                      (self.data['state'].mode == 'AUTO.LAND' or not self.data['state'].armed),
                      6, '等待降落模式确认……')
            self.status = '降落模式已确认；等待落地并自动上锁后再关闭启动终端。'

    def submit(self, action, goal=None):
        with self.lock:
            if self.invalid_clock and action not in ('hold', 'land'):
                self.status = '时间已回退，请重新启动仿真和本流程。'
                return
            if self.busy and action not in ('hold', 'land'):
                self.status = '正在执行操作；请等待，或点击悬停/降落中止。'
                return
            self.generation += 1
            token = self.generation
            self.action = action
            self.busy = True
        def run():
            try:
                self.check(token)
                self.execute(token, action, goal)
            except Cancelled:
                pass
            except Exception as error:
                with self.lock:
                    current = token == self.generation
                if current:
                    if self.flying():
                        try:
                            self.call(token, '/ego_offboard_bridge/hold', Trigger)
                        except Exception as hold_error:
                            rospy.logwarn('Hold after panel error failed: %s', hold_error)
                    with self.lock:
                        if token == self.generation:
                            self.status = '操作失败：' + str(error)
                    rospy.logerr('Panel action %s failed: %s', action, error)
            finally:
                with self.lock:
                    if token == self.generation:
                        self.busy = False
        threading.Thread(target=run, daemon=True).start()


def configure_panel_fonts(root):
    """Use a CJK family visible to this Tk, and report silent font fallback."""
    issues = []
    families = {name.casefold(): name for name in tkfont.families(root=root)}
    preferred = os.environ.get('EGO_PANEL_FONT', '').strip()
    candidates = (preferred, 'Noto Sans CJK SC', 'Source Han Sans SC',
                  'Source Han Sans CN', 'WenQuanYi Micro Hei', 'WenQuanYi Zen Hei',
                  'Microsoft YaHei', 'PingFang SC', 'SimHei')
    family = next((families[name.casefold()] for name in candidates
                   if name and name.casefold() in families), None)
    if preferred and preferred.casefold() not in families:
        issues.append('Requested font is unavailable to Tk: ' + preferred)
    if family is None:
        family = tkfont.Font(root=root, name='TkDefaultFont', exists=True).actual('family')
        issues.append('No preferred CJK font found. On Ubuntu run: '
                      'sudo apt install fonts-noto-cjk; fc-cache -f; then restart the panel.')
    try:
        size = int(os.environ.get('EGO_PANEL_FONT_SIZE', '12'))
        if not 9 <= size <= 24:
            raise ValueError
    except ValueError:
        size = 12
        issues.append('EGO_PANEL_FONT_SIZE must be an integer from 9 to 24; using 12 pt.')

    # Create private named fonts instead of changing system fonts that Tk may reset.
    # Keep Python references alive for the full lifetime of the window.
    body = tkfont.Font(root=root, family=family, size=size, weight='normal')
    heading = tkfont.Font(root=root, family=family, size=size, weight='bold')
    root._panel_fonts = (body, heading)
    root.option_add('*Font', str(body))
    style = ttk.Style(root)
    if 'clam' in style.theme_names():
        style.theme_use('clam')
    style.configure('.', font=str(body))
    style.configure('TLabel', font=str(body))
    style.configure('TButton', font=str(body), padding=(10, 7))
    style.configure('TEntry', font=str(body), padding=4)
    style.configure('TLabelframe.Label', font=str(heading))

    window_system = str(root.tk.call('tk', 'windowingsystem'))
    try:
        backend = str(root.tk.call('tk::pkgconfig', 'get', 'fontsystem'))
    except tk.TclError:
        backend = 'unknown'
    if window_system == 'x11' and backend != 'xft':
        issues.append('Xft font rendering is not confirmed (fontsystem={}). '
                      'On Ubuntu/ROS Noetic install python3-tk and run this file '
                      'with /usr/bin/python3; changing the font name alone may not help.'.format(backend))
    chinese = str(root.tk.call('font', 'actual', str(body), '-family', '--', '起'))
    latin = str(root.tk.call('font', 'actual', str(body), '-family', '--', 'A'))
    if chinese.casefold() != family.casefold():
        issues.append('Chinese glyph fallback: requested {}, actual {}.'.format(family, chinese))
    report = ('[panel-font] Python={} | Tk={} | window={} | fontsystem={} | '
              'requested={} {}pt | Chinese={} | Latin={} | scaling={:.3f}').format(
                  sys.executable, root.tk.call('package', 'provide', 'Tk'),
                  window_system, backend, family, size, chinese, latin,
                  float(root.tk.call('tk', 'scaling')))
    return body, report, issues


def font_preview():
    """Check the rendering without ROS, Gazebo, or any control callbacks."""
    root = tk.Tk()
    root.title('EGO 字体检查 / Font preview')
    font, report, issues = configure_panel_fonts(root)
    print(report, flush=True)
    for issue in issues:
        print('[panel-font] WARNING: ' + issue, flush=True)
    frame = ttk.Frame(root, padding=18)
    frame.pack(fill='both', expand=True)
    ttk.Label(frame, text='中文字体检查：起飞、悬停、降落、起点、终点',
              wraplength=700).pack(anchor='w', pady=8)
    ttk.Label(frame, text='模式：OFFBOARD    解锁：True\n'
              'map 位置：x=-0.02  y=-0.03  z=1.20\n定位、深度和连接正常').pack(anchor='w')
    group = ttk.LabelFrame(frame, text='map 坐标 / 米；两点高度 Z = 1.20 m', padding=10)
    group.pack(fill='x', pady=10)
    entry = ttk.Entry(group, font=font, width=30)
    entry.insert(0, '起点 X=0.00，Y=-2.50')
    entry.pack(fill='x')
    ttk.Button(frame, text='执行起点 → 终点（仅显示示例）').pack(fill='x', pady=6)
    ttk.Label(frame, text='若仍有断笔或方框，请查看终端的 [panel-font] 输出。',
              wraplength=700).pack(anchor='w', pady=8)
    ttk.Button(frame, text='关闭检查窗口', command=root.destroy).pack(fill='x')
    root.mainloop()


def run_gui(mission):
    root = tk.Tk()
    root.title('EGO 静态避障控制 — Gazebo SITL')
    ui_font, font_report, font_issues = configure_panel_fonts(root)
    rospy.loginfo(font_report)
    for issue in font_issues:
        rospy.logwarn('[panel-font] ' + issue)
    root.minsize(720, 580)

    frame = ttk.Frame(root, padding=15)
    frame.pack(fill='both', expand=True)
    telemetry, status, warning = tk.StringVar(), tk.StringVar(), tk.StringVar()
    ttk.Label(frame, text='起飞 → 输入起点和终点 → 执行起点→终点 → 降落', wraplength=560).pack(anchor='w')
    ttk.Label(frame, textvariable=telemetry).pack(anchor='w', pady=10)
    coordinates = ttk.LabelFrame(frame, text='map 坐标 / 米；两点高度 Z = {:.2f} m'.format(mission.z), padding=8)
    coordinates.pack(fill='x', pady=5)
    fields = [[tk.StringVar(), tk.StringVar()], [tk.StringVar(), tk.StringVar()]]
    for col, label in enumerate(('位置', 'X', 'Y')):
        ttk.Label(coordinates, text=label).grid(row=0, column=col, padx=5)
    for row, label in enumerate(('起点', '终点')):
        ttk.Label(coordinates, text=label).grid(row=row+1, column=0, padx=5, pady=4)
        for col, variable in enumerate(fields[row]):
            ttk.Entry(coordinates, textvariable=variable, width=12, font=ui_font).grid(row=row+1, column=col+1, padx=5, pady=4)
    def fill_start():
        with mission.lock:
            if not mission.fresh('odom', 0.5, 0.3):
                mission.status = '尚无新鲜位姿，不能填入当前位置。'
                return
            p = mission.data['odom'].pose.pose.position
            fields[0][0].set('{:.3f}'.format(p.x))
            fields[0][1].set('{:.3f}'.format(p.y))
    ttk.Button(coordinates, text='当前位置填入起点', command=fill_start).grid(row=1, column=3, padx=5)
    ttk.Button(frame, text='执行起点→终点', command=lambda: mission.submit(
        'route', tuple(tuple(value.get() for value in row) for row in fields))).pack(fill='x', pady=5)
    buttons = ttk.Frame(frame)
    buttons.pack(fill='x')
    for i, (label, action) in enumerate((('起飞并保存起点', 'takeoff'), ('保存当前位置为起点', 'save'),
                                        ('返回起点', 'home'), ('重复上次终点', 'repeat'),
                                        ('悬停 / 中止操作', 'hold'), ('降落', 'land'))):
        ttk.Button(buttons, text=label, command=lambda a=action: mission.submit(a)).grid(
            row=i//2, column=i % 2, padx=4, pady=5, sticky='ew')
    buttons.columnconfigure(0, weight=1)
    buttons.columnconfigure(1, weight=1)
    ttk.Label(frame, textvariable=status, wraplength=560).pack(anchor='w', pady=10)
    ttk.Label(frame, textvariable=warning, wraplength=560, foreground='#a04800').pack(anchor='w')
    ttk.Label(frame, text='坐标任务先到起点，再到终点；任务中可点击悬停/降落中止。\n起点/终点仅保存在本次运行中。关闭启动终端前先落地上锁。', wraplength=560).pack(anchor='w', pady=8)
    def refresh():
        if rospy.is_shutdown():
            root.destroy()
            return
        with mission.lock:
            now = rospy.Time.now().to_sec()
            if now < mission.last_clock:
                mission.invalid_clock = True
                mission.generation += 1
                mission.busy = False
                mission.home = mission.last_goal = None
                mission.status = '仿真时间回退，保存的位置已清除；请重启整套流程。'
            mission.last_clock = now
            state, odom = mission.data.get('state'), mission.data.get('odom')
            text = '飞控：等待连接' if state is None else '模式：{}    解锁：{}'.format(state.mode, state.armed)
            if odom is not None:
                p = odom.pose.pose.position
                text += '\nmap 位置：x={:.2f}  y={:.2f}  z={:.2f}'.format(p.x, p.y, p.z)
            text += '\n' + (mission.problem() or '定位、深度和连接正常')
            telemetry.set(text)
            status.set(mission.status)
            warning.set(mission.warning)
        root.after(200, refresh)
    def close():
        with mission.lock:
            if mission.busy or not mission.fresh('state', 3) or mission.data['state'].armed:
                mission.status = '请先降落，确认已上锁，再关闭面板。'
                return
        root.destroy()
    root.protocol('WM_DELETE_WINDOW', close)
    refresh()
    root.mainloop()
    rospy.signal_shutdown('Operator panel closed')


if __name__ == '__main__':
    if '--font-preview' in sys.argv:
        font_preview()
    else:
        rospy.init_node('ego_mission_panel')
        run_gui(Mission())
