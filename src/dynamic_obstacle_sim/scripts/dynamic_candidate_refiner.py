#!/usr/bin/env python3
"""Snapshot B-spline planning; explicit short permits gate optional SITL execution."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('MKL_NUM_THREADS', '1')
from dynamic_obstacle_sim.wall_timer import WallTimer
from dynamic_obstacle_sim.latest_worker import LatestWorker
import json
import copy
from contextlib import contextmanager
import threading
import uuid
import time

import numpy as np
import rospy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String, Int64
from ego_planner.msg import Bspline, CandidateExecutionPermit
from plan_env.msg import VoxelMap
from dynamic_obstacle_sim.msg import ObstaclePredictionArray, CandidateReport
from dynamic_obstacle_sim.static_free_space import require_scene_coverage
from dynamic_obstacle_sim.collision_monitor import Monitor, Spline, assess, prediction_data, xyz, validate_prediction, observation_age_limit
from dynamic_obstacle_sim.candidate_refiner import Refiner, span_matrices
from dynamic_obstacle_sim.static_free_space import FreeGrid, require_raw_depth, STATIC_POLICY
from dynamic_obstacle_sim.truth_input import TruthGuard
from dynamic_obstacle_sim.shadow_source import SourceSession, observed_goal, prepare_source, channel_details, source_clock_state
from dynamic_obstacle_sim.stage_timing import STAGES, measured, TimedRLock, timed_callback
from dynamic_obstacle_sim.execution_slot import SlotTracker, slot_continuous
from dynamic_obstacle_sim.rolling_reference import StateEstimator
from dynamic_obstacle_sim.prediction_geometry import cover_execution, submission_change
from dynamic_obstacle_sim.candidate_fallback import fallback, window_spans, continuation, BackupManager


def spline_message(spline, candidate_id):
    msg = Bspline()
    msg.order, msg.traj_id = spline.p, candidate_id
    msg.start_time = rospy.Time.from_sec(spline.start)
    msg.knots = spline.u.tolist()
    msg.pos_pts = [Point(*map(float, row)) for row in spline.points]
    return msg


def report_message(result, now, source_id, candidate_id, prediction_stamp, frame='map'):
    msg = CandidateReport()
    msg.header.frame_id, msg.header.stamp = frame, rospy.Time.from_sec(now)
    msg.status, msg.reason = result['status'], result['reason']
    msg.source_traj_id, msg.candidate_traj_id = source_id, candidate_id
    msg.candidate_generated = result.get('candidate') is not None
    msg.dynamic_verified = msg.candidate_generated and result.get('dynamic_verified', False)
    msg.static_verified = msg.candidate_generated and result.get('static_verified', False)
    msg.execution_authorized = result.get('execution_authorized',False)
    msg.map_id, msg.map_revision = result.get('map_id', ''), result.get('map_revision', 0)
    msg.map_stamp = rospy.Time.from_sec(result.get('map_stamp', 0.))
    msg.static_reason, msg.corridor_count = result.get('static_reason', ''), result.get('corridor_count', 0)
    msg.prediction_stamp = rospy.Time.from_sec(prediction_stamp)
    candidate = result.get('candidate')
    msg.candidate_start = rospy.Time.from_sec(candidate.start if candidate else 0.)
    msg.candidate_end = rospy.Time.from_sec(candidate.end if candidate else 0.)
    for key in ('baseline_clearance', 'clearance_lower_bound', 'speed_bound', 'acceleration_bound', 'endpoint_error'):
        setattr(msg, key, result.get(key, float('nan')))
    msg.processing_ms, msg.qp_count = result.get('processing_ms', 0.), result.get('qp_count', 0)
    msg.qp_status = result.get('attempts', [])
    return msg


def solve_details(result, source, prediction, grid, now, published_at, refiner):
    """Keep the exact solver inputs; display samples cannot reproduce failed QPs."""
    def curve(s):
        return None if s is None else dict(order=s.p,knots=s.u.tolist(),points=s.points.tolist(),start=s.start,id=s.traj_id)
    def clean(value):
        if isinstance(value,np.ndarray): return clean(value.tolist())
        if isinstance(value,dict): return {k:clean(v) for k,v in value.items()}
        if isinstance(value,(list,tuple)): return [clean(v) for v in value]
        if isinstance(value,(float,np.floating)): return float(value) if np.isfinite(value) else None
        if isinstance(value,np.integer): return int(value)
        if isinstance(value,np.bool_): return bool(value)
        return value
    return json.dumps(clean(dict(evaluation_time=now,publication_time=published_at,
        published=result.get('candidate') is not None,status=result['status'],reason=result['reason'],
        source=curve(source),reference=curve(result.get('reference')),candidate=curve(result.get('candidate')),
        candidate_id=result.get('candidate_id',-1), baseline_status=result.get('baseline_status'),
        dynamic_report=result.get('dynamic_report'),
        static_verified=result.get('static_verified',False),
        dynamic_verified=result.get('dynamic_verified',False),
        prediction=prediction,map_id=grid.map_id if grid else None,map_revision=grid.revision if grid else None,
        map_stamp=grid.stamp if grid else None,
        static_policy=STATIC_POLICY,static_conflict=result.get('static_conflict'),
        backup_preparation_ms=result.get('backup_preparation_ms',0.),
        obstacle_geometry='world_aabb',
        map_scene_session=getattr(grid,'scene_session',None),
        map_scene_sequence=getattr(grid,'scene_sequence',None),
        removed_object_ids=getattr(grid,'removed_object_ids',()),
        endpoint_clearance=result.get('endpoint_clearance'),qp_status=result.get('attempts',[]),
        publication_check=result.get('publication_check'),processing_ms=result.get('processing_ms'),
        cycle_cpu_ms=result.get('cycle_cpu_ms'),
        qp_build_ms=result.get('timing_ms',{}).get('qp_build',0.),
        osqp_solve_ms=result.get('timing_ms',{}).get('osqp_solve',0.),
        osqp_iters=[int(c.get('osqp_iters',0)) for c in result.get('solver_calls',[])],
        warm_x_used=[bool(c.get('warm_x_used',False)) for c in result.get('solver_calls',[])],
        solver_processing_ms=result.get('solver_processing_ms'),
        timing_ms=result.get('timing_ms',{}), endpoint_policy=result.get('endpoint_policy','rolling_goal_start_c2'),
        solver_status=result.get('solver_status'),solver_converged=result.get('solver_converged'),
        state=result.get('state'),previous=curve(result.get('input_previous')),goal=result.get('input_goal'),
        continuation_lookahead=result.get('continuation_lookahead'),
        planning_reserve_m=result.get('planning_reserve_m'),prediction_shift_m=result.get('prediction_shift_m'),
        seed_schedule=result.get('seed_schedule'),safety_record=result.get('safety_record'),
        handover=result.get('handover'),primary_reason=result.get('primary_reason'),
        fallback_ms=result.get('fallback_ms',0.),
        timing_executed={k:v>0 and (k!='submission_recheck' or result.get('submission_checked',False))
                         for k,v in result.get('timing_ms',{}).items()},
        moving_without_internal_stop=result.get('moving_without_internal_stop',False),goal_hold=result.get('goal_hold',False),
        solve_baseline_clearance=result.get('solve_baseline_clearance'),
        solve_baseline_status=result.get('solve_baseline_status'),source_maintenance_ms=result.get('source_maintenance_ms',0.),
        phase_trace=result.get('phase_trace',[]),solver_calls=result.get('solver_calls',[]),
        reference_projection=result.get('reference_projection'),
        tracking_reference=result.get('tracking_reference'),tracking_governor=result.get('tracking_governor'),
        activation_wait=result.get('activation_wait'),
        submission_recheck_attempts=result.get('submission_recheck_attempts'),
        submission_history=result.get('submission_history'),backup_decision=result.get('backup_decision'),
        control_test_verification=result.get('control_test_verification'),
        failure_location=result.get('failure_location'),failure_phase=result.get('failure_phase'),budget_exit_phase=result.get('budget_exit_phase'),
        first_failure=result.get('first_failure'),release_sequence=result.get('release_sequence'),
        planner_session=result.get('planner_session'),clock_epoch=result.get('clock_epoch'),
        settings={k:getattr(refiner,k) for k in ('radius','margin','max_speed','max_acc','displacement','lead',
                  'horizon','max_age','budget','require_static','static_margin','max_map_age','frame')},
        execution_authorized=result.get('execution_authorized',False))),allow_nan=False)


def markers(result, stamp, frame='map'):
    clear = Marker(); clear.action = Marker.DELETEALL
    out = [clear]
    for index, key in enumerate(('reference', 'candidate')):
        s = result.get(key)
        if s is None:
            continue
        m = Marker()
        m.header.frame_id, m.header.stamp = frame, rospy.Time.from_sec(stamp)
        m.ns, m.id, m.type, m.action = key, index, Marker.LINE_STRIP, Marker.ADD
        # Keep the orange source visible underneath an unchanged cyan candidate.
        m.pose.orientation.w = 1.; m.scale.x = .08 if index == 0 else .035
        m.color.r, m.color.g, m.color.b, m.color.a = ((1., .6, .1, .8) if index == 0 else (.1, .8, 1., 1.))
        m.points = [Point(*map(float, s.evaluate(t))) for t in np.linspace(s.start, s.end, 100)]
        m.lifetime = rospy.Duration(1.2)
        out.append(m)
    return MarkerArray(markers=out)


def verified_markers(result, source, stamp, frame):
    """Keep one explicitly historical pair, sampled from the actual matching splines."""
    out = markers(dict(reference=source, candidate=result['candidate']), stamp, frame)
    for m in out.markers:
        m.lifetime = rospy.Duration(0.)
    label = Marker()
    label.header.frame_id, label.header.stamp = frame, rospy.Time.from_sec(stamp)
    label.ns, label.id, label.type, label.action = 'snapshot_label', 2, Marker.TEXT_VIEW_FACING, Marker.ADD
    label.pose.position = Point(*map(float, source.evaluate(source.start)+np.array([0.,0.,.65])))
    label.pose.orientation.w = 1.; label.scale.z = .14
    label.color.r = label.color.g = label.color.b = label.color.a = 1.
    label.text = 'Historical shadow pair | t=%.3f\n%s\nEGO source: orange | Candidate: cyan' % (stamp,result['status'])
    out.markers.append(label)
    return out


def live_markers(result, source, stamp, frame, session, goal, candidate_id):
    """Display this attempt, including the complete source when refinement is rejected."""
    candidate = result.get('candidate')
    out = markers(dict(reference=source, candidate=candidate), stamp, frame)
    curves = {m.ns:m for m in out.markers if m.action == Marker.ADD}
    lines = ['SHADOW | episode=%s | t=%.3f' % (session[0] if session else '-',stamp),
             'source=%s | candidate=%s' % (source.traj_id if source else '-',candidate_id if candidate else 'NONE'),
             result['status'], result['reason']]
    for key,spline in (('reference',source),('candidate',candidate)):
        if spline is None: continue
        points = np.array([xyz(p) for p in curves[key].points])
        length = np.linalg.norm(np.diff(points,axis=0),axis=1).sum()
        lines.append('%s: length~%.2f m | %.2f s' % ('source' if key=='reference' else key,length,spline.end-spline.start))
    if result['status'] == 'UNCHANGED_CANDIDATE': lines.append('Candidate overlaps source window')
    elif candidate is None: lines.append('No accepted candidate in this attempt')
    if candidate is not None:
        points = Marker(); points.header = curves['candidate'].header
        points.ns,points.id,points.type,points.action = 'candidate_samples',2,Marker.SPHERE_LIST,Marker.ADD
        points.pose.orientation.w = 1.; points.scale.x = points.scale.y = points.scale.z = .07
        points.color = curves['candidate'].color
        points.points = curves['candidate'].points[::5]+curves['candidate'].points[-1:]
        points.lifetime = rospy.Duration(1.2);out.markers.append(points)
    anchor = source.evaluate(source.start) if source else np.array([0.,0.,1.2])
    for name,position,color,size in (
            ('source_end',source.evaluate(source.end) if source else None,(1.,.6,.1),.10),
            ('requested_goal',goal,(1.,.2,.8),.18)):
        if position is None: continue
        point = Marker();point.header.frame_id,point.header.stamp = frame,rospy.Time.from_sec(stamp)
        point.ns,point.id,point.type,point.action = name,3 if name=='source_end' else 4,Marker.SPHERE,Marker.ADD
        point.pose.position = Point(*map(float,position));point.pose.orientation.w = 1.
        point.scale.x = point.scale.y = point.scale.z = size
        point.color.r,point.color.g,point.color.b = color;point.color.a = 1.
        point.lifetime = rospy.Duration(1.2);out.markers.append(point)
    label = Marker();label.header.frame_id,label.header.stamp = frame,rospy.Time.from_sec(stamp)
    label.ns,label.id,label.type,label.action = 'live_status',5,Marker.TEXT_VIEW_FACING,Marker.ADD
    label.pose.position = Point(*map(float,anchor+np.array([.6,0.,.9])))
    label.pose.orientation.w = 1.;label.scale.z = .11
    label.color.r,label.color.g,label.color.b,label.color.a = ((1.,.35,.3,1.) if candidate is None else (.9,1.,.9,1.))
    label.text = '\n'.join(lines);label.lifetime = rospy.Duration(1.2);out.markers.append(label)
    return out


class Node:
    manage_source = False
    frame = 'map'
    truth_guard = None
    cancel_pub = None
    prediction_token = 0
    map_pending = False

    def __init__(self):
        self.performance_trace=bool(rospy.get_param('~performance_trace',True))
        self.lock = TimedRLock() if self.performance_trace else threading.RLock()
        self.planner_session=uuid.uuid4().hex
        self.clock_epoch=0
        self.committed_start=None
        self.pending_odom=None
        self._short_segment_strikes=0
        self.frame = rospy.get_param('~planning_frame', 'map')
        mode = rospy.get_param('~geometry_source', 'mavros')
        if mode not in ('mavros', 'gazebo_truth') or (mode == 'gazebo_truth' and self.frame != 'sim_world'):
            raise ValueError('invalid_geometry_source_or_frame')
        self.truth_guard = TruthGuard() if mode == 'gazebo_truth' else None
        self.cache = Monitor()
        defaults = dict(robot_radius=.4, margin=.1, max_speed=1., max_acc=1.,
                        max_displacement=2., lead=.1, horizon=3., max_age=.2, budget=.075,
                        static_margin=.1, max_map_age=1.)
        self.require_static = bool(rospy.get_param('~require_static', True))
        self.manage_source = bool(rospy.get_param('~manage_shadow_source', False))
        self.refiner = Refiner(require_static=self.require_static, planning_frame=self.frame,
                               feasible_reference=bool(rospy.get_param('~feasible_reference',False)),
                               **{k: float(rospy.get_param('~'+k, v)) for k, v in defaults.items()})
        z_min_p = rospy.get_param('~z_min', None)
        z_max_p = rospy.get_param('~z_max', None)
        if z_min_p is not None and z_max_p is not None:
            self.refiner.z_bounds = (float(z_min_p), float(z_max_p))
        self.refiner.trace_enabled=self.performance_trace
        # Pre-warm fixed-knot QP caches before takeoff so the first live conflict
        # cycle never pays cold matrix/SVD/inverse setup inside the 65 ms budget.
        try:
            from dynamic_obstacle_sim.candidate_refiner import (
                fixed_qp_matrices, qp_structure, jerk_coordinates, static_qp_base, relative_spans_packed,
            )
            from dynamic_obstacle_sim.rolling_reference import template
            _warm_spans = int(round(self.refiner.horizon / .1))
            _warm_knots = tuple(float(k) * .1 for k in range(-3, _warm_spans + 4))
            fixed_qp_matrices(_warm_knots)
            qp_structure(_warm_knots, False)
            qp_structure(_warm_knots, True)
            jerk_coordinates(_warm_knots)
            static_qp_base(_warm_knots, False, True)
            static_qp_base(_warm_knots, True, True)
            static_qp_base(_warm_knots, False, False)
            relative_spans_packed(_warm_knots, ())
            template(float(self.refiner.horizon))
        except Exception:
            pass
        self.refiner.forward_multi = rospy.get_param('~forward_multi', False)
        self.refiner.known_braking = rospy.get_param('~known_braking', False)
        self.expiry_refresh = rospy.get_param('~expiry_refresh', False)
        self.use_view_yaw = rospy.get_param('~use_view_yaw', False)
        self.refiner.cautious_crossing = rospy.get_param('~cautious_crossing', False)
        self.refiner.active_set_qp = rospy.get_param('~active_set_qp', False)
        if self.refiner.active_set_qp:
            from dynamic_obstacle_sim.candidate_refiner import solve_active_set
            from scipy import sparse
            probe = solve_active_set(sparse.eye(90), np.zeros(90), sparse.eye(90),
                                     -np.ones(90), np.ones(90), .012)
            if probe.info.status_val != 1:
                raise RuntimeError('active_set_startup_self_test_failed')
        self.refiner.tracking_mode=rospy.get_param('~tracking_mode','off')
        if self.refiner.tracking_mode not in ('off','controller_test','governed'):
            raise ValueError('invalid_tracking_mode')
        if self.refiner.tracking_mode=='controller_test' and not rospy.get_param('/use_sim_time',False):
            raise ValueError('controller_test_requires_simulation_clock')
        limits = {}
        if rospy.get_param('~high_speed_sitl', False) is True:
            if not (rospy.get_param('/use_sim_time',False) and self.refiner.z_bounds
                    and self.refiner.tracking_mode=='governed'
                    and self.refiner.max_speed==1.5 and self.refiner.max_acc==2.):
                raise ValueError('invalid_high_speed_sitl')
            limits = dict(nominal_speed=1.5, nominal_acc=2., nominal_jerk=6.)
            self.refiner.max_acc_z = 1.
        for key in ('nominal_speed','nominal_acc','nominal_jerk'):
            value=float(rospy.get_param('~'+key,.2))
            if not 0<value<=limits.get(key,1.):raise ValueError('invalid_'+key)
            setattr(self.refiner,key,value)
        self.tracking_scale_cap=float(rospy.get_param('~tracking_scale_cap',1.))
        if not 0<self.tracking_scale_cap<=1.:raise ValueError('invalid_tracking_scale_cap')
        self.tracking_handover_pos_bound=float(rospy.get_param('~tracking_handover_pos_bound',.05))
        if not 0<self.tracking_handover_pos_bound<=.10:raise ValueError('invalid_tracking_handover_pos_bound')
        cpu_aff=str(rospy.get_param('~cpu_affinity','')).strip()
        if cpu_aff:
            try:
                cores={int(x) for x in cpu_aff.split(',') if x.strip()}
                if cores:
                    os.sched_setaffinity(0, cores)
            except (ValueError, OSError):
                pass
        self._governor_kwargs=dict(
            warning_pos=float(rospy.get_param('~tracking_warning_pos',.02)),
            recovery_pos=float(rospy.get_param('~tracking_recovery_pos',.03)),
            warning_vel=float(rospy.get_param('~tracking_warning_vel',.04)),
            recovery_vel=float(rospy.get_param('~tracking_recovery_vel',.07)),
            recovery_acc=float(rospy.get_param('~tracking_recovery_acc',.15)))
        from dynamic_obstacle_sim.tracking_reference import TrackingGovernor
        self.tracking_governor=TrackingGovernor(**self._governor_kwargs)
        self.grid, self.grid_error, self.grid_token = None, 'no_static_map', 0
        self.map_key = None
        self.map_pending=False
        self.map_ready=threading.Event()
        self.map_ready.set()
        self.aligned = bool(rospy.get_param('~alignment_confirmed', False))
        self.revision, self.next_id = 0, 0
        self.prediction_token = 0
        self.goal_epoch=0
        self.estimator=StateEstimator()
        self.last_candidate=None
        self.executor_state=None
        self.last_confirmed_executor=None
        self.issued=[]
        self.execution_enabled=bool(rospy.get_param('~execution_enabled',False))
        self.cycle_period=float(getattr(self.refiner,'lead',.1))
        # The spatial tracking-tube handover was explored in short SITL, but
        # has not passed goal-arrival and long-run safety acceptance yet.
        self.tracking_tube_handover=bool(rospy.get_param('~tracking_tube_handover',False))
        self.finalize_reserve=float(rospy.get_param('~finalize_reserve',.01))
        self.commit_reserve=float(rospy.get_param('~commit_reserve',.015))
        if not (0<self.cycle_period<=1. and 0<=self.finalize_reserve<self.cycle_period
                and 0<=self.commit_reserve<self.cycle_period):
            raise ValueError('invalid_cycle_reserves')
        self.slots=SlotTracker(period=self.cycle_period,max_lateness=.05,min_lead=.02)
        self.slot_events=[]
        self.last_target=None
        self.chain_broken_reason=None
        self.backup_ms=0.
        self.continuation_ms=0.
        self.backups=None
        if self.execution_enabled and self.refiner.feasible_reference:
            raise ValueError('feasible_reference_requires_shadow_acceptance')
        if self.execution_enabled and (self.frame!='map' or not self.manage_source or not self.require_static):
            raise ValueError('execution_requires_map_frame_moving_source_and_static_checks')
        self.permit_pub=rospy.Publisher('~execution_permit',CandidateExecutionPermit,queue_size=4)
        self.event_pub=rospy.Publisher('~submission_events',String,queue_size=10)
        self.bridge_sub=rospy.Subscriber('/ego_offboard_bridge/status',String,self.bridge_status,queue_size=1)
        self.pending_prediction=None
        self.session = self.last_index = None
        if self.manage_source:
            from nav_msgs.msg import Odometry, Path
            self.source = SourceSession()
            self.goal = self.odom = None
            self.last_refine = 0.
            self.source_pub = rospy.Publisher('~source_trajectory', Bspline, queue_size=1)
            self.source_report = rospy.Publisher('~source_report', String, queue_size=1, latch=True)
            self.request_pub = rospy.Publisher('/ego_shadow/planner_waypoints', Path, queue_size=1)
            self.goal_sub = rospy.Subscriber('/ego_shadow/waypoints', Path, self.goal_received, queue_size=1)
            self.odom_sub = rospy.Subscriber(rospy.get_param('~odom_topic', '/ego_bridge/odom'), Odometry, self.odom_received, queue_size=1)
        if self.truth_guard is not None:
            self.truth_sub = rospy.Subscriber('/ego_truth/status', String, self.truth_status, queue_size=1)
        self.trajectory_pub = rospy.Publisher('~trajectory', Bspline, queue_size=1)
        # Exclusive ID watermark also rejects revoked messages arriving after the cancellation.
        self.cancel_pub = rospy.Publisher('~cancel_before_id', Int64, queue_size=1, latch=True)
        self.cancel_candidate_pub=rospy.Publisher('~cancel_candidate_id',Int64,queue_size=32)
        self.report_pub = rospy.Publisher('~report', CandidateReport, queue_size=1)
        self.details_pub = rospy.Publisher('~solve_details', String, queue_size=1)
        self.marker_pub = rospy.Publisher('~markers', MarkerArray, queue_size=1)
        self.verified_marker_pub = rospy.Publisher('~last_verified_markers', MarkerArray, queue_size=1, latch=True)
        self.trajectory_sub = rospy.Subscriber(rospy.get_param('~trajectory_topic', '/planning/bspline'),
                                               Bspline, self.trajectory, queue_size=1)
        self.prediction_sub = rospy.Subscriber(rospy.get_param('~prediction_topic', '/dynamic_obstacles/predictions'),
                                               ObstaclePredictionArray, self.prediction, queue_size=1)
        self.async_workers=bool(rospy.get_param('~async_workers',False))
        self.compact_map=bool(rospy.get_param('~compact_map',False))
        self.diagnostics_worker=None
        self.map_receipt=0
        if self.async_workers:
            self.map_worker=LatestWorker(lambda item:self.map(*item),self.background_error,'map_prepare')
            self.diagnostics_worker=LatestWorker(self.publish_diagnostics,
                lambda error:rospy.logerr_throttle(1,'Diagnostic worker failed: %s',str(error)),'planner_diagnostics')
            rospy.on_shutdown(self.map_worker.shutdown);rospy.on_shutdown(self.diagnostics_worker.shutdown)
        map_type=VoxelMap
        if self.refiner.known_braking and not self.compact_map:
            from rospy.numpy_msg import numpy_msg
            map_type = numpy_msg(VoxelMap)
        if self.compact_map:
            from plan_env.msg import CollisionMap
            map_type=CollisionMap
        if self.require_static:
            self.map_sub = rospy.Subscriber(rospy.get_param('~map_topic', '/grid_map/voxel_snapshot'),
                                            map_type, self.map_received, queue_size=1, buff_size=4000000)
        self.pending_raw_source=None
        if self.manage_source and self.async_workers:
            self.source_validation_worker=LatestWorker(self.consume_trajectory_async,self.background_error,'source_validation')
            rospy.on_shutdown(self.source_validation_worker.shutdown)
            self.source_timer=WallTimer(.1,self.source_tick)
            rospy.on_shutdown(self.source_timer.shutdown)
        self.executor_sub=rospy.Subscriber("/dynamic_traj_server/status",String,self.executor_status,queue_size=10)
        # Slots and permits live on the ROS (simulation) clock. The performance
        # budget and worker release sequencing stay on the monotonic wall clock.
        self.sim_clock_scheduling=bool(rospy.get_param('~sim_clock_scheduling',True))
        if self.sim_clock_scheduling:
            self.timer=rospy.Timer(rospy.Duration(self.cycle_period),self.safe_tick,reset=True)
        else:
            self.timer=WallTimer(self.cycle_period,self.safe_tick)
        rospy.on_shutdown(self.timer.shutdown)
        self.release_sequence=0
        if self.execution_enabled:
            self.safety_timer=rospy.Timer(rospy.Duration(.02),self.safety_tick,reset=True)
            generator=None
            if self.refiner.tracking_mode=='governed':
                from dynamic_obstacle_sim.tracking_brake import TrackingBrakeGenerator
                generator=TrackingBrakeGenerator(use_subprocess=True)
            self.backups=BackupManager(on_error=self.backup_error,generator=generator,
                                       ros_now=lambda:rospy.Time.now().to_sec())
            rospy.on_shutdown(self.backups.shutdown)
        if self.manage_source:
            self.source_clock_timer=rospy.Timer(rospy.Duration(.01),self.retry_source_clock,reset=True)

    def bridge_status(self,msg):
        try:state=json.loads(msg.data)
        except (TypeError,ValueError):return
        with self.lock:
            self.last_bridge_status=state
            if self.execution_enabled and state.get('fault') and self.issued:
                reason='control_bridge_fault:'+str(state.get('reason'))
                self.chain_broken_reason=reason
                self.revoke_candidates(reason)

    def background_error(self,error):
        rospy.logerr_throttle(1,"Background task failed: %s",str(error))
        with self.lock:self.revoke_candidates('background_worker_exception')

    def backup_error(self,error):
        # A failed background brake preparation is not an execution fault: the
        # normal path or a re-certified continuation still has to prove safety.
        rospy.logwarn_throttle(1,"Backup preparation failed: %s",str(error))

    def map_received(self,msg):
        if getattr(self,'async_workers',False):
            with self.lock:
                self.map_pending=True
                self.map_ready.clear()
                self.grid_token+=1  # In-flight preparation cannot overwrite a newer receipt/reset.
                self.map_receipt+=1;receipt=self.map_receipt
                if not msg.valid:self.revoke_candidates('map_invalid:'+msg.reason)
                self.map_worker.submit((msg,receipt,rospy.Time.now().to_sec(),time.perf_counter()))
        else:self.map(msg)

    def source_tick(self,event):
        try:self.request_source(rospy.Time.now().to_sec())
        except Exception as error:self.background_error(error)

    def publish_diagnostics(self,item):
        result,spline,pred,grid,now,finished,session,goal,cid=item
        self.details_pub.publish(solve_details(result,spline,pred,grid,now,finished,self.refiner))
        if finished-getattr(self,'last_display',0.)>=.2:
            self.last_display=finished
            self.marker_pub.publish(live_markers(result,spline,finished,self.frame,session,goal,cid))
            if result.get('candidate') is not None:
                self.verified_marker_pub.publish(verified_markers(result,spline,finished,self.frame))

    def safe_tick(self,event):
        try:self.tick(event)
        except Exception as exc:
            rospy.logerr_throttle(1,"Planner cycle failed: %s",str(exc))
            with self.lock:self.revoke_candidates("planner_worker_exception")

    def executor_status(self,msg):
        try:
            fields=dict(part.split('=',1) for part in msg.data.split(';'))
            state=dict(id=int(fields['active_id']),stamp=float(fields['stamp']),
                until=float(fields['active_until']),session=fields['server_session'],
                slot_start=float(fields.get('active_slot_start','-1')),
                pending_id=int(fields.get('pending_id','-1')),
                pending_slot_start=float(fields.get('pending_slot_start',fields.get('last_slot_start','-1'))))
        except (ValueError,KeyError):return
        with self.lock:
            previous=getattr(self,'executor_state',None)
            if previous and previous['session']!=state['session']:
                if self.slots.last_committed is not None:
                    self.chain_broken_reason='executor_restarted'
                self.revoke_candidates('executor_restarted')
                self.committed_start=None
                self.slots.reset('executor_restarted')
                if self.backups is not None:self.backups.invalidate('executor_restarted')
                self.last_confirmed_executor=None
            if state['id']>=0 and state['until']>state['stamp'] and state['slot_start']>=0:
                self.last_confirmed_executor=state.copy()
                if self.backups is not None and any(
                        cid==state['id'] and abs(curve.start-state['slot_start'])<1e-6
                        and abs(until-state['until'])<1e-6 for cid,curve,until in self.issued):
                    self.backups.acknowledge(state)
            self.executor_state=state

    def active_curve(self,now):
        """Executor-confirmed active curve or just-accepted reservation.

        The executor publishes its status at 50 Hz, slower than the 10 Hz slot
        chain.  A tick a few milliseconds after the previous permit's
        ``valid_until`` must still see that trajectory, otherwise continuity
        could never be re-certified.  The grace only admits the already issued
        curve; it never admits an arbitrary or retimed one.
        """
        if not self.execution_enabled:return None
        state=getattr(self,'last_confirmed_executor',None)
        grace=min(.05,self.cycle_period)
        # /clock callbacks reach ROS nodes independently.  An executor ACK
        # generated 1-2 ms ahead of this node's most recent /clock callback
        # is still a genuine ACK for the unchanged absolute slot.  Bound that
        # cross-node clock skew; never shift the curve or permit timestamps.
        clock_skew=.02
        # Grace is for start-state propagation only, never for command or
        # permit extension. The last confirmation must be recent and genuine.
        # At the exact release boundary the 50 Hz executor may have queued the
        # first slot but not yet published its activation.  The queued event is
        # an ACK for that exact slot; it may seed computation only.  The final
        # commit gate below still requires an ACTIVE ACK before publishing the
        # following curve.
        pending=getattr(self,'executor_state',None)
        if (pending and pending['pending_id']>=0 and
                -clock_skew<=now-pending['stamp']<=grace):
            curve=next((curve for cid,curve,until in self.issued
                if cid==pending['pending_id']
                and abs(curve.start-pending['pending_slot_start'])<1e-6
                and curve.start-.01<=now<curve.start+grace
                and until>=curve.start+self.cycle_period-1e-6),None)
            if curve is not None:return curve
        # An accepted pending trajectory is newer than the currently active
        # one.  At the handover boundary its C2 state, not the outgoing
        # trajectory's extrapolated state, seeds the following slot.
        if state and -clock_skew<=now-state['stamp']<=grace and now<state['until']+grace:
            curve=next((curve for cid,curve,until in self.issued
                if cid==state['id'] and abs(until-state['until'])<1e-6
                and abs(curve.start-state['slot_start'])<1e-6),None)
            if curve is not None:return curve
        return None

    def prediction_event(self,event,prediction):
        if getattr(self,'event_pub',None) is not None:
            self.event_pub.publish(json.dumps(dict(event='prediction_'+event,stamp=self.cache.last_now,
                prediction_stamp=prediction['stamp'],scene_sequence=prediction.get('scene_sequence',0))))

    def truth_status(self, msg):
        with self.lock:
            self.truth_guard.update(msg.data, time.monotonic())

    def geometry_ready(self, now):
        if self.grid is None: return False
        if self.truth_guard is not None:
            return self.truth_guard.error(now, time.monotonic(), self.grid.stamp) is None
        return (bool(rospy.get_param('~alignment_confirmed', False)) and
                rospy.get_param('~alignment_map_id', '') == self.grid.alignment_map_id)

    def source_status(self, reason, **extra):
        def finite(value):
            if isinstance(value,dict):return {k:finite(v) for k,v in value.items()}
            if isinstance(value,(list,tuple)):return [finite(v) for v in value]
            if isinstance(value,(float,np.floating)):return float(value) if np.isfinite(value) else None
            return value
        self.source_report.publish(json.dumps(finite(dict(extra, reason=reason, episode=self.session,
            stamp=rospy.Time.now().to_sec(), static_policy=STATIC_POLICY, execution_authorized=False)), allow_nan=False))

    def revoke_candidates(self,reason='safety_invalidated', *, odom_wait=None):
        self.revision += 1
        self.last_candidate=None
        self.issued=[]
        self._short_segment_strikes=0
        if getattr(self,'backups',None) is not None:
            self.backups.invalidate(reason)
        if getattr(self,'event_pub',None) is not None:
            event=dict(event='revoke',reason=reason,stamp=rospy.Time.now().to_sec(),revision=self.revision)
            if odom_wait is not None:
                event['odom_wait']=odom_wait
            self.event_pub.publish(json.dumps(event))
        cutoff = getattr(self, 'next_id', 0)
        if self.cancel_pub is not None and cutoff != getattr(self, '_cancel_cutoff', None):
            self.cancel_pub.publish(Int64(data=cutoff))
            self._cancel_cutoff = cutoff

    def _prediction_error(self, now):
        try:
            if self.cache.prediction_error:
                return str(self.cache.prediction_error)
            if self.cache.prediction is None:
                return 'missing_prediction'
            validate_prediction(self.cache.prediction,now,self.refiner.max_age,self.frame)
            return None
        except (ValueError,TypeError,KeyError,OverflowError) as exc:
            return str(exc)

    def prediction_is_ready(self, now):
        return self._prediction_error(now) is None

    def safety_tick(self,_event):
        # Check only issued short leases, independently of the optimization worker.
        wait_expiry = False
        wait_token = None
        wait_rev = None
        with self.lock:
            snapshot_mono=time.monotonic()
            now=rospy.Time.now().to_sec()
            self.clock(now)
            issued=[entry for entry in self.issued if entry[2]>now]
            self.issued=issued
            if not issued:return
            try:
                self.source_inputs(now,'safety_tick',snapshot_mono)
                if self.odom is not None and (now-self.odom.header.stamp.to_sec()>self.refiner.max_age or now<self.odom.header.stamp.to_sec()):
                    raise ValueError('odometry_stale')
                pred_err=self._prediction_error(now)
                if pred_err is not None:
                    if pred_err in ('expired_active_risk','invalid_or_stale_obstacle') and getattr(self,'expiry_refresh',False):
                        wait_expiry=True
                        wait_token=self.prediction_token
                        wait_rev=self.revision
                    else:
                        raise ValueError('active_prediction_invalid')
                else:
                    pred=copy.deepcopy(self.cache.prediction);grid=self.grid;epoch=self.revision
                    require_scene_coverage(grid,pred)
            except (ValueError,TypeError,KeyError) as exc:
                self.revoke_candidates(str(exc));return
        if wait_expiry:
            wait_end=time.perf_counter()+.025
            while time.perf_counter()<wait_end:
                with self.lock:
                    if self.prediction_token!=wait_token or self.revision!=wait_rev:
                        break
                time.sleep(.002)
            with self.lock:
                snapshot_mono=time.monotonic()
                now=rospy.Time.now().to_sec()
                self.clock(now)
                issued=[entry for entry in self.issued if entry[2]>now]
                self.issued=issued
                if not issued:return
                try:
                    self.source_inputs(now,'safety_tick',snapshot_mono)
                    if self.odom is not None and (now-self.odom.header.stamp.to_sec()>self.refiner.max_age or now<self.odom.header.stamp.to_sec()):
                        raise ValueError('odometry_stale')
                    if not self.prediction_is_ready(now):raise ValueError('active_prediction_invalid')
                    pred=copy.deepcopy(self.cache.prediction);grid=self.grid;epoch=self.revision
                    require_scene_coverage(grid,pred)
                except (ValueError,TypeError,KeyError) as exc:
                    self.revoke_candidates(str(exc));return
        risk_hit=False
        for cid,curve,until in issued:
            begin=max(now,curve.start)
            if begin>=until:continue
            report=assess(curve,pred,now,self.refiner.radius,True,margin=self.refiner.margin,
                check_start=begin,horizon=until-begin,step=.01,max_age=self.refiner.max_age,planning_frame=self.frame)
            static_ok,_=grid.verify(window_spans(curve,begin,until),curve.points)
            if report['status']!='NOMINAL_CLEAR' or not static_ok:
                risk_hit=True
                clearance=report.get('clearance_lower_bound')
                immediate=(clearance is not None and clearance<=0.0)
                with self.lock:
                    if epoch!=self.revision:return
                    self._short_segment_strikes=getattr(self,'_short_segment_strikes',0)+1
                    strikes=self._short_segment_strikes
                    if not immediate and strikes<3:
                        if getattr(self,'event_pub',None) is not None:
                            self.event_pub.publish(json.dumps(dict(
                                event='active_short_segment_warning',
                                reason='transient_short_segment_risk',
                                strikes=strikes,candidate_id=cid,
                                dynamic_status=report.get('status'),
                                static_ok=bool(static_ok),
                                clearance=clearance,
                                stamp=now,revision=self.revision)))
                        return
                    self.revoke_candidates('active_short_segment_risk')
                return
        if not risk_hit:
            with self.lock:
                self._short_segment_strikes=0

    @staticmethod
    def _same_measurement(a,b):
        return (a.header.frame_id==b.header.frame_id and
                np.array_equal(xyz(a.pose.pose.position),xyz(b.pose.pose.position)) and
                np.array_equal(xyz(a.twist.twist.linear),xyz(b.twist.twist.linear)))

    @timed_callback
    def odom_received(self, msg):
        with self.lock:
            now=rospy.Time.now().to_sec();self.clock(now)
            stamp=msg.header.stamp.to_sec()
            if stamp>now:
                # Do not consume or retimestamp future data. /clock delivery
                # can lag sensor delivery by more than one callback period.
                # A separate bounded wait decides whether the clock catches up.
                pending=getattr(self,'pending_odom',None)
                if pending is not None and pending[0].header.stamp.to_sec()<=now:
                    self.release_odometry(now)
                    pending=getattr(self,'pending_odom',None)
                if pending is None:
                    now_mono=time.monotonic()
                    self.pending_odom=(msg,now_mono)
                    self.odom_wait_origin=(stamp,now)
                    self.odom_replacements=0
                    self.odom_target_mono=now_mono
                elif stamp==pending[0].header.stamp.to_sec():
                    if not self._same_measurement(msg,pending[0]):
                        self.pending_odom=None
                        self.revoke_candidates('contradictory_pending_odometry')
                    return
                elif stamp>pending[0].header.stamp.to_sec():
                    # Reset wait start to the newer sample's arrival time so a
                    # newly arrived future sample does not inherit an older one's wait.
                    now_mono=time.monotonic()
                    self.pending_odom=(msg,now_mono)
                    self.odom_replacements=getattr(self,'odom_replacements',0)+1
                    self.odom_target_mono=now_mono
                else:
                    return
                return
            if self.pending_odom and self.pending_odom[0].header.stamp.to_sec()<=now:
                self.release_odometry(now,'odom_received')
            self._accept_eligible_odometry(msg)

    def _accept_eligible_odometry(self,msg):
        # Called under self.lock after checking the stamp against the outer
        # transaction's ROS time. Never sample a second time inside a drain.
        stamp=msg.header.stamp.to_sec()
        if self.odom is not None and stamp<=self.odom.header.stamp.to_sec():
            if stamp==self.odom.header.stamp.to_sec() and not self._same_measurement(msg,self.odom):
                self.revoke_candidates('contradictory_odometry')
            return
        self.odom=msg
        if hasattr(self,'estimator') and msg.header.frame_id==self.frame:
            try:self.estimator.update(stamp,xyz(msg.pose.pose.position),xyz(msg.twist.twist.linear))
            except ValueError:self.revoke_candidates('invalid_odometry')

    def goal_received(self, msg):
        with self.lock:
            self.source.invalidate()
            self.goal_epoch=getattr(self,'goal_epoch',0)+1
            self.refiner.control_profile=None
            from dynamic_obstacle_sim.tracking_reference import TrackingGovernor
            self.tracking_governor=TrackingGovernor(**getattr(self,'_governor_kwargs',{}))
            self.revoke_candidates('goal_changed')
            # A new mission may start a fresh slot chain only after the old
            # executor has no active or pending motion.
            executor=getattr(self,'executor_state',None)
            if executor is None or (executor['id']<0 and executor['pending_id']<0):
                self.slots.reset('new_goal_after_idle_executor')
                self.chain_broken_reason=None
            self.cache.reject_spline('new_goal_requires_new_source')
            if (msg.header.frame_id != self.frame or not msg.poses or
                    not np.isfinite(xyz(msg.poses[0].pose.position)).all()):
                self.goal = None
                self.source_status('invalid_goal_require_'+self.frame+'_and_finite_position')
            else:
                self.goal = np.array(xyz(msg.poses[0].pose.position))

    def release_odometry(self,now,caller=None,snapshot_mono=None):
        pending=getattr(self,'pending_odom',None)
        if pending is None:return
        msg,received=pending
        checked=time.monotonic()
        elapsed=checked-received
        target=msg.header.stamp.to_sec()
        if target<=now:
            self.pending_odom=None
            if elapsed<=.2:
                self._accept_eligible_odometry(msg)
        elif elapsed>.02:
            # A late poll must not silently discard a still-future sample.
            # Live ROS time is diagnostic only. Never advance the transaction here.
            self.pending_odom=None
            origin,initial_ros=getattr(self,'odom_wait_origin',(None,None))
            accepted_ros=self.odom.header.stamp.to_sec() if getattr(self,'odom',None) is not None else None
            wait=dict(caller=caller,thread=threading.current_thread().name,
                      first_target_ros=origin,first_ros=initial_ros,target_ros=target,
                      replacements=getattr(self,'odom_replacements',0),
                      start_mono=received,target_mono=getattr(self,'odom_target_mono',None),
                      snapshot_mono=snapshot_mono,snapshot_ros=now,check_mono=checked,
                      live_ros=rospy.Time.now().to_sec(),elapsed_ms=elapsed*1000,
                      accepted_ros=accepted_ros)
            max_age=float(getattr(getattr(self,'refiner',None),'max_age',0.2))
            odom_fresh=(accepted_ros is not None and 0.0<=now-accepted_ros<=max_age)
            if odom_fresh:
                self.odom_wait_dropped=getattr(self,'odom_wait_dropped',0)+1
                if getattr(self,'event_pub',None) is not None:
                    self.event_pub.publish(json.dumps(dict(event='odom_wait_dropped',stamp=now,odom_wait=wait)))
            else:
                self.revoke_candidates('odometry_clock_wait_timeout',odom_wait=wait)

    def release_prediction(self, now):
        pending=getattr(self,'pending_prediction',None)
        if pending:
            incoming,received=pending
            if incoming['stamp']<=now:
                self.pending_prediction=None
                if time.monotonic()-received<=.2:
                    previous=self.cache.prediction
                    self.cache.set_prediction(incoming,now)
                    if self.cache.prediction is not previous:self.prediction_token+=1
                    self.prediction_event('deferred_released',incoming)
            elif time.monotonic()-received>.02:
                self.pending_prediction=None
                cached=getattr(getattr(self,'cache',None),'prediction',None)
                max_age=float(getattr(getattr(self,'refiner',None),'max_age',0.2))
                pred_fresh=(cached is not None and 0.0<=now-float(cached.get('stamp',-1.0))<=max_age)
                if pred_fresh:
                    self.pred_wait_dropped=getattr(self,'pred_wait_dropped',0)+1
                    if getattr(self,'event_pub',None) is not None:
                        self.event_pub.publish(json.dumps(dict(event='pred_wait_dropped',stamp=now,target_ros=incoming.get('stamp'),cached_ros=cached.get('stamp'))))
                else:
                    self.revoke_candidates('prediction_clock_wait_timeout')

    def source_inputs(self, now, caller=None, snapshot_mono=None):
        self.release_odometry(now,caller,snapshot_mono)
        self.release_prediction(now)
        return self.validate_source(now)

    def validate_source(self,now):
        if self.grid is None or self.grid_error: raise ValueError(self.grid_error or 'no_static_map')
        error = self.grid.freshness(now, self.refiner.max_map_age)
        if error: raise ValueError(error)
        if self.truth_guard is not None:
            error = self.truth_guard.error(now, time.monotonic(), self.grid.stamp)
            if error: raise ValueError(error)
        if not self.aligned: raise ValueError('current_map_geometry_not_confirmed')
        if self.odom is None: raise ValueError('no_odometry')
        o = self.odom
        age=now-o.header.stamp.to_sec()
        if o.header.frame_id != self.frame: raise ValueError('odometry_wrong_frame')
        if age < -1e-9: raise ValueError('odometry_from_future')
        if age > .20: raise ValueError('odometry_stale')
        p, v = np.array(xyz(o.pose.pose.position)), np.array(xyz(o.twist.twist.linear))
        if not np.isfinite([p, v]).all() or np.max(np.abs(v)) > self.refiner.max_speed+1e-5:
            raise ValueError('measured_axis_speed_invalid')
        # This is only a static reference request. Dynamic certification remains
        # mandatory in refine() and in the latest-input publication recheck.
        return p, v

    def request_source(self, now):
        from nav_msgs.msg import Path
        from geometry_msgs.msg import PoseStamped
        with self.lock:
            snapshot_mono=time.monotonic()
            now=rospy.Time.now().to_sec()
            self.clock(now)
            self.aligned=self.geometry_ready(now)
            map_id=self.map_key[0] if self.map_key else None
            if self.source.observe(self.session,self.last_index or 0,map_id,now):
                self.cache.reject_spline('source_session_changed_requires_new_request')
                self.revoke_candidates('source_session_changed')
            if now<self.source.next_request:return
            grid,reference=self.grid,self.cache.spline
            goal=None if self.goal is None else self.goal.copy()
            epoch=(getattr(self,'goal_epoch',0),getattr(self,'clock_epoch',0),self.revision)
            if goal is None:
                if reference is None:self.cache.reject_spline('waiting_for_private_goal')
                self.source.next_request=now+1.
                self.source_status('waiting_for_private_goal');return
            try:p,_=self.source_inputs(now,'request_source',snapshot_mono)
            except (ValueError,TypeError) as error:
                self.source.defer(str(error),now)
                if reference is None:self.cache.reject_spline('source_request_failed:'+str(error))
                self.source_status(str(error));return
        # Full-curve checks and sampling run outside the receiver/commit lock.
        keep=False
        if grid is not None and reference is not None and goal is not None:
            if np.linalg.norm(reference.evaluate(reference.end)-goal)<.05:
                good,_=grid.verify(span_matrices(reference),reference.points)
                near=np.min(np.linalg.norm(reference.evaluate_many(np.linspace(reference.start,reference.end,101))-p,axis=1))<.3
                keep=good and near
        with self.lock:
            snapshot_mono=time.monotonic()
            current=rospy.Time.now().to_sec()
            if (epoch!=(getattr(self,'goal_epoch',0),getattr(self,'clock_epoch',0),self.revision)
                    or self.grid is not grid
                    or self.cache.spline is not reference or current<now):return
            if keep:self.source.next_request=current+.5;return
            if goal is None:
                self.cache.reject_spline('waiting_for_private_goal');self.source.next_request=current+1.
                self.source_status('waiting_for_private_goal');return
            try:
                p,_=self.source_inputs(current,'request_source',snapshot_mono)
                target=observed_goal(grid,p,goal)
                msg=Path();msg.header.frame_id=self.frame;msg.header.stamp=rospy.Time.from_sec(current)
                pose=PoseStamped();pose.header=msg.header
                pose.pose.position=Point(*map(float,target));pose.pose.orientation.w=1.;msg.poses=[pose]
                self.source.request(current,msg.header.stamp.to_nsec());self.source.next_request=current+.5
                self.request_pub.publish(msg)
                self.source_status('requested_from_measured_odometry',requested_goal=goal.tolist(),
                    planning_subgoal=target.tolist(),start=p.tolist(),map_id=map_id)
            except (ValueError,TypeError) as error:
                self.source.defer(str(error),current)
                extra={}
                if self.grid is not None and self.odom is not None:
                    try:
                        position=xyz(self.odom.pose.pose.position)
                        extra['start_body_cells']=self.grid.body_counts(position)
                        extra.update(channel_details(self.grid,position,goal))
                    except ValueError:pass
                if self.cache.spline is None:self.cache.reject_spline('source_request_failed:'+str(error))
                self.source_status(str(error),**extra)

    def clock(self, now):
        if self.cache.last_now is not None and now < self.cache.last_now:
            self.clock_epoch=getattr(self,'clock_epoch',0)+1
            self.prediction_token += 1
            self.revoke_candidates()
            self.session = self.last_index = None
            self.estimator=StateEstimator()
            self.committed_start=None;self.pending_odom=None;self.odom=None
            self.pending_prediction=None
            self.slots.reset('clock_reset')
            if getattr(self,'backups',None) is not None:self.backups.invalidate('clock_reset')
            self.grid, self.grid_error, self.map_key = None, 'clock_reset_requires_new_map', None
            self.grid_token += 1
            self.map_pending=False
            if hasattr(self,'map_ready'):self.map_ready.set()
            if hasattr(self,'map_receipt'):self.map_receipt+=1
            if self.manage_source:
                self.source.invalidate()
                self.aligned = False
                rospy.set_param('~alignment_confirmed', False)
        self.cache.clock(now)

    @timed_callback
    def map(self, msg, receipt=None, receipt_ros=None, receipt_wall=None):
        # Heavy map preparation never holds the planner/receiver lock.
        began=time.perf_counter()
        began_cpu=time.thread_time()
        with self.lock:
            if receipt is not None and receipt!=self.map_receipt:return
            now=rospy.Time.now().to_sec();self.clock(now)
            key=(msg.map_id,msg.revision)
            if (msg.valid and msg.reason in ('raw_depth_evidence','depth_static_separated')
                    and '|gazebo_static_prior:' not in msg.map_id and self.grid is not None and (self.grid.map_id,self.grid.revision)==key):
                self.map_pending=False
                self.map_ready.set()
                return
            if self.grid and key[0]==self.grid.map_id and key[1]<self.grid.revision:
                self.map_pending=False
                self.map_ready.set()
                return
            if self.map_key and key[0]!=self.map_key[0]:
                self.revoke_candidates('map_session_changed')
                self.cache.reject_spline('map_session_changed')
                if self.manage_source:self.source.invalidate()
            self.map_pending=True
            self.map_ready.clear()
            self.grid_token+=1;token=self.grid_token
            previous=self.grid
            self.map_key=key
        try:
            if isinstance(getattr(msg,"removed_object_ids",None),np.ndarray):
                msg.removed_object_ids = msg.removed_object_ids.tolist()
                msg.active_risk_ids = msg.active_risk_ids.tolist()
            require_raw_depth(msg)
            grid=FreeGrid(msg,self.refiner.radius,self.refiner.static_margin,self.frame,previous=previous)
            error=grid.freshness(rospy.Time.now().to_sec(),self.refiner.max_map_age)
        except (ValueError,TypeError,OverflowError,AttributeError) as exc:
            grid,error=None,str(exc)
        with self.lock:
            if token==self.grid_token:
                self.grid,self.grid_error=(None if error else grid),error
                self.map_pending=False
                self.map_ready.set()
                if error:self.revoke_candidates('map_invalid:'+error)
        if getattr(self,'event_pub',None) is not None:
            self.event_pub.publish(json.dumps(dict(event='map_prepare',revision=msg.revision,
                map_prepare_ms=(time.perf_counter()-began)*1000,error=error,
                acquisition_stamp=msg.header.stamp.to_sec(),received_ros=now if receipt_ros is None else receipt_ros,
                map_queue_ms=0. if receipt_wall is None else max(0.,(began-receipt_wall)*1000),
                map_stages={k:getattr(msg,k,0.) for k in ('fusion_ms','projection_ms','ray_fusion_ms','endpoint_fusion_ms','inflation_ms','snapshot_build_ms','visualization_ms')},
                reused_numeric_cache=bool(grid is not None and previous is not None and grid.center_free is previous.center_free))))

    @timed_callback
    def trajectory(self, msg):
        with self.lock:
            now=rospy.Time.now().to_sec()
            odom=getattr(self,'odom',None)
            odom_age=now-odom.header.stamp.to_sec() if odom is not None else 0.
            if self.manage_source and (source_clock_state(msg.start_time.to_sec(),now)=='wait'
                                      or -.01-1e-9<=odom_age<-1e-9):
                self.pending_raw_source=(msg,time.monotonic(),now)
                self.source_status('waiting_for_source_clock',source_traj_id=msg.traj_id,
                    source_start=msg.start_time.to_sec(),source_age=now-msg.start_time.to_sec(),odom_age=odom_age)
                return
            self.pending_raw_source=None
            self.consume_trajectory(msg)

    def retry_source_clock(self,_event):
        with self.lock:
            pending=getattr(self,'pending_raw_source',None)
            if pending is None:return
            msg,began,received=pending;now=rospy.Time.now().to_sec()
            if now<received or time.monotonic()-began>.2:
                self.pending_raw_source=None
                self.cache.reject_spline('source_clock_wait_expired_or_reset')
                self.revoke_candidates('source_clock_wait_expired_or_reset')
                self.source_status('source_clock_wait_expired_or_reset',source_traj_id=msg.traj_id)
                return
            odom=getattr(self,'odom',None)
            if now+1e-9<msg.start_time.to_sec() or (odom is not None and now+1e-9<odom.header.stamp.to_sec()):return
            self.pending_raw_source=None
            self.consume_trajectory(msg)

    def consume_trajectory(self, msg):
        if getattr(self,'async_workers',False) and self.manage_source:
            self.source_validation_worker.submit(msg)
            return
        with self.lock:
            snapshot_mono=time.monotonic()
            now = rospy.Time.now().to_sec(); self.clock(now)
            if self.manage_source and not self.source.accepts(msg.start_time.to_sec(), msg.traj_id):
                self.source_status('ignored_raw_source_without_current_request')
                return
            try:
                spline = Spline(msg.order, msg.knots, [xyz(p) for p in msg.pos_pts],
                                msg.start_time.to_sec(), msg.traj_id)
                if self.manage_source:
                    p, v = self.source_inputs(now,'consume_trajectory',snapshot_mono)
                    speed, acc = self.refiner.max_speed, self.refiner.max_acc
                    spline, details = prepare_source(spline, self.grid, now, p, v, speed, acc, self.goal, getattr(self.refiner,"max_acc_z",None))
                    self.source.request_stamp = None
                    self.last_refine = 0.
                    self.source_pub.publish(spline_message(spline, spline.traj_id))
                    self.source_status('SOURCE_READY', source_traj_id=spline.traj_id,
                                       map_id=self.grid.map_id, map_revision=self.grid.revision,
                                       dynamic_certified=False, **details)
                self.cache.set_spline(spline, now)
            except (ValueError, TypeError, OverflowError) as error:
                if self.cache.spline is None:self.cache.reject_spline('invalid_trajectory:'+str(error))
                if self.manage_source:
                    extra=dict(getattr(error,'details',{}))
                    extra.update(source_traj_id=msg.traj_id,request_id=self.source.request_id,
                        check_time=now,source_start=msg.start_time.to_sec(),source_age=now-msg.start_time.to_sec(),
                        raw_source=dict(order=msg.order,knots=list(msg.knots),points=[list(xyz(p)) for p in msg.pos_pts]))
                    if self.odom is not None:
                        extra.update(odom_frame=self.odom.header.frame_id,expected_frame=self.frame,
                            odom_age=now-self.odom.header.stamp.to_sec())
                    self.source_status(str(error),**extra)

    def consume_trajectory_async(self,msg):
        try:
            with self.lock:
                snapshot_mono=time.monotonic()
                now=rospy.Time.now().to_sec();self.clock(now)
                if not self.source.accepts(msg.start_time.to_sec(),msg.traj_id):return
                grid=self.grid;epoch=(self.goal_epoch,self.clock_epoch,self.revision,self.source.request_id)
                p,v=self.source_inputs(now,'consume_trajectory_async',snapshot_mono);goal=None if self.goal is None else self.goal.copy()
            spline=Spline(msg.order,msg.knots,[xyz(p) for p in msg.pos_pts],msg.start_time.to_sec(),msg.traj_id)
            spline,details=prepare_source(spline,grid,now,p,v,self.refiner.max_speed,self.refiner.max_acc,goal,getattr(self.refiner,"max_acc_z",None))
            with self.lock:
                snapshot_mono=time.monotonic()
                current=rospy.Time.now().to_sec()
                if (epoch!=(self.goal_epoch,self.clock_epoch,self.revision,self.source.request_id)
                        or self.grid is not grid or not 0<=current-now<=.2
                        or not self.source.accepts(msg.start_time.to_sec(),msg.traj_id)):
                    self.source_status('discarded_superseded_source_validation');return
                self.source_inputs(current,'consume_trajectory_async',snapshot_mono)
                self.source.request_stamp=None;self.last_refine=0.
                self.cache.set_spline(spline,current)
                self.source_pub.publish(spline_message(spline,spline.traj_id))
                self.source_status('SOURCE_READY',source_traj_id=spline.traj_id,map_id=grid.map_id,
                    map_revision=grid.revision,dynamic_certified=False,**details)
        except (ValueError,TypeError,OverflowError) as error:
            with self.lock:
                if self.cache.spline is None:self.cache.reject_spline('invalid_trajectory:'+str(error))
                self.source_status(str(error),source_traj_id=msg.traj_id,**dict(getattr(error,'details',{})))

    @timed_callback
    def prediction(self, msg):
        with self.lock:
            now=rospy.Time.now().to_sec();self.clock(now)
            session=(msg.episode,msg.seed)
            if getattr(msg,'scene_session',''):session+=(msg.scene_session,)
            if self.session is not None and session!=self.session:
                self.revoke_candidates('prediction_session_changed')
                self.cache.reject_spline('prediction_session_reset_requires_new_trajectory')
                if self.manage_source:self.source.invalidate()
            if session!=self.session:
                self.last_index=None
                self.pending_prediction=None;self.cache.prediction=None
            self.session=session
            self.last_index=max(self.last_index or 0,msg.sample_index)
            try:
                incoming=prediction_data(msg)
                self.prediction_event('received',incoming)
                previous=self.cache.prediction
                if previous and (incoming['stamp'],incoming.get('scene_sequence',0))<(previous['stamp'],previous.get('scene_sequence',0)):
                    self.prediction_event('discarded_old',incoming);return
                if incoming['stamp']>now:
                    pending=getattr(self,"pending_prediction",None)
                    if pending is not None and pending[0]['stamp']<=now:
                        self.release_prediction(now)
                        pending=getattr(self,'pending_prediction',None)
                    if pending is None or incoming["stamp"]>=pending[0]["stamp"]:
                        self.pending_prediction=(incoming,pending[1] if pending else time.monotonic())
                        self.prediction_event("deferred",incoming)
                    return
                previous=self.cache.prediction
                self.cache.set_prediction(incoming,now)
                if self.cache.prediction is not previous:
                    self.prediction_token+=1
                    self.prediction_event("accepted",incoming)
                pending=getattr(self,"pending_prediction",None)
                if pending and pending[0]["stamp"]<=incoming["stamp"]:self.pending_prediction=None
            except (ValueError,TypeError,OverflowError,AttributeError) as exc:
                self.cache.prediction=None;self.cache.prediction_error='invalid_prediction:'+str(exc)
            # Ordinary versions are cached; only a known invalid input revokes execution.
            if not self.cache.prediction or not self.cache.prediction.get('valid'):
                self.revoke_candidates(self.cache.prediction_error or 'prediction_invalid')

    def _ensure_slot_state(self):
        """Default slot fields for unit tests that construct a bare Node."""
        if not hasattr(self,'cycle_period'):
            self.cycle_period=float(getattr(getattr(self,'refiner',None),'lead',.1) or .1)
        if not (0<self.cycle_period<=1.):self.cycle_period=.1
        if not hasattr(self,'finalize_reserve'):self.finalize_reserve=.01
        if not hasattr(self,'commit_reserve'):self.commit_reserve=.015
        if not hasattr(self,'slots'):
            self.slots=SlotTracker(period=self.cycle_period,max_lateness=.05,min_lead=.02)
        if not hasattr(self,'slot_events'):self.slot_events=[]
        if not hasattr(self,'last_target'):self.last_target=None
        if not hasattr(self,'chain_broken_reason'):self.chain_broken_reason=None
        if not hasattr(self,'backup_ms'):self.backup_ms=0.
        if not hasattr(self,'continuation_ms'):self.continuation_ms=0.
        if not hasattr(self,'backups'):self.backups=None
        if not hasattr(self,'execution_enabled'):self.execution_enabled=False
        if not hasattr(self,'goal_epoch'):self.goal_epoch=0
        if not hasattr(self,'clock_epoch'):self.clock_epoch=0
        if not hasattr(self,'issued'):self.issued=[]
        if not hasattr(self,'last_candidate'):self.last_candidate=None
        if not hasattr(self,'executor_state'):self.executor_state=None
        if not hasattr(self,'last_confirmed_executor'):self.last_confirmed_executor=None
        if not hasattr(self,'committed_start'):self.committed_start=None
        if not hasattr(self,'release_sequence'):self.release_sequence=0
        if not hasattr(self,'manage_source'):self.manage_source=False
        if not hasattr(self,'require_static'):self.require_static=False
        if not hasattr(self,'truth_guard'):self.truth_guard=None
        if not hasattr(self,'aligned'):self.aligned=False
        if not hasattr(self,'event_pub'):self.event_pub=None
        if not hasattr(self,'next_id'):self.next_id=0
        if not hasattr(self,'diagnostics_worker'):self.diagnostics_worker=None
        if not hasattr(self,'map_worker'):self.map_worker=None
        if not hasattr(self,'prediction_token'):self.prediction_token=0

    def await_prior_activation(self, candidate, deadline):
        """Wait boundedly for a queued prior slot to become actually active.

        A fast solve may finish before the 100 Hz executor's activation callback
        arrives. Waiting never authorizes a pending curve and never shifts a
        slot. Latest-input certification runs AFTER this wait.
        """
        began=time.perf_counter()
        began_cpu=time.thread_time()
        limit=min(deadline,began+.015)
        confirmed=False
        if not self.execution_enabled or self.slots.last_committed is None:
            return dict(confirmed=True,wait_ms=0.,required=False)
        while True:
            with self.lock:
                prior=next((cid for cid,curve,until in self.issued
                    if abs(curve.start-self.slots.last_committed)<1e-6
                    and abs(until-candidate.start)<1e-6),None)
                active=getattr(self,'executor_state',None)
                confirmed=bool(prior is not None and active is not None
                    and active['id']==prior and active['until']>=candidate.start-1e-6)
                queued=bool(prior is not None and active is not None and active['pending_id']==prior)
            if confirmed or not queued or time.perf_counter()>=limit:break
            time.sleep(min(.001,max(0.,limit-time.perf_counter())))
        return dict(confirmed=confirmed,wait_ms=(time.perf_counter()-began)*1000,required=True)

    def _static_cert_key(self, candidate, latest, self_token, epoch):
        pts = np.asarray(candidate.points)
        u = np.asarray(candidate.u)
        origin = getattr(latest, 'origin', None)
        shape = getattr(latest, 'shape', None)
        return (
            int(getattr(candidate, 'p', getattr(candidate, 'order', 3))),
            float(candidate.start),
            float(candidate.end),
            u.shape,
            u.tobytes(),
            pts.shape,
            pts.tobytes(),
            getattr(latest, 'map_id', None),
            getattr(latest, 'alignment_map_id', None),
            getattr(latest, 'revision', None),
            getattr(latest, 'stamp', None),
            getattr(latest, 'scene_session', None),
            getattr(latest, 'scene_sequence', None),
            getattr(latest, 'body_extent', None),
            getattr(latest, 'padding', None),
            getattr(latest, 'resolution', None),
            origin.tobytes() if hasattr(origin, 'tobytes') else origin,
            shape.tobytes() if hasattr(shape, 'tobytes') else shape,
            float(getattr(self.refiner, 'radius', 0.0)),
            float(getattr(self.refiner, 'static_margin', 0.0)),
            int(self_token),
            epoch,
        )

    def _prediction_limits(self,projected):
        age=self.refiner.max_age
        valid=min((
            min(o['observation']+observation_age_limit(projected,o,age),
                o.get('state',o['observation'])+age)+1e-9
            for o in projected['obstacles']),default=float('inf'))
        expiry=min((o['observation']+3. for o in projected['obstacles']
                          if projected.get('separation_version')==6),default=float('inf'))
        return dict(obstacle_valid_through=valid,risk_expiry=expiry)

    def recheck_updated_inputs(self, result, grid, token, pred, pred_token, revision):
        """Bounded snapshot recheck, with expensive work outside the lock.

        Phase 1 takes a short snapshot and runs only identity/freshness checks.
        A stale solve prediction whose safety certificate cannot be reused is
        not by itself a rejected candidate: phase 2 re-certifies the actual
        candidate against the latest fresh prediction.  The latest prediction
        must still be valid, fresh, session-consistent and covered; otherwise
        the candidate is rejected.  Phase 3 confirms the versions did not move
        while phase 2 ran.
        """
        check=dict(rechecked=False,prediction_rechecked=False,timing_ms={},
                   solve_map_id=grid.map_id if grid else None,
                   solve_map_revision=grid.revision if grid else None,
                   solve_map_stamp=grid.stamp if grid else None,
                   solve_map_scene_session=getattr(grid,'scene_session',None) if grid else None,
                   solve_prediction_stamp=pred['stamp'] if pred else None,
                   solve_prediction_session=pred.get('scene_session') if pred else None)
        result['publication_check']=check
        candidate=result.get('candidate')
        if candidate is None:return None,None,None,None,None
        began=time.perf_counter()
        began_cpu=time.thread_time()
        self._ensure_slot_state()
        deadline=result.get('submission_deadline',began+self.cycle_period)
        error=None;latest=None;self_token=None;incoming=None;incoming_token=None
        projected=None;needs_full=False;static_changed=False;change=None
        # Phase 1: short lock for immutable input references and small state.
        with self.lock:
            snapshot_wall=time.perf_counter()
            now=self._drain('submission_snapshot')
            latest,self_token=self.grid,self.grid_token
            incoming,incoming_token=self.cache.prediction,self.prediction_token
            pending_map=self.map_pending
            check.update(self._binding(),snapshot_ros=now,snapshot_mono=snapshot_wall,deadline=deadline,
                         start=candidate.start,end=candidate.end,until=min(candidate.end,candidate.start+self.cycle_period))
            prior=self.slots.last_committed
            current_revision=self.revision
            prediction_error=self.cache.prediction_error
            grid_error=self.grid_error
            estimator=copy.deepcopy(self.estimator) if self.manage_source else None
            executed_previous=self.active_curve(now) if self.manage_source and self.execution_enabled else None
        # Full prediction validation, state propagation, geometry comparison and
        # static/dynamic certification run without holding the planner lock.
        try:
            if time.perf_counter()>=deadline:raise ValueError('publication_budget_exceeded')
            if pending_map:raise ValueError('publication_inputs_changed')
            if result.get('solve_epoch',check['epoch'])!=check['epoch']:raise ValueError('safety_epoch_changed_during_solve')
            if revision!=current_revision:raise ValueError('safety_epoch_changed_during_solve')
            if prediction_error or incoming is None:raise ValueError('prediction_invalid_at_submission')
            validate_prediction(incoming,now,self.refiner.max_age,self.frame)
            if now>=candidate.start:raise ValueError('candidate_start_missed')
            if self.execution_enabled and prior is not None:
                if latest is None or grid_error:raise ValueError('map_invalid_at_publication')
                if executed_previous is None or abs(executed_previous.start-prior)>1e-6:
                    raise ValueError('executor_activation_unconfirmed')
                self._active_check(executed_previous,candidate.start,now,latest,incoming,estimator)
            check['start_lead_s']=candidate.start-now
            state_error=0.
            if self.manage_source:
                check['state_stamp']=getattr(estimator,'stamp',None)
                state_error=self._handover_error(check, estimator, now, candidate, executed_previous)
            projected=cover_execution(incoming,candidate.end)
            validate_prediction(projected,now,self.refiner.max_age,self.frame)
            # The bounds depend on obstacle metadata, so compute them outside
            # the receiver lock. V6 has an additional strict 3 s expiry.
            check.update(self._prediction_limits(projected))
            if result.get('status')=='FALLBACK_BRAKE':
                binding=result['backup_binding']
                if (latest is None or latest.map_id!=binding['accepted_map_id']
                        or latest.revision<binding['accepted_map_revision']
                        or latest.stamp<binding['accepted_map_stamp']
                        or projected['stamp']<binding['accepted_prediction_stamp']
                        or projected.get('scene_sequence',0)<binding['accepted_prediction_sequence']
                        or projected.get('prediction_version',0)!=binding['prediction_version']):
                    raise ValueError('backup_input_version_invalid')
                # Re-prove the full brake (including C² and nominal bounds)
                # only when the map or prediction changed after take().
                if (latest.revision!=binding['accepted_map_revision']
                        or latest.stamp!=binding['accepted_map_stamp']
                        or projected['stamp']!=binding['accepted_prediction_stamp']
                        or projected.get('scene_sequence',0)!=binding['accepted_prediction_sequence']):
                    from dynamic_obstacle_sim.candidate_fallback import certify
                    certify(candidate,projected,latest,now,self.refiner,result['state'])
            if self.require_static:
                if latest is None or grid_error:raise ValueError('map_invalid_at_publication')
                if latest.map_id!=grid.map_id or latest.alignment_map_id!=grid.alignment_map_id:
                    raise ValueError('map_session_changed_during_solve')
                freshness_error=latest.freshness(now,self.refiner.max_map_age)
                if freshness_error:raise ValueError(freshness_error)
                require_scene_coverage(latest,projected)
                static_changed=(latest is not grid)
            check['latest_state_error_bound']=state_error
            solve_pred=result.get('solve_prediction',pred)
            with measured(check['timing_ms'],'dynamic_verify'):
                good,reason,change=submission_change(candidate,solve_pred,projected,now,
                    result['clearance_lower_bound'],error_bound=state_error,max_age=self.refiner.max_age)
            check.update(change,prediction_rechecked=True,checked_prediction=projected,
                         checked_map_id=latest.map_id if latest else None,
                         checked_map_revision=latest.revision if latest else None,
                         submission_change_status=reason)
            if result.get('status')=='CONTINUATION' and getattr(self.refiner,'forward_multi',False):
                # The short-window proof cannot be used to certify the tail.
                needs_full=True
            if not good:
                # Old proof failure can be replaced only by a complete proof
                # against the current fresh, lifecycle-consistent prediction.
                if reason in ('submission_environment_changed',
                              'submission_clearance_reserve','submission_object_set_changed',
                              'submission_risk_state_changed','submission_prediction_time_delta',
                              'submission_prediction_age'):
                    from dynamic_obstacle_sim.risk_lifecycle import legal_retired_ids
                    removed={o['id'] for o in solve_pred['obstacles']}-{o['id'] for o in projected['obstacles']}
                    explained=set(projected.get('resolved_risk_ids',()))|legal_retired_ids(projected)
                    if removed and not removed.issubset(explained):
                        raise ValueError('submission_unexplained_object_loss')
                    needs_full=True
                else:raise ValueError(reason)
            check['state_error_bound']=state_error
        except (ValueError,TypeError,KeyError,OverflowError) as exc:
            error=str(exc);projected=incoming
        # Phase 2: no lock. Static verify and full dynamic assess on the snapshot.
        if error is None and (needs_full or static_changed):
            try:
                if time.perf_counter()+.005>deadline:raise ValueError('submission_full_recheck_budget')
                if self.require_static and static_changed and latest is not None:
                    tx_cache = getattr(self, '_tx_static_cache', None)
                    cert_key = (self._static_cert_key(candidate, latest, self_token, check['epoch']),
                                result.get('status')=='CONTINUATION',check['until']) if tx_cache is not None else None
                    if tx_cache is not None and cert_key in tx_cache:
                        check.update(rechecked=True, static_passed=True, static_cache_hit=True)
                    else:
                        with measured(check['timing_ms'], 'static_verify'):
                            check_spans = (window_spans(candidate, candidate.start, min(candidate.end, check['until']))
                                           if result.get('status') == 'CONTINUATION' else span_matrices(candidate))
                            good, reason = latest.verify(check_spans, candidate.points)
                        check.update(rechecked=True, static_passed=good, static_cache_hit=False)
                        if not good: raise ValueError('latest_map_recheck_failed:' + reason)
                        if tx_cache is not None:
                            tx_cache.add(cert_key)
                    if time.perf_counter()+.005>deadline:raise ValueError('submission_full_recheck_budget')
                if needs_full:
                    with measured(check['timing_ms'],'dynamic_verify'):
                        full=assess(candidate,projected,now,self.refiner.radius,True,
                            margin=self.refiner.margin+check.get('latest_state_error_bound',0.)+.02,
                            horizon=candidate.end-candidate.start,check_start=candidate.start,step=.01,
                            max_age=self.refiner.max_age,planning_frame=self.frame)
                    check['full_dynamic_recheck']=full['status']
                    if full['status']!='NOMINAL_CLEAR' or not full['full_window']:
                        raise ValueError('latest_prediction_recheck_failed:'+full['reason'])
                    check['remaining_clearance']=full['clearance_lower_bound']
                    check['recheck_mode']='full_latest_prediction'
                    check['prediction_rechecked']=True
                else:
                    check['recheck_mode']='static_map_recheck'
            except (ValueError,TypeError,KeyError,OverflowError) as exc:
                error=str(exc)
        elif error is None:
            check['recheck_mode']='bounded_change_certificate'
        # Reuse only the prediction part of a proof. A brake always goes
        # through the full binding and certification path on a new snapshot.
        if error is None:
            for refresh in range(3):
                with self.lock:
                    if (self.grid is not latest or self.grid_token!=self_token
                            or self.revision!=revision or self.map_pending
                            or self.cache.prediction_error or self.cache.prediction is None):
                        error='publication_inputs_changed'
                        break
                    if incoming_token==self.prediction_token and incoming is self.cache.prediction:
                        break
                    if (refresh==2 or result.get('status')=='FALLBACK_BRAKE'
                            or time.perf_counter()+.005>=deadline):
                        error='publication_inputs_changed'
                        break
                    raw=self.cache.prediction
                    binding=self._binding()
                try:
                    at=rospy.Time.now().to_sec()
                    if not now<=at<candidate.start or time.perf_counter()>=deadline:
                        raise ValueError('invalid_refresh_time')
                    validate_prediction(raw,at,self.refiner.max_age,self.frame)
                    fresh=cover_execution(raw,candidate.end)
                    validate_prediction(fresh,at,self.refiner.max_age,self.frame)
                    if self.require_static:
                        require_scene_coverage(latest,fresh)
                    if self.execution_enabled and prior is not None:
                        self._active_check(executed_previous,candidate.start,at,latest,raw,estimator)
                    limits=self._prediction_limits(fresh)
                    with measured(check['timing_ms'],'dynamic_verify'):
                        good,reason,delta=submission_change(candidate,projected,fresh,at,
                            check['remaining_clearance'],error_bound=0.,max_age=self.refiner.max_age)
                    if not good:
                        raise ValueError(reason)
                    # Already charged once in the original proof.
                    delta['state_error_bound']=state_error
                    with self.lock:
                        current=self._binding()
                        if (self.cache.prediction is not raw or current!=binding
                                or self.cache.prediction_error or self.map_pending
                                or any(current[k]!=check[k] for k in
                                    ('epoch','map_version','active_ack','previous_slot','state_stamp'))):
                            raise ValueError('refresh_inputs_changed')
                        incoming,incoming_token,projected=raw,self.prediction_token,fresh
                        check.update(delta,**limits,refresh_ros=at,prediction_version=binding['prediction_version'],
                                     checked_prediction=fresh,submission_change_status=reason,
                                     fast_pred_refresh=refresh+1)
                except (ValueError,TypeError,KeyError,OverflowError):
                    error='publication_inputs_changed'
                    break
        if error is None and latest is not None:
            result.update(map_revision=latest.revision,map_stamp=latest.stamp,
                          map_id=latest.map_id)
        check['recheck_ms']=(time.perf_counter()-began)*1000
        if error:
            check['submission_error']=error
        return (latest,self_token,projected if projected is not None else incoming,
                incoming_token,error)

    def _epoch(self):
        return (self.goal_epoch,self.clock_epoch,self.revision,
                (self.executor_state or {}).get('session'))

    def _drain(self, caller):
        """Only this phase mutates input state. Caller holds the receiver lock."""
        stamp=rospy.Time.now().to_sec()
        self.clock(stamp)
        if self.manage_source:
            self.release_odometry(stamp,caller,time.monotonic())
            self.release_prediction(stamp)
        return stamp

    def _binding(self):
        grid=self.grid
        pred=self.cache.prediction or {}
        ack=self.executor_state or {}
        return dict(epoch=self._epoch(),previous_slot=self.slots.last_committed,
            active_ack=tuple(ack.get(k) for k in ('id','slot_start','until')),
            map_version=(self.grid_token,getattr(grid,'map_id',None),getattr(grid,'revision',None),
                         getattr(grid,'stamp',None),getattr(grid,'scene_session',None)),
            prediction_version=(self.prediction_token,id(self.cache.prediction),pred.get('scene_session'),
                                pred.get('scene_sequence'),pred.get('stamp')),
            state_stamp=getattr(self.estimator,'stamp',None) if self.manage_source else None)

    def _commit_error(self,result,checked,stamp):
        """Pure gate on the drained versions. Geometry was validated outside the lock."""
        latest,token,projected,pred_token,_=checked
        check=result['publication_check']
        candidate=result['candidate']
        if stamp<check['snapshot_ros']:return 'publication_clock_reset'
        if stamp>=candidate.start:return 'candidate_start_missed'
        if time.perf_counter()>=result['submission_deadline']:return 'publication_budget_exceeded'
        current=self._binding()
        if check['epoch']!=current['epoch'] or self.chain_broken_reason:
            return 'publication_revision_changed'
        if self.execution_enabled:
            if (check['previous_slot']!=current['previous_slot'] or
                    check['active_ack']!=current['active_ack']):return 'executor_activation_changed'
            if self.slots.last_committed is not None:
                active=self.executor_state
                prior=next((cid for cid,curve,until in self.issued
                    if abs(curve.start-self.slots.last_committed)<1e-6
                    and abs(until-candidate.start)<1e-6 and until>stamp),None)
                if (prior is None or not active or active['id']!=prior
                        or not -0.02<=stamp-active['stamp']<=.05
                        or not abs(active['slot_start']-self.slots.last_committed)<1e-6
                        or not abs(active['until']-candidate.start)<1e-6 or stamp>=active['until']):
                    return 'executor_activation_unconfirmed'
        if self.grid is not latest or self.map_pending or check['map_version']!=current['map_version']:
            return 'publication_map_changed'
        if self.cache.prediction_error or self.cache.prediction is None:return 'prediction_invalid_at_commit'
        if check['prediction_version']!=current['prediction_version']:return 'publication_prediction_changed'
        if check['state_stamp']!=current['state_stamp']:return 'publication_state_changed'
        if result.get('status')=='FALLBACK_BRAKE' and (
                self.backups is None or self.backups.generation!=result['backup_binding']['generation']):
            return 'backup_superseded'
        try:
            if self.manage_source:
                self.validate_source(stamp)
                if self.estimator.stamp is None or not 0<=stamp-self.estimator.stamp<=.2:
                    return 'moving_state_stale'
            elif self.require_static:
                stale=latest.freshness(stamp,self.refiner.max_map_age)
                if stale:return stale
        except (ValueError,TypeError,KeyError,OverflowError) as exc:
            return str(exc)
        age_error=self._time_error(result,projected,stamp)
        if age_error:return age_error
        if self.execution_enabled:
            if abs(candidate.start-result['slot_start'])>1e-6 or candidate.end<result['slot_end']-1e-6:
                return 'publication_slot_changed'
        return None

    def _time_error(self,result,projected,stamp):
        """Constant-size time gate over the already validated immutable snapshot."""
        check=result['publication_check']
        if not np.isfinite(stamp) or stamp<check.get('refresh_ros',check['snapshot_ros']):return 'publication_clock_reset'
        if stamp>=check['start']:return 'candidate_start_missed'
        if self.manage_source:
            if not 0<=stamp-check['state_stamp']<=.2:return 'moving_state_stale'
            if not 0<=stamp-self.odom.header.stamp.to_sec()<=.2:return 'odometry_stale'
        if self.require_static and stamp-check['map_version'][3]>self.refiner.max_map_age:
            return 'map_stale'
        if stamp-projected['stamp']>self.refiner.max_age+1e-9:return 'prediction_stale'
        if stamp>check['obstacle_valid_through']:return 'invalid_or_stale_obstacle'
        if stamp>=check['risk_expiry']:return 'expired_active_risk'
        if self.execution_enabled and check['previous_slot'] is not None:
            active=self.executor_state
            if stamp>=active['until'] or stamp-active['stamp']>.05:return 'executor_activation_unconfirmed'
        if time.perf_counter()>=result['submission_deadline']:return 'publication_budget_exceeded'
        return None

    def _signing_error(self,result,projected,checked_at,stamp):
        # The clock can advance independently of our receiver lock. Do not
        # release a newly eligible input here: the next snapshot must own it.
        if stamp<checked_at:return 'publication_clock_reset'
        if self.manage_source:
            if self.pending_odom and (self.pending_odom[0].header.stamp.to_sec()<=stamp
                                      or time.monotonic()-self.pending_odom[1]>.02):
                return 'publication_state_changed'
            if self.pending_prediction and (self.pending_prediction[0]['stamp']<=stamp
                                            or time.monotonic()-self.pending_prediction[1]>.02):
                return 'publication_prediction_changed'
        return self._time_error(result,projected,stamp)

    def _publish_attempt(self,result,checked):
        stamp=self._drain('pre_stage')
        result['stage_ros']=stamp
        reason=self._commit_error(result,checked,stamp)
        if reason=='publication_state_changed':
            reason=self._refresh_odometry(result,checked,stamp)
        if reason:return reason
        if self.next_id>0xffffffff:return 'candidate_id_exceeds_command_range'
        cid=self.next_id
        self.next_id+=1
        candidate=result['candidate']
        trajectory=spline_message(candidate,cid)
        if getattr(self, 'use_view_yaw', False):
            from dynamic_obstacle_sim.candidate_refiner import crossing_yaw
            trajectory.yaw_pts = crossing_yaw(candidate.evaluate(candidate.start),
                                              checked[2]['obstacles'])
        elif getattr(self.refiner, 'forward_multi', False) and getattr(self, 'goal', None) is not None:
            delta = self.goal[:2] - candidate.evaluate(candidate.start)[:2]
            if np.linalg.norm(delta) > .1:
                trajectory.yaw_pts = [float(np.arctan2(delta[1], delta[0]))]
        until=min(candidate.end,candidate.start+self.cycle_period)
        if self.execution_enabled:
            permit=CandidateExecutionPermit()
            permit.header.frame_id=self.frame
            permit.goal_epoch=self.goal_epoch
            permit.candidate_id=cid
            permit.start_time=rospy.Time.from_sec(candidate.start)
            permit.end_time=rospy.Time.from_sec(candidate.end)
            permit.valid_until=rospy.Time.from_sec(until)
            permit.reason='snapshot_submission_passed'
            permit.map_id=checked[0].map_id
            permit.map_revision=checked[0].revision
            permit.prediction_stamp=rospy.Time.from_sec(checked[2]['stamp'])
        self.trajectory_pub.publish(trajectory)
        if self.execution_enabled:
            checked_at=self._drain('pre_permit')
            reason='publication_clock_reset' if checked_at<stamp else self._commit_error(result,checked,checked_at)
            if not reason:
                issued_at=rospy.Time.now().to_sec()
                reason=self._signing_error(result,checked[2],checked_at,issued_at)
                if reason=='publication_clock_reset':self.clock(issued_at)
            if reason:
                result['publication_check']['unpermitted_trajectory_id']=cid
                self.cancel_candidate_pub.publish(Int64(data=cid))
                return reason
            permit.header.stamp=rospy.Time.from_sec(issued_at)
            try:
                self.permit_pub.publish(permit)
            except Exception:
                # Delivery may have happened. An exact staged cancellation is insufficient.
                self.revoke_candidates('permit_delivery_uncertain')
                return 'permit_delivery_uncertain'
            result['commit_ros_time']=rospy.Time.now().to_sec()
            result['issued_at']=issued_at
            if result['status']=='FALLBACK_BRAKE':
                self.backups.authorized(cid,result['backup_binding']['generation'],candidate.start)
        self.slots.commit(candidate.start)
        self.committed_start=candidate.start
        self.last_candidate=candidate
        self.issued.append((cid,candidate,until))
        result.update(candidate_id=cid,execution_authorized=self.execution_enabled)
        return None

    @contextmanager
    def submission_transaction(self, result, grid, token, pred, pred_token, revision,
                               recover=None, publish=False):
        """One retry budget covers unlocked certification, staging and recovery."""
        deadline=result.get('submission_deadline',time.perf_counter())
        history=result['submission_history']=[]
        races=('publication_inputs_changed','publication_state_changed',
               'publication_map_changed','publication_prediction_changed')
        self._tx_static_cache=set()
        try:
            for attempt in range(3):
                if self.map_pending and result.get('candidate') is not None:
                    # Avoid spending multiple attempts on one pending map.
                    # Wait outside the lock and reserve time for certification.
                    reserve = max(.015, getattr(self, 'commit_reserve', .015))
                    self.map_ready.wait(max(0., min(.030, deadline-time.perf_counter()-reserve)))
                checked=self.recheck_updated_inputs(result,grid,token,pred,pred_token,revision)
                result['submission_recheck_attempts']=attempt+1
                latest,latest_token,projected,incoming_token,error=checked
                with self.lock:
                    check=result.get('publication_check',{})
                    if result.get('candidate') is not None and not error:
                        if revision!=self.revision:
                            error='publication_revision_changed'
                        elif (latest is not self.grid or latest_token!=self.grid_token
                              or incoming_token!=self.prediction_token):
                            error='publication_inputs_changed'
                        elif publish:
                            error=self._publish_attempt(result,checked)
                    check=result.get('publication_check',{})
                    cancelled_id=check.get('unpermitted_trajectory_id')
                    entry=dict(attempt=attempt+1,error=error,
                        cancelled_id=cancelled_id,
                        candidate_status=result.get('status'),
                        state_stamp=check.get('state_stamp'),recheck_ms=check.get('recheck_ms'),
                        map_revision=getattr(latest,'revision',None),
                        prediction_token=incoming_token,
                        prediction_sequence=projected.get('scene_sequence') if isinstance(projected,dict) else None)
                    history.append(entry)
                    if not error and 'remaining_clearance' in check:
                        result['clearance_lower_bound']=check['remaining_clearance']
                    retry=(attempt<2 and self.revision==revision and time.perf_counter()+.005<deadline)
                    stale_pred=(error in ('invalid_or_stale_obstacle','expired_active_risk')
                                and getattr(self,'expiry_refresh',False))
                    wait_stale=(retry and stale_pred and result.get('candidate') is not None
                                and time.perf_counter()+max(.015,getattr(self,'commit_reserve',.015))<deadline)
                    geom_fail=bool(error and error.startswith(('latest_map_recheck_failed:',
                                'latest_prediction_recheck_failed:','submission_clearance_reserve')))
                    race_escalate=bool(error in races and attempt==1
                                       and result.get('status')!='FALLBACK_BRAKE')
                    replace=(retry and recover is not None and time.perf_counter()+.008<deadline
                             and (geom_fail or race_escalate))
                    if not replace and not wait_stale and not (retry and error in races):
                        yield (*checked[:-1],error)
                        return
                if wait_stale:
                    reserve=max(.015,getattr(self,'commit_reserve',.015))
                    wait_end=min(time.perf_counter()+.025,deadline-reserve)
                    while time.perf_counter()<wait_end:
                        with self.lock:
                            if self.prediction_token!=incoming_token or self.revision!=revision:
                                break
                        time.sleep(.002)
                    continue
                if replace:
                    replacement=recover()
                    if replacement is None:
                        if geom_fail:
                            with self.lock:
                                yield (*checked[:-1],error)
                            return
                        entry['recovery_decision']='race_fallback_to_primary'
                    else:
                        entry['recovery_decision']='switched_to_'+str(replacement.get('status','UNKNOWN'))
                        result.setdefault('submission_recovery_first_reason',error)
                        result.update(replacement)
        finally:
            self._tx_static_cache=None

    @staticmethod
    def _continuation_needs_replan(result):
        check=result.get('publication_check',{})
        return (result.get('status')=='CONTINUATION' and
                (check.get('full_dynamic_recheck')=='NOMINAL_CONFLICT'
                 or check.get('submission_change_status') in (
                    'submission_clearance_reserve','submission_risk_state_changed',
                    'submission_environment_changed','submission_object_set_changed',
                    'submission_prediction_time_delta')))

    def _replan_continuation_on_reserve(self, result, spline, current_pred, query,
                                        current_grid, state, display_goal, previous,
                                        execution_start, cycle_deadline,
                                        allow_primary_conflict=False):
        needs = self._continuation_needs_replan(result)
        if not needs and allow_primary_conflict:
            check = result.get('publication_check', {})
            needs = (
                result.get('status') in ('UNCHANGED_CANDIDATE', 'DYNAMIC_CANDIDATE')
                and check.get('full_dynamic_recheck') == 'NOMINAL_CONFLICT'
            )
        if (not needs
                or spline is None or state is None
                or time.perf_counter()+.012>=cycle_deadline):
            return None
        replan_timeout=max(.005,cycle_deadline-time.perf_counter()-.008)
        try:
            replanned=self.refiner.refine(
                spline,current_pred,query,self.aligned,
                current_grid if self.require_static else None,
                state=state,goal=display_goal,previous=previous,
                start_time=execution_start,timeout=replan_timeout)
            result['continuation_replan_attempted']=True
            result['continuation_replan_status']=replanned.get('status')
            result['continuation_replan_reason']=replanned.get('reason')
            if (replanned.get('candidate') is not None
                    and replanned.get('dynamic_verified')
                    and (not self.require_static or replanned.get('static_verified'))):
                return replanned
        except (ValueError,KeyError,TypeError,OverflowError) as exc:
            result['continuation_replan_attempted']=True
            result['continuation_replan_status']='ERROR'
            result['continuation_replan_reason']=str(exc)
        return None

    def _active_tracking(self,curve,begin,until,now,estimator):
        from dynamic_obstacle_sim.candidate_refiner import basis
        state=estimator.at(now,begin,curve)
        commanded=np.array([basis(curve)(begin-curve.start+curve.u[3],i)@curve.points for i in range(3)])
        delta=np.linalg.norm(commanded-state,axis=1)
        if getattr(self,'tracking_tube_handover',False):
            dt=max(0.,float(until-begin))
            tube=float(delta[0]+dt*delta[1]+.5*dt*dt*delta[2])
            if delta[0]>self.tracking_handover_pos_bound or tube>min(self.refiner.static_margin,self.refiner.margin):
                raise ValueError('active_tracking_error')
        elif np.any(delta>[.05,.10,.20]):
            raise ValueError('active_tracking_error')

    def _handover_error(self,check,estimator,now,candidate,executed_previous):
        measured_state=estimator.at(now,candidate.start,executed_previous)
        from dynamic_obstacle_sim.candidate_refiner import basis
        command_state=np.array([basis(candidate)(candidate.u[3],i)@candidate.points for i in (0,1,2)])
        if (executed_previous is not None and
                executed_previous.start<=candidate.start<=executed_previous.end):
            u=candidate.start-executed_previous.start+executed_previous.u[3]
            expected=np.array([basis(executed_previous)(u,i)@executed_previous.points for i in (0,1,2)])
            c2=np.max(np.abs(command_state-expected))
            check['executor_handover_c2_error']=float(c2)
            if c2>1e-5:raise ValueError('latest_handover_c2_discontinuity')
            delta=np.linalg.norm(expected-measured_state,axis=1)
        else:
            delta=np.linalg.norm(command_state-measured_state,axis=1)
        check['latest_state_error']=delta.tolist()
        if (executed_previous is not None
                and getattr(self,'tracking_tube_handover',False)):
            # C2 continuity is proven between the two commanded
            # curves above.  Odom acceleration is a filtered velocity
            # derivative, not an actuator acknowledgement; during a
            # newly activated curve it can lag sharply while position
            # and velocity still track.  Reserve its worst-case
            # displacement over the next short permit in BOTH static
            # and dynamic margins instead of treating that derivative
            # as an exact C2 boundary measurement.
            state_error=float(delta[0]+self.cycle_period*delta[1]
                              +.5*self.cycle_period**2*delta[2])
            check['tracking_tube_m']=state_error
            if delta[0]>self.tracking_handover_pos_bound:
                raise ValueError('latest_moving_state_inconsistent')
            # Velocity mismatch is bounded as displacement over the
            # only interval we authorize now.  A fixed instantaneous
            # velocity threshold would reject even when the full
            # position/velocity/acceleration tube remains inside both
            # reserved collision margins.
            if state_error>min(self.refiner.static_margin,self.refiner.margin):
                raise ValueError('latest_tracking_tube_exceeds_margin')
        else:
            if np.any(delta>np.array([.05,.10,.20])):
                raise ValueError('latest_moving_state_inconsistent')
            state_error=float(delta[0])
        return state_error

    def _refresh_odometry(self,result,checked,stamp):
        """Called under the commit lock only on a state-only mismatch.

        Active geometry already covers the shorter remaining interval. Repeat
        both tracking gates and debit any increase from the candidate proof.
        Never transfer a backup certificate or use a different active slot.
        """
        check=result['publication_check']
        if (not self.execution_enabled or not self.manage_source
                or not getattr(self.refiner,'forward_multi',False)
                or result.get('status') not in ('UNCHANGED_CANDIDATE','DYNAMIC_CANDIDATE','CONTINUATION')
                or check.get('previous_slot') is None or not check.get('prediction_rechecked')
                or 'remaining_clearance' not in check or check.get('fast_pred_refresh')):
            return 'publication_state_changed'
        previous=self.active_curve(stamp)
        candidate=result['candidate']
        if (previous is None or abs(previous.start-check['previous_slot'])>1e-6
                or not previous.start<=stamp<candidate.start<=previous.end):
            return 'publication_state_changed'
        fresh=dict(check)
        try:
            self._active_tracking(previous,stamp,candidate.start,stamp,self.estimator)
            bound=self._handover_error(fresh,self.estimator,stamp,candidate,previous)
        except (ValueError,TypeError,KeyError,OverflowError) as exc:
            return str(exc)
        remaining=check['remaining_clearance']-max(0.,bound-check['latest_state_error_bound'])
        if not np.isfinite(bound) or not remaining>check['reserve']:
            return 'publication_state_changed'
        fresh.update(state_stamp=self.estimator.stamp,latest_state_error_bound=bound,
                     state_error_bound=bound,remaining_clearance=remaining,
                     refreshed_from_state_stamp=check['state_stamp'])
        result['publication_check']=fresh
        return self._commit_error(result,checked,stamp)

    def _active_check(self, curve, until, now, grid, prediction, estimator):
        """Prove the unexpired part of an existing lease, never renew it."""
        begin=max(curve.start,now)
        if begin>=until:return
        require_scene_coverage(grid,prediction)
        self._active_tracking(curve,begin,until,now,estimator)
        report=assess(curve,prediction,now,self.refiner.radius,True,margin=self.refiner.margin,
                      check_start=begin,horizon=until-begin,step=.01,max_age=self.refiner.max_age,
                      planning_frame=self.frame)
        if (report['status']!='NOMINAL_CLEAR' or not report['full_window']
                or not grid.verify(window_spans(curve,begin,until),curve.points)[0]):
            raise ValueError('active_short_segment_risk')

    def _retain_active(self, epoch, deadline):
        """After a failed transaction decide separately whether the old lease may finish."""
        try:
            with self.lock:
                stamp=self._drain('retain_active')
                live=[entry for entry in self.issued if entry[2]>stamp]
                if not live:return
                if epoch!=self._epoch() or self.map_pending or self.cache.prediction_error or self.cache.prediction is None:
                    raise ValueError('active_inputs_unavailable')
                self.validate_source(stamp)
                binding=self._binding()
                grid,pred,est=self.grid,self.cache.prediction,copy.deepcopy(self.estimator)
            for cid,curve,until in live:
                if time.perf_counter()>=deadline:raise ValueError('active_verification_deadline')
                self._active_check(curve,until,stamp,grid,pred,est)
            with self.lock:
                now=self._drain('retain_confirm')
                self.validate_source(now)
                if binding!=self._binding() or self.map_pending or not self.prediction_is_ready(now):
                    raise ValueError('active_verification_changed')
        except (ValueError,TypeError,KeyError,OverflowError) as exc:
            with self.lock:
                if self.issued:self.revoke_candidates(str(exc))

    def _prepare_successor(self,result,deadline):
        from dynamic_obstacle_sim.candidate_refiner import basis
        curve=result['candidate']
        start=curve.start+self.cycle_period
        decision=dict(candidate_id=result['candidate_id'],target_slot=start)
        try:
            with self.lock:
                now=self._drain('backup_snapshot')
                epoch=self._epoch()
                if epoch!=result['publication_check']['epoch'] or self.last_candidate is not curve:
                    raise ValueError('superseded')
                if self.map_pending or self.cache.prediction_error or self.grid is None or self.cache.prediction is None:
                    raise ValueError('missing_inputs')
                self.validate_source(now)
                est=copy.deepcopy(self.estimator)
                grid,pred=self.grid,self.cache.prediction
                generation=self.backups.generation
                decision.update(snapshot_ros=now,state_stamp=est.stamp,epoch=epoch,
                    map_revision=grid.revision,map_token=self.grid_token,prediction_token=self.prediction_token,
                    prediction_stamp=pred['stamp'],prediction_sequence=pred.get('scene_sequence'))
            if now>=start or time.perf_counter()>=deadline:raise ValueError('deadline_missed')
            validate_prediction(pred,now,self.refiner.max_age,self.frame)
            require_scene_coverage(grid,pred)
            measured=est.at(now,start,curve)
            if curve.end<start-1e-9:raise ValueError('committed_curve_too_short')
            u=min(start,curve.end)-curve.start+curve.u[3]
            state=np.array([basis(curve)(u,i)@curve.points for i in range(3)])
            tracking=dict(commanded_state=state.tolist(),measured_state=measured.tolist(),
                          measurement_stamp=est.stamp,comparison_time=start)
            request=self.backups.request(state,start,self.cycle_period,pred,grid,now,self.refiner,
                epoch,tracking=tracking,expected_generation=generation,deadline=deadline)
            decision.update(result='request_submitted',generation=request)
        except (ValueError,TypeError,KeyError,OverflowError) as exc:
            reason=str(exc)
            kind=reason if reason in ('missing_inputs','superseded','deadline_missed') else (
                'state_invalid' if reason.startswith(('moving_','odometry_')) else 'snapshot_invalid')
            decision.update(result=kind,reason=reason)
        return decision

    def await_risk_transition(self, deadline):
        """Do not solve on an expired V6 risk while its successor is in transit.

        This is a planner-only wait. The independent active-lease watchdog
        stays live. No old observation is used to certify motion.
        """
        with self.lock:
            old=self.cache.prediction
            if not old or old.get('separation_version')!=6 or not old.get('obstacles'):
                return None
            now=rospy.Time.now().to_sec()
            if not any(now-o['observation']>=3. for o in old['obstacles']):
                return None
            epoch=(self.clock_epoch,self.goal_epoch,self.revision)
        from dynamic_obstacle_sim.risk_lifecycle import legal_retired_ids
        while time.perf_counter()<deadline:
            with self.lock:
                if epoch!=(self.clock_epoch,self.goal_epoch,self.revision):
                    return 'risk_transition_epoch_changed'
                new=self.cache.prediction
                if self.cache.prediction_error or not new:return 'risk_transition_invalid'
                if new is not old:
                    if (new.get('scene_session')!=old.get('scene_session') or
                            new.get('separation_version')!=6 or new['stamp']<=old['stamp'] or
                            new['scene_sequence']<old['scene_sequence']):
                        return 'risk_transition_identity_changed'
                    try:
                        validate_prediction(new,rospy.Time.now().to_sec(),self.refiner.max_age,self.frame)
                        retired=legal_retired_ids(new)
                        remaining={o['id'] for o in new['obstacles']}|set(new.get('resolved_risk_ids',()))
                        for o in old['obstacles']:
                            if o['id'] in remaining:continue
                            if o['id'] not in retired:return 'risk_transition_unexplained_loss'
                            record=new['retirements'][o['id']]
                            if (record['sequence']<old['scene_sequence'] or record['stamp']<old['stamp']
                                    or (record['reason']=='expired_3s' and record['stamp']-o['observation']<3.-1e-9)):
                                return 'risk_transition_invalid_retirement'
                    except (KeyError,TypeError,ValueError):return 'risk_transition_invalid'
                    return None
            time.sleep(.0005)
        return 'risk_transition_timeout'

    @timed_callback
    def tick(self, event):
        began=time.perf_counter()
        began_cpu=time.thread_time()
        self._ensure_slot_state()
        cycle_deadline=began+self.cycle_period-self.finalize_reserve
        transition_error=self.await_risk_transition(min(began+.010,cycle_deadline))
        source_ms=0.
        with self.lock:
            now=rospy.Time.now().to_sec();self.clock(now)
            if now<=0 or now==getattr(self,"last_tick_ros",None):return
            self.last_tick_ros=now
            pending=getattr(self,'pending_prediction',None)
            if pending:
                incoming,received=pending
                if incoming['stamp']<=now:
                    if time.monotonic()-received<=.2:
                        previous=self.cache.prediction
                        self.cache.set_prediction(incoming,now)
                        if self.cache.prediction is not previous:self.prediction_token+=1
                        self.prediction_event("deferred_released" if self.cache.prediction is incoming else "discarded_old",incoming)
                    self.pending_prediction=None
            if self.manage_source and not getattr(self,'async_workers',False):
                source_began=time.perf_counter()
                self.request_source(now)
                source_ms=(time.perf_counter()-source_began)*1000
                self.last_refine=now
            spline,pred,revision=self.cache.spline,copy.deepcopy(self.cache.prediction),self.revision
            solve_epoch=self._epoch()
            backup_generation=self.backups.generation if self.backups is not None else None
            pred_token=self.prediction_token
            grid,grid_token=self.grid,self.grid_token
            display_goal=self.goal.copy() if self.manage_source and self.goal is not None else None
            display_session=self.session
            error=transition_error or self.cache.trajectory_error or self.cache.prediction_error
            if self.execution_enabled and self.chain_broken_reason is not None:
                error='execution_chain_broken:'+self.chain_broken_reason
            previous=getattr(self,'last_candidate',None)
            executed_previous=self.active_curve(now) if getattr(self,'execution_enabled',False) else None
            # Continuous fixed-period slot: the next start is the previous
            # committed/executor-confirmed end, never now+lead.
            slot_error=None;target=None
            scheduled_ros=getattr(event,'current_expected',None)
            scheduled_ros=scheduled_ros.to_sec() if scheduled_ros is not None else None
            try:
                target=self.slots.target(now,executed_previous.start if executed_previous is not None else None,
                    scheduled_release=scheduled_ros if self.execution_enabled else None)
                execution_start=target.start;slot_end=target.end
            except ValueError as exc:
                slot_error=str(exc);execution_start=now+self.refiner.lead;slot_end=execution_start+self.cycle_period
                target=None
            self.last_target=target.as_dict() if target is not None else None
            error=error or slot_error
            if (self.execution_enabled and self.slots.last_committed is not None
                    and executed_previous is None):
                error=error or 'executor_ack_missing_for_continuation'
            state=None;handover={};governor=None
            expected=getattr(event,"wall_expected",began)
            queue_delay=max(0.,began-expected)
            if self.require_static:error=error or self.grid_error
            if self.truth_guard is not None:
                self.aligned=self.geometry_ready(now)
                error=error or self.truth_guard.error(now,time.monotonic(),grid.stamp if grid else None)
            try:
                if self.manage_source and not error:
                    if executed_previous is not None and executed_previous.start<=execution_start<executed_previous.end:
                        # Exact C2 command boundary at the handover time.
                        from dynamic_obstacle_sim.candidate_refiner import basis
                        boundary=np.array([basis(executed_previous)(execution_start-executed_previous.start+executed_previous.u[3],i)@executed_previous.points for i in (0,1,2)])
                        if self.estimator.stamp is None or not 0<=now-self.estimator.stamp<=.2:
                            raise ValueError('moving_state_stale')
                        state=boundary
                        handover=dict(measured_state=None,command_error=[0.,0.,0.],state_source='executor_curve_boundary')
                    else:
                        state=self.estimator.at(now,execution_start,executed_previous)
                        if (executed_previous is None
                                and getattr(self.refiner,'tracking_mode','off')=='governed'
                                and display_goal is not None
                                and np.linalg.norm(state[1])<=.05
                                and np.linalg.norm(self.estimator.velocity)<=.05
                                and np.linalg.norm(state[2])<=.10):
                            fwd=display_goal-self.estimator.position
                            fdist=float(np.linalg.norm(fwd))
                            if fdist>.1:
                                fwd=fwd/fdist
                                v_init=self.estimator.velocity.copy()
                                a_init=state[2].copy()
                                clamped=False
                                if float(v_init@fwd)<0.:
                                    v_init=v_init-float(v_init@fwd)*fwd
                                    clamped=True
                                if float(a_init@fwd)<0.:
                                    a_init=a_init-float(a_init@fwd)*fwd
                                    clamped=True
                                if clamped:
                                    dt_init=execution_start-self.estimator.stamp
                                    state=np.array([
                                        self.estimator.position+dt_init*v_init+.5*dt_init*dt_init*a_init,
                                        v_init+dt_init*a_init,
                                        a_init])
                    if getattr(self.refiner,'tracking_mode','off')!='off':
                        measured_state=self.estimator.at(now,execution_start,executed_previous)
                        governor=self.tracking_governor.update(now,state,measured_state)
                        self.refiner.tracking_scale=min(governor['scale'],self.tracking_scale_cap)
                        self.refiner.tracking_measured=measured_state.copy()
                        governor.update(measured_state=measured_state.tolist(),commanded_state=state.tolist(),
                            comparison_time=execution_start,measurement_stamp=self.estimator.stamp,
                            nominal_speed=self.refiner.nominal_speed,nominal_acc=self.refiner.nominal_acc,
                            nominal_jerk=self.refiner.nominal_jerk)
            except ValueError as exc:error=str(exc)
        backup_at_release=(self.backups.stats(execution_start,now,solve_epoch) if self.backups is not None else None)
        if pred is not None:self.prediction_event("solve_locked",pred)
        result=None;backup_attempted=False;replan_attempted=False;result_preflight_ms=0.
        # Before the first motion a verified backup must exist for this slot.
        if getattr(self,'backups',None) is not None and not error and state is not None and target is not None:
            if self.slots.last_committed is None:
                if self.slots.last_start is None or abs(self.slots.last_start-(execution_start-self.cycle_period))<=1e-6:
                    preflight_start=time.perf_counter()
                    try:self.backups.prepare_now(state,execution_start,self.cycle_period,pred,grid,now,self.refiner,solve_epoch,expected_generation=backup_generation)
                    except (ValueError,TypeError,KeyError) as exc:result=dict(status='REJECTED',reason='backup_unavailable_before_motion:'+str(exc),candidate=None)
                    finally:result_preflight_ms=(time.perf_counter()-preflight_start)*1000
        fresh_slack=execution_start-now
        if (governor and governor['recovery_requested'] and self.refiner.tracking_mode=='governed'
                and not error and self.backups is not None):
            backup_attempted=True
            backup,binding=self.backups.take(execution_start,self.cycle_period,state,pred,grid,now,
                self.refiner,solve_epoch,measured_state=measured_state)
            if backup is not None:
                result=backup;result['primary_reason']='tracking_trend_recovery'
        if result is None and not error and fresh_slack>=.02 and (state is not None or not self.manage_source):
            # Lead time is on the ROS clock; the budget term stays on the wall clock.
            # Reserve 10 ms inside the existing 75 ms primary window when a legal recovery
            # path exists, keeping the 100 ms cycle, 90 ms publication deadline, 15 ms commit
            # reserve, and 10 ms finalize reserve contract unchanged.
            has_recovery_path = (
                getattr(self.refiner, 'tracking_mode', 'off') != 'controller_test'
                and state is not None
                and (executed_previous is not None or getattr(self, 'backups', None) is not None)
            )
            recovery_reserve = 0.010 if has_recovery_path else 0.0
            avail_primary = cycle_deadline - time.perf_counter() - self.commit_reserve - recovery_reserve
            if has_recovery_path and avail_primary < 0.005:
                result = dict(status='REJECTED', reason='compute_budget_exceeded',
                              budget_exit_phase='pre_primary_refine', candidate=None)
            else:
                refine_timeout = max(.001, min(fresh_slack - .005, max(.001, avail_primary)))
                result = self.refiner.refine(spline, pred, now, self.aligned, grid if self.require_static else None,
                                    state=state, goal=display_goal, previous=previous, start_time=execution_start, timeout=refine_timeout)
        primary_solve=result
        # A cheap re-certified continuation of the active trajectory keeps the
        # slot continuous whenever fresh planning failed or had too little lead.
        if (getattr(self.refiner,'tracking_mode','off')!='controller_test' and
                (result is None or result.get('candidate') is None) and not error and state is not None and executed_previous is not None
                and time.perf_counter() + .005 < cycle_deadline):
            cont_began=time.perf_counter()
            try:
                resumed=continuation(executed_previous,execution_start,pred,grid,now,self.refiner,
                                     period=self.cycle_period,state=state)
                result=resumed
                if primary_solve:
                    result['first_failure']=primary_solve['reason']
                    for key in ('solver_calls','attempts','qp_count','timing_ms','processing_ms',
                                'baseline_status','baseline_clearance','budget_exit_phase'):
                        if key in primary_solve:result[key]=primary_solve[key]
            except (ValueError,TypeError,KeyError,OverflowError) as exc:
                if result is None:result=dict(status='REJECTED',reason='continuation_failed:'+str(exc),candidate=None)
                else:result.setdefault('continuation_failure',str(exc))
            self.continuation_ms=(time.perf_counter()-cont_began)*1000
        if result is None:
            result=dict(status='REJECTED',reason=error or 'no_candidate',candidate=None)
        # Read-only selection of a certificate prepared off the critical path.
        if (getattr(self.refiner,'tracking_mode','off')!='controller_test' and
                not backup_attempted and result.get('candidate') is None and not error and state is not None and getattr(self,'backups',None) is not None
                and time.perf_counter() + .005 < cycle_deadline):
            backup_attempted=True
            backup_began=time.perf_counter()
            try:
                backup,binding=self.backups.take(execution_start,self.cycle_period,state,pred,grid,now,
                    self.refiner,solve_epoch,
                    measured_state=measured_state if governor else None)
            except (ValueError,TypeError,KeyError) as exc:
                backup,binding=None,'backup_invalid:'+str(exc)
            self.backup_ms=(time.perf_counter()-backup_began)*1000
            if backup is not None:
                result.update(primary_reason=result['reason'],**backup)
            else:
                result['backup_binding']=binding
        if result.get('primary_reason',result.get('reason','')) in ('static_seed_intersects_occupied_or_boundary','static_outside_map') and self.manage_source:
            with self.lock:
                self.cache.reject_spline('static_reference_requires_ego_replan')
                self.source.next_request=0.
        result.update(planner_session=getattr(self,'planner_session',None),clock_epoch=getattr(self,'clock_epoch',0),
            source_maintenance_ms=source_ms,release_sequence=getattr(event,'release_sequence',self.release_sequence),
            state=state,handover=handover,tracking_governor=governor,submission_deadline=cycle_deadline,
            backup_preparation_ms=result_preflight_ms,slot_target=self.last_target,solve_epoch=solve_epoch,
            slot_start=execution_start,slot_end=slot_end)
        result['input_previous']=previous;result['input_goal']=display_goal
        result['solver_processing_ms']=result.get('processing_ms',0.)
        result['solve_baseline_clearance']=result.get('baseline_clearance')
        result['solve_baseline_status']=result.get('baseline_status')
        result.setdefault('timing_ms',dict.fromkeys(STAGES,0.))
        result['submission_checked']=result.get('candidate') is not None
        submission_began=time.perf_counter()
        if result.get('candidate') is not None:
            result['activation_wait']=self.await_prior_activation(result['candidate'],cycle_deadline)
        def recover():
            nonlocal backup_attempted, replan_attempted
            if not self.execution_enabled or getattr(self.refiner,'tracking_mode','off')=='controller_test':return None
            with self.lock:
                query=self._drain('recover')
                if self._epoch()!=solve_epoch:
                    result['recover_skip_reason']='epoch_changed';return None
                if self.map_pending:
                    result['recover_skip_reason']='map_pending';return None
                if query>=execution_start:
                    result['recover_skip_reason']='query_after_start';return None
                current_grid,current_pred=self.grid,self.cache.prediction
                estimator=copy.deepcopy(self.estimator)
            if current_grid is None or current_pred is None:return None
            if self._continuation_needs_replan(result) and not replan_attempted:
                replan_attempted=True
                replanned=self._replan_continuation_on_reserve(
                    result,spline,current_pred,query,current_grid,state,
                    display_goal,previous,execution_start,cycle_deadline)
                if replanned is not None:
                    return replanned
            if executed_previous is not None and result['status'] not in ('CONTINUATION','FALLBACK_BRAKE'):
                try:
                    cont=continuation(executed_previous,execution_start,current_pred,current_grid,query,
                                      self.refiner,period=self.cycle_period,state=state)
                    if getattr(self.refiner,'forward_multi',False):
                        la=cont.get('continuation_lookahead')
                        err_b=float(result.get('publication_check',{}).get('latest_state_error_bound',0.) or 0.)
                        if (la is not None and (
                                la.get('status')!='NOMINAL_CLEAR'
                                or not la.get('full_window',False)
                                or float(la.get('clearance_lower_bound',-1.))<=err_b)):
                            result['continuation_failure']='continuation_lookahead_conflict'
                            cont=None
                    if cont is not None:
                        return cont
                except (ValueError,KeyError,TypeError,OverflowError) as exc:
                    result['continuation_failure']=str(exc)
            if (not replan_attempted
                    and result.get('status') in ('UNCHANGED_CANDIDATE','DYNAMIC_CANDIDATE')
                    and result.get('publication_check',{}).get('full_dynamic_recheck')=='NOMINAL_CONFLICT'):
                replan_attempted=True
                replanned=self._replan_continuation_on_reserve(
                    result,spline,current_pred,query,current_grid,state,
                    display_goal,previous,execution_start,cycle_deadline,
                    allow_primary_conflict=True)
                if replanned is not None:
                    return replanned
            if backup_attempted or self.backups is None or time.perf_counter()+.005>=cycle_deadline:return None
            backup_attempted=True
            try:measured=estimator.at(query,execution_start,executed_previous)
            except ValueError as exc:
                result['backup_retry_result']=str(exc)
                return None
            backup,why=self.backups.take(execution_start,self.cycle_period,state,current_pred,current_grid,
                query,self.refiner,solve_epoch,measured_state=measured)
            result['backup_retry_result']=why
            return backup

        with self.submission_transaction(result,grid,grid_token,pred,pred_token,revision,recover,True) as checked:
            checked_grid,checked_token,checked_pred,checked_pred_token,reason=checked
            finished=result.get('issued_at',result.get('stage_ros'))
            if finished is None:finished=rospy.Time.now().to_sec()
            commit_ros=result.get('commit_ros_time')
            cid=result.setdefault('candidate_id',-1)
            if reason:
                result.update(primary_reason=result.get('reason'),status='REJECTED',reason=reason,candidate=None,
                              execution_authorized=False,static_verified=False,dynamic_verified=False)
            if result.get('candidate') is None and self.slots.last_committed is not None and self.chain_broken_reason is None:
                self.chain_broken_reason=result.get('reason')
                self.slots.breaks.append('no_safe_candidate:'+str(result.get('reason')))
            result['timing_ms']['submission_recheck']=(time.perf_counter()-submission_began)*1000
            result['processing_ms']=(time.perf_counter()-began)*1000
            result['publication_check'].update(submission_time=finished,
                final_prediction_token=checked_pred_token,
                final_prediction_stamp=checked_pred['stamp'] if checked_pred else None,
                final_map_id=checked_grid.map_id if checked_grid else None,
                final_map_revision=checked_grid.revision if checked_grid else None,
                final_map_stamp=checked_grid.stamp if checked_grid else None,
                final_map_scene_session=checked_grid.scene_session if checked_grid else None,
                final_prediction_scene_session=checked_pred.get('scene_session') if checked_pred else None,
                final_prediction_sequence=checked_pred.get('scene_sequence') if checked_pred else None)
        if result.get('candidate') is not None and self.backups is not None:
            result['backup_decision']=self._prepare_successor(result,cycle_deadline)
        elif self.execution_enabled and result.get('candidate') is None and self.issued:
            self._retain_active(solve_epoch,cycle_deadline)
        result['cycle_cpu_ms'] = (time.thread_time() - began_cpu) * 1000.0
        self.report_pub.publish(report_message(result,finished,spline.traj_id if spline else -1,cid,
            checked_pred['stamp'] if checked_pred else 0.,self.frame))
        diagnostic=(result,spline,pred,grid,now,finished,display_session,display_goal,cid)
        if getattr(self,'diagnostics_worker',None) is not None:self.diagnostics_worker.submit(diagnostic)
        else:self.publish_diagnostics(diagnostic)
        if getattr(self,'event_pub',None) is not None:
            _sc = result.get('solver_calls') or []
            self.event_pub.publish(json.dumps(dict(event='cycle',stamp=finished,candidate_id=cid,status=result['status'],
                planner_session=getattr(self,'planner_session',None),clock_epoch=getattr(self,'clock_epoch',0),
                reason=result['reason'],primary_reason=result.get('primary_reason'),
                first_failure=result.get('first_failure'),budget_exit_phase=result.get('budget_exit_phase'),
                failure_phase=result.get('failure_phase'),
                submit_ms=result['processing_ms'],cycle_ms=(time.perf_counter()-began)*1000,
                baseline_status=result.get('solve_baseline_status'),source_maintenance_ms=source_ms,
                diagnostic_dropped=getattr(getattr(self,'diagnostics_worker',None),'dropped',0),
                map_updates_coalesced=getattr(getattr(self,'map_worker',None),'dropped',0),
                deadline_miss=time.perf_counter()-began>self.cycle_period*1.0 or queue_delay>.01,queue_delay_ms=queue_delay*1000,
                scheduled_wall_time=expected if scheduled_ros is None else None,
                scheduled_ros_time=scheduled_ros,actual_time=now,wall_start=began,execution_start=execution_start,
                commit_ros_time=commit_ros,
                slot_target=self.last_target,slot_end=slot_end,
                backup_at_release=backup_at_release,backup_decision=result.get('backup_decision'),submission_history=result.get('submission_history'),
                backup=self.backups.stats(execution_start,finished,solve_epoch) if self.backups is not None else None,
                backup_ms=self.backup_ms,continuation_ms=self.continuation_ms,
                cycle_cpu_ms=result['cycle_cpu_ms'],
                qp_build_ms=result['timing_ms'].get('qp_build', 0.),
                osqp_solve_ms=result['timing_ms'].get('osqp_solve', 0.),
                osqp_iters=[int(c.get('osqp_iters', 0)) for c in _sc],
                warm_x_used=[bool(c.get('warm_x_used', False)) for c in _sc],
                chain_broken_reason=self.chain_broken_reason,
                release_sequence=getattr(event,"release_sequence",self.release_sequence),missed_releases=getattr(event,"missed_releases",0),
                publication_check={k:(None if isinstance(v,float) and not np.isfinite(v) else v)
                    for k,v in result['publication_check'].items() if k not in ('checked_prediction','timing_ms')},
                timing_ms=result['timing_ms'],goal_epoch=getattr(self,'goal_epoch',0))))
        self.release_sequence+=1


if __name__ == '__main__':
    rospy.init_node('dynamic_candidate_refiner')
    Node(); rospy.spin()
