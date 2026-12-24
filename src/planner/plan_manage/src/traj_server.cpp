#include "bspline_opt/uniform_bspline.h"
#include "nav_msgs/Odometry.h"
#include "ego_planner/Bspline.h"
#include "ego_planner/CandidateExecutionPermit.h"
#include "quadrotor_msgs/PositionCommand.h"
#include "std_msgs/Empty.h"
#include "std_msgs/Int64.h"
#include "std_msgs/String.h"
#include "plan_manage/trajectory_schedule.h"
#include "visualization_msgs/Marker.h"
#include <ros/ros.h>
#include <limits>
#include <sstream>
#include <iomanip>

ros::Publisher pos_cmd_pub;

quadrotor_msgs::PositionCommand cmd;
double pos_gain[3] = {0, 0, 0};
double vel_gain[3] = {0, 0, 0};

using ego_planner::UniformBspline;

struct ScheduledCurves {
  vector<UniformBspline> motion;
  double view_yaw = std::numeric_limits<double>::quiet_NaN();
};
bool use_view_yaw_ = false, forward_multi_ = false;
ego_planner::TrajectorySchedule<ScheduledCurves> schedule_;
ros::Publisher status_pub;
std::string command_frame_;
ros::Time time_last_;
double max_axis_speed_=1.,max_axis_acceleration_=1.,max_z_acceleration_=1.,max_axis_jerk_=0.;
std::string server_session_;

void status(const std::string &event)
{
  std::ostringstream text;
  text << "event=" << event << ";active_id=" << (schedule_.active ? schedule_.active->id : -1)
       << ";pending_id=" << (schedule_.pending ? schedule_.pending->id : -1)
       << ";strict=" << schedule_.strict << ";stamp=" << std::fixed << std::setprecision(9) << ros::Time::now().toSec()
       << ";active_until=" << schedule_.activeUntil() << ";server_session=" << server_session_
       << ";last_slot_start=" << schedule_.lastSlotStart()
       << ";pending_slot_start=" << schedule_.pendingSlotStart()
       << ";active_slot_start=" << schedule_.activeSlotStart()
       << ";last_submit_continuous=" << (schedule_.lastSubmitContinuous()?1:0)
       << ";slot_period=" << schedule_.slot_period;
  std_msgs::String msg; msg.data = text.str(); status_pub.publish(msg);
}

void cancelCallback(const std_msgs::Int64ConstPtr &msg)
{
  if (msg->data < 0) { status("invalid_cancel_watermark"); return; }
  schedule_.cancelBefore(msg->data);
  status("cancelled_before_id_"+std::to_string(msg->data));
}

void cancelCandidateCallback(const std_msgs::Int64ConstPtr &msg)
{
  if (msg->data < 0) { status("invalid_cancel_id"); return; }
  schedule_.cancelCandidate(msg->data);
  status("cancelled_candidate_"+std::to_string(msg->data));
}

void permitCallback(const ego_planner::CandidateExecutionPermitConstPtr &msg)
{
  if (msg->header.frame_id!=command_frame_) { status("permit_wrong_frame"); return; }
  if (msg->revoked) { schedule_.cancelBefore(static_cast<int64_t>(msg->candidate_id)+1); return; }
  status(schedule_.permit(msg->candidate_id,msg->goal_epoch,msg->start_time.toSec(),msg->end_time.toSec(),
                          msg->valid_until.toSec(),ros::Time::now().toSec()));
}

// yaw control
double last_yaw_, last_yaw_dot_;
double time_forward_;

// Activation is a change of authorized schedule, not a command sample. A ROS
// command timer may not fire again while /clock pauses just after a boundary.
// Poll with wall time, but decide ONLY from the unchanged ROS time and lease.
std::string refreshSchedule(const ros::Time &now)
{
  const std::string event = schedule_.advance(now.toSec());
  if (event == "clock_reset")
  {
    time_last_ = now; last_yaw_ = last_yaw_dot_ = 0.;
  }
  if (!event.empty()) status(event);
  return event;
}

void stateCallback(const ros::WallTimerEvent &event)
{
  refreshSchedule(ros::Time::now());
  static ros::WallTime last_report;
  if ((event.current_real-last_report).toSec() >= .02)
  {
    status("state"); last_report=event.current_real;
  }
}

void bsplineCallback(ego_planner::BsplineConstPtr msg)
{
  // Validate before the spline constructor/derivatives index the supplied arrays.
  if (msg->order != 3 || msg->pos_pts.size() < 4 || msg->pos_pts.size() > 512 ||
      msg->knots.size() != msg->pos_pts.size()+4 || msg->traj_id < 0 ||
      static_cast<uint64_t>(msg->traj_id) > std::numeric_limits<uint32_t>::max())
  { status("invalid_spline_shape_or_id"); return; }
  for (size_t i = 0; i < msg->knots.size(); ++i)
    if (!std::isfinite(msg->knots[i]) || (i && msg->knots[i] <= msg->knots[i-1]))
    { status("invalid_knots"); return; }
  for (const auto &p : msg->pos_pts)
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
    { status("invalid_control_point"); return; }

  Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());

  Eigen::VectorXd knots(msg->knots.size());
  for (size_t i = 0; i < msg->knots.size(); ++i)
  {
    knots(i) = msg->knots[i];
  }

  for (size_t i = 0; i < msg->pos_pts.size(); ++i)
  {
    pos_pts(0, i) = msg->pos_pts[i].x;
    pos_pts(1, i) = msg->pos_pts[i].y;
    pos_pts(2, i) = msg->pos_pts[i].z;
  }

  UniformBspline pos_traj(pos_pts, msg->order, 0.1);
  pos_traj.setKnot(knots);

  vector<UniformBspline> curves{pos_traj};
  curves.push_back(curves[0].getDerivative());
  curves.push_back(curves[1].getDerivative());
  for (auto &curve : curves)
    if (!curve.getControlPoint().allFinite()) { status("invalid_derivative"); return; }
  if (schedule_.strict && (curves[1].getControlPoint().cwiseAbs().maxCoeff()>max_axis_speed_+1e-5 ||
      curves[2].getControlPoint().cwiseAbs().maxCoeff()>max_axis_acceleration_+1e-5 ||
      curves[2].getControlPoint().row(2).cwiseAbs().maxCoeff()>max_z_acceleration_+1e-5 ||
      (max_axis_jerk_>0 && curves[2].getDerivative().getControlPoint().cwiseAbs().maxCoeff()>max_axis_jerk_+1e-5)))
  { status("candidate_axis_limit"); return; }
  const double start = msg->start_time.toSec();
  const double now = ros::Time::now().toSec();
  if (schedule_.clock(now))
  {
    time_last_ = ros::Time::now(); last_yaw_ = last_yaw_dot_ = 0.;
    status("clock_reset");
  }
  const std::string activation=schedule_.advance(now);
  if (!activation.empty()) status(activation);
  if (schedule_.require_permit && schedule_.active && start>=schedule_.active->start && start<=schedule_.active->end)
    for (int derivative=0;derivative<3;++derivative)
      if ((curves[derivative].evaluateDeBoorT(0.)-
           schedule_.active->payload.motion[derivative].evaluateDeBoorT(start-schedule_.active->start)).cwiseAbs().maxCoeff()>1e-4)
      { status("handover_c2_discontinuity");return; }
  ScheduledCurves entry;
  entry.motion = std::move(curves);
  if ((use_view_yaw_ || forward_multi_) && !msg->yaw_pts.empty()) {
    if (msg->yaw_pts.size() != 1 || !std::isfinite(msg->yaw_pts.front()) ||
        std::abs(msg->yaw_pts.front()) > M_PI)
    { status("invalid_view_yaw"); return; }
    entry.view_yaw = msg->yaw_pts.front();
  }
  status(schedule_.submit({msg->traj_id, start, start+pos_traj.getTimeSum(), std::move(entry)}, now));
}

std::pair<double, double> calculate_yaw(double t_cur, Eigen::Vector3d &pos, ros::Time &time_now, ros::Time &time_last)
{
  constexpr double PI = 3.1415926;
  constexpr double YAW_DOT_MAX_PER_SEC = PI;
  // constexpr double YAW_DOT_DOT_MAX_PER_SEC = PI;
  std::pair<double, double> yaw_yawdot(0, 0);
  double yaw = 0;
  double yawdot = 0;
  auto &traj_ = schedule_.active->payload.motion;
  const double traj_duration_ = schedule_.active->end-schedule_.active->start;

  Eigen::Vector3d dir = t_cur + time_forward_ <= traj_duration_ ? traj_[0].evaluateDeBoorT(t_cur + time_forward_) - pos : traj_[0].evaluateDeBoorT(traj_duration_) - pos;
  double yaw_temp = dir.norm() > 0.1 ? atan2(dir(1), dir(0)) : last_yaw_;
  // Bind camera pointing to the activated slot, never a pending trajectory.
  const double view_yaw = schedule_.active->payload.view_yaw;
  if (use_view_yaw_ && std::isfinite(view_yaw)) yaw_temp = view_yaw;
  else if (forward_multi_) {
    // In forward mode the scheduled bearing points at the mission goal.
    // A braking reversal must not turn the camera through pi.
    const double goal = std::isfinite(view_yaw) ? view_yaw : last_yaw_;
    if (dir.head<2>().norm() <= 0.1 ||
        dir.x() * std::cos(goal) + dir.y() * std::sin(goal) < 0.)
      yaw_temp = last_yaw_;
  }
  double max_yaw_change = YAW_DOT_MAX_PER_SEC * (time_now - time_last).toSec();
  if (yaw_temp - last_yaw_ > PI)
  {
    if (yaw_temp - last_yaw_ - 2 * PI < -max_yaw_change)
    {
      yaw = last_yaw_ - max_yaw_change;
      if (yaw < -PI)
        yaw += 2 * PI;

      yawdot = -YAW_DOT_MAX_PER_SEC;
    }
    else
    {
      yaw = yaw_temp;
      if (yaw - last_yaw_ > PI)
        yawdot = -YAW_DOT_MAX_PER_SEC;
      else
        yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).toSec();
    }
  }
  else if (yaw_temp - last_yaw_ < -PI)
  {
    if (yaw_temp - last_yaw_ + 2 * PI > max_yaw_change)
    {
      yaw = last_yaw_ + max_yaw_change;
      if (yaw > PI)
        yaw -= 2 * PI;

      yawdot = YAW_DOT_MAX_PER_SEC;
    }
    else
    {
      yaw = yaw_temp;
      if (yaw - last_yaw_ < -PI)
        yawdot = YAW_DOT_MAX_PER_SEC;
      else
        yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).toSec();
    }
  }
  else
  {
    if (yaw_temp - last_yaw_ < -max_yaw_change)
    {
      yaw = last_yaw_ - max_yaw_change;
      if (yaw < -PI)
        yaw += 2 * PI;

      yawdot = -YAW_DOT_MAX_PER_SEC;
    }
    else if (yaw_temp - last_yaw_ > max_yaw_change)
    {
      yaw = last_yaw_ + max_yaw_change;
      if (yaw > PI)
        yaw -= 2 * PI;

      yawdot = YAW_DOT_MAX_PER_SEC;
    }
    else
    {
      yaw = yaw_temp;
      if (yaw - last_yaw_ > PI)
        yawdot = -YAW_DOT_MAX_PER_SEC;
      else if (yaw - last_yaw_ < -PI)
        yawdot = YAW_DOT_MAX_PER_SEC;
      else
        yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).toSec();
    }
  }

  if (fabs(yaw - last_yaw_) <= max_yaw_change)
    yaw = 0.5 * last_yaw_ + 0.5 * yaw; // nieve LPF
  yawdot = 0.5 * last_yaw_dot_ + 0.5 * yawdot;
  last_yaw_ = yaw;
  last_yaw_dot_ = yawdot;

  yaw_yawdot.first = yaw;
  yaw_yawdot.second = yawdot;

  return yaw_yawdot;
}

void cmdCallback(const ros::TimerEvent &e)
{
  /* no publishing before receive traj_ */
  ros::Time time_now = ros::Time::now();
  const std::string event = refreshSchedule(time_now);
  if (!schedule_.active)
  {
    time_last_ = time_now;
    if (event == "clock_reset") last_yaw_ = last_yaw_dot_ = 0.;
    return;
  }
  auto &traj_ = schedule_.active->payload.motion;
  const double traj_duration_ = schedule_.active->end-schedule_.active->start;
  const double t_cur = time_now.toSec()-schedule_.active->start;
  // Paused clocks and the first tick must not divide by zero in yaw calculation.
  if (time_last_.isZero() || time_now <= time_last_)
    time_last_ = time_now-ros::Duration(std::min(.01, time_now.toSec()));

  Eigen::Vector3d pos(Eigen::Vector3d::Zero()), vel(Eigen::Vector3d::Zero()), acc(Eigen::Vector3d::Zero()), pos_f;
  std::pair<double, double> yaw_yawdot(0, 0);

  if (t_cur < traj_duration_ && t_cur >= 0.0)
  {
    pos = traj_[0].evaluateDeBoorT(t_cur);
    vel = traj_[1].evaluateDeBoorT(t_cur);
    acc = traj_[2].evaluateDeBoorT(t_cur);

    /*** calculate yaw ***/
    yaw_yawdot = calculate_yaw(t_cur, pos, time_now, time_last_);
    /*** calculate yaw ***/

    double tf = min(traj_duration_, t_cur + 2.0);
    pos_f = traj_[0].evaluateDeBoorT(tf);
  }
  else if (t_cur >= traj_duration_)
  {
    /* hover when finish traj_ */
    pos = traj_[0].evaluateDeBoorT(traj_duration_);
    vel.setZero();
    acc.setZero();

    yaw_yawdot.first = last_yaw_;
    yaw_yawdot.second = 0;

    pos_f = pos;
  }
  else
  {
    status("invalid_active_time");
    return;
  }
  time_last_ = time_now;

  if (!pos.allFinite() || !vel.allFinite() || !acc.allFinite() ||
      (schedule_.strict && (vel.cwiseAbs().maxCoeff()>max_axis_speed_+1e-5 ||
                           acc.cwiseAbs().maxCoeff()>max_axis_acceleration_+1e-5 || std::abs(acc.z())>max_z_acceleration_+1e-5)))
  { schedule_.cancelBefore(schedule_.active->id+1);status("command_axis_limit");return; }

  cmd.header.stamp = time_now;
  cmd.header.frame_id = command_frame_;
  cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
  cmd.trajectory_id = static_cast<uint32_t>(schedule_.active->id);

  cmd.position.x = pos(0);
  cmd.position.y = pos(1);
  cmd.position.z = pos(2);

  cmd.velocity.x = vel(0);
  cmd.velocity.y = vel(1);
  cmd.velocity.z = vel(2);

  cmd.acceleration.x = acc(0);
  cmd.acceleration.y = acc(1);
  cmd.acceleration.z = acc(2);

  cmd.yaw = yaw_yawdot.first;
  cmd.yaw_dot = yaw_yawdot.second;

  last_yaw_ = cmd.yaw;

  pos_cmd_pub.publish(cmd);
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "traj_server");
  ros::NodeHandle node;
  ros::NodeHandle nh("~");

  nh.param("forward_multi", forward_multi_, false);
  nh.param("use_view_yaw", use_view_yaw_, false);
  nh.param("strict_candidate_mode", schedule_.strict, false);
  nh.param("max_axis_speed",max_axis_speed_,1.);
  nh.param("max_axis_acceleration",max_axis_acceleration_,1.);
  nh.param("require_execution_permit", schedule_.require_permit, false);
  nh.param("max_activation_lateness", schedule_.max_activation_lateness, .05);
  nh.param("max_z_acceleration",max_z_acceleration_,max_axis_acceleration_);
  nh.param("max_axis_jerk",max_axis_jerk_,0.);
  nh.param("max_start_lead", schedule_.max_start_lead, 1.0);
  nh.param("slot_period", schedule_.slot_period, .1);
  nh.param<std::string>("command_frame", command_frame_, "map");
  if (command_frame_.empty() || !std::isfinite(schedule_.max_activation_lateness) ||
      schedule_.max_activation_lateness < 0 || !std::isfinite(schedule_.max_start_lead) ||
      schedule_.max_start_lead <= 0 || !std::isfinite(schedule_.slot_period) ||
      schedule_.slot_period <= 0 || schedule_.slot_period > 1.0)
  { ROS_FATAL("Invalid trajectory timing/frame configuration"); return 1; }
  server_session_=std::to_string(ros::WallTime::now().toNSec());
  status_pub = nh.advertise<std_msgs::String>("status", 20, true);
  ros::Subscriber cancel_sub = nh.subscribe("cancel_before_id", 10, cancelCallback);
  ros::Subscriber cancel_candidate_sub = nh.subscribe("cancel_candidate_id", 32, cancelCandidateCallback);
  ros::Subscriber permit_sub = nh.subscribe("execution_permit", 10, permitCallback);

  ros::Subscriber bspline_sub = node.subscribe("planning/bspline", 10, bsplineCallback);

  pos_cmd_pub = node.advertise<quadrotor_msgs::PositionCommand>("/position_cmd", 50);

  ros::WallTimer state_timer=node.createWallTimer(ros::WallDuration(.005),stateCallback);
  ros::Timer cmd_timer = node.createTimer(ros::Duration(0.01), cmdCallback);

  /* control parameter */
  cmd.kx[0] = pos_gain[0];
  cmd.kx[1] = pos_gain[1];
  cmd.kx[2] = pos_gain[2];

  cmd.kv[0] = vel_gain[0];
  cmd.kv[1] = vel_gain[1];
  cmd.kv[2] = vel_gain[2];

  nh.param("traj_server/time_forward", time_forward_, -1.0);
  last_yaw_ = 0.0;
  last_yaw_dot_ = 0.0;

  ros::Duration(1.0).sleep();

  status("ready");
  ROS_WARN("[Traj server]: ready (strict candidate mode: %s).", schedule_.strict ? "true" : "false");

  ros::spin();

  return 0;
}
