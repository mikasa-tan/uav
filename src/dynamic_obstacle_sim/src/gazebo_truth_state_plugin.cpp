#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <ros/ros.h>
#include <dynamic_obstacle_sim/GazeboTruthState.h>
#include <functional>
#include <memory>
#include <stdexcept>

namespace gazebo {
class EgoTruthStatePlugin : public ModelPlugin {
 public:
  ~EgoTruthStatePlugin() override { connection_.reset(); }
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    if (!ros::isInitialized()) {
      gzerr << "EgoTruthStatePlugin requires gazebo_ros_api_plugin\n";
      return;
    }
    world_ = model->GetWorld();
    body_name_ = model->GetScopedName() + "::" + sdf->Get<std::string>("body_link");
    camera_name_ = model->GetScopedName() + "::" + sdf->Get<std::string>("camera_link");
    nh_.reset(new ros::NodeHandle());
    pub_ = nh_->advertise<dynamic_obstacle_sim::GazeboTruthState>("/ego_truth/state", 10);
    Reset();
    connection_ = event::Events::ConnectWorldUpdateEnd(std::bind(&EgoTruthStatePlugin::Update, this));
  }

  void Reset() override {
    last_ = common::Time::Zero;
    session_ = std::to_string(ros::WallTime::now().toNSec()) + ":" + std::to_string(++epoch_);
  }

 private:
  static void Pose(const ignition::math::Pose3d &p, geometry_msgs::Pose &out) {
    out.position.x = p.Pos().X(); out.position.y = p.Pos().Y(); out.position.z = p.Pos().Z();
    out.orientation.x = p.Rot().X(); out.orientation.y = p.Rot().Y();
    out.orientation.z = p.Rot().Z(); out.orientation.w = p.Rot().W();
  }
  bool Links() {
    body_ = boost::dynamic_pointer_cast<physics::Link>(world_->EntityByName(body_name_));
    camera_ = boost::dynamic_pointer_cast<physics::Link>(world_->EntityByName(camera_name_));
    if (!body_ || !camera_) {
      ROS_ERROR_THROTTLE(2, "Truth links missing: %s / %s", body_name_.c_str(), camera_name_.c_str());
      return false;
    }
    int count = 0;
    auto link_sdf = camera_->GetSDF();
    if (link_sdf->HasElement("sensor")) {
      for (auto s = link_sdf->GetElement("sensor"); s; s = s->GetNextElement("sensor")) {
        if (s->Get<std::string>("type") != "depth") continue;
        ++count;
        sensor_pose_ = s->HasElement("pose") ? s->Get<ignition::math::Pose3d>("pose")
                                             : ignition::math::Pose3d::Zero;
      }
    }
    if (count != 1) {
      ROS_ERROR_THROTTLE(2, "Truth camera link must contain exactly one depth sensor");
      return false;
    }
    ROS_INFO("Truth poses: %s / %s (sim_world = Gazebo world)", body_name_.c_str(), camera_name_.c_str());
    return true;
  }
  void Update() {
    if (!ros::ok()) return;
    if (!resolved_) { resolved_ = Links(); if (!resolved_) return; }
    const auto now = world_->SimTime();
    if (now < last_) Reset();
    if (now <= common::Time::Zero || (now-last_).Double() < .009999) return;
    last_ = now;
    dynamic_obstacle_sim::GazeboTruthState msg;
    msg.header.stamp = ros::Time(now.sec, now.nsec);
    msg.header.frame_id = "sim_world";
    msg.session_id = session_; msg.body_link = body_name_; msg.camera_link = camera_name_;
    // UpdateEnd pairs the post-physics poses with this simulation timestamp.
    Pose(body_->WorldPose(), msg.body_pose);
    Pose(camera_->WorldPose() * sensor_pose_, msg.camera_pose);
    auto v = body_->WorldLinearVel(); auto w = body_->WorldAngularVel();
    msg.body_twist.linear.x = v.X(); msg.body_twist.linear.y = v.Y(); msg.body_twist.linear.z = v.Z();
    msg.body_twist.angular.x = w.X(); msg.body_twist.angular.y = w.Y(); msg.body_twist.angular.z = w.Z();
    pub_.publish(msg);
  }
  physics::WorldPtr world_;
  physics::LinkPtr body_, camera_;
  ignition::math::Pose3d sensor_pose_;
  event::ConnectionPtr connection_;
  std::unique_ptr<ros::NodeHandle> nh_;
  ros::Publisher pub_;
  common::Time last_;
  std::string body_name_, camera_name_, session_;
  unsigned epoch_ = 0;
  bool resolved_ = false;
};
GZ_REGISTER_MODEL_PLUGIN(EgoTruthStatePlugin)
}  // namespace gazebo
