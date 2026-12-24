#include <onboard_detector/depth_clusters.h>
#include <onboard_detector/DepthDetections.h>
#include <ros/ros.h>
#include <cv_bridge/cv_bridge.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <boost/bind/bind.hpp>
#include <chrono>
#include <memory>

class DepthNode {
  using Policy=message_filters::sync_policies::ApproximateTime<sensor_msgs::Image,geometry_msgs::PoseStamped>;
  ros::NodeHandle nh_,pnh_{"~"}; ros::Publisher pub_; ros::Timer timer_;
  message_filters::Subscriber<sensor_msgs::Image> depth_;
  message_filters::Subscriber<geometry_msgs::PoseStamped> pose_;
  std::unique_ptr<message_filters::Synchronizer<Policy>> sync_;
  sensor_msgs::ImageConstPtr pending_;geometry_msgs::PoseStampedConstPtr pendingPose_;
  std::array<double,4> k_;double scale_,sensor_max_,max_object_height_;std::string frame_;ros::Time last_;
public:
  DepthNode(){
    std::string depth,pose;
    pnh_.param<std::string>("depth_topic",depth,"/ego_truth/depth");
    pnh_.param<std::string>("camera_pose_topic",pose,"/ego_truth/camera_pose");
    pnh_.param<std::string>("planning_frame",frame_,"sim_world");
    int i=0;for(const auto& key:{"fx","fy","cx","cy"})
      if(!pnh_.getParam(std::string("grid_map/")+key,k_[i++]))throw std::runtime_error("missing_camera_calibration");
    pnh_.param("grid_map/k_depth_scaling_factor",scale_,1000.);
    if(!(scale_>0)||!std::isfinite(scale_))throw std::runtime_error("invalid_depth_scale");
    pnh_.param("sensor_depth_max",sensor_max_,5.);
    pnh_.param("max_object_height",max_object_height_,2.5);
    pub_=nh_.advertise<onboard_detector::DepthDetections>("/ego_shadow/depth_detections",1);
    depth_.subscribe(nh_,depth,1);pose_.subscribe(nh_,pose,5);
    sync_.reset(new message_filters::Synchronizer<Policy>(Policy(5),depth_,pose_));
    sync_->setMaxIntervalDuration(ros::Duration(.03));
    sync_->registerCallback(boost::bind(&DepthNode::enqueue,this,boost::placeholders::_1,boost::placeholders::_2));
    timer_=nh_.createTimer(ros::Duration(.01),&DepthNode::process,this);
  }
  std::chrono::steady_clock::time_point pending_received_;
  void enqueue(const sensor_msgs::ImageConstPtr& depth,const geometry_msgs::PoseStampedConstPtr& pose){
    pending_=depth;pendingPose_=pose;pending_received_=std::chrono::steady_clock::now();
  }
  void process(const ros::TimerEvent&){
    if(!pending_)return;
    // A small /clock delivery skew is waited out, never rewritten as a fresh stamp.
    double age=(ros::Time::now()-pending_->header.stamp).toSec();
    if(age<0&&age>=-.02 && std::chrono::duration<double>(std::chrono::steady_clock::now()-pending_received_).count()<.2)return;
    auto image=pending_;auto pose=pendingPose_;pending_.reset();
    onboard_detector::DepthDetections out;out.header=image->header;out.header.frame_id=frame_;
    out.sensor_depth_max=sensor_max_;out.depth=*image;out.camera_pose=*pose;
    auto start=std::chrono::steady_clock::now();
    try{
      if(image->header.stamp<=last_)throw std::runtime_error("duplicate_or_reversed_depth_stamp");
      if(age<0||age>.2)throw std::runtime_error("depth_stale_or_future");
      if(pose->header.frame_id!=frame_||std::abs((image->header.stamp-pose->header.stamp).toSec())>.03)
        throw std::runtime_error("optical_pose_contract");
      if(image->width!=640||image->height!=480)throw std::runtime_error("requires_640x480");
      auto cv=cv_bridge::toCvShare(image);cv::Mat metres;
      if(image->encoding=="16UC1")cv->image.convertTo(metres,CV_32FC1,1./scale_);
      else if(image->encoding=="32FC1")metres=cv->image;
      else throw std::runtime_error("invalid_depth_encoding");
      std::vector<float> depth;depth.reserve(640*480);
      for(int y=0;y<metres.rows;++y)depth.insert(depth.end(),metres.ptr<float>(y),metres.ptr<float>(y)+metres.cols);
      auto q=pose->pose.orientation;double norm=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
      if(!std::isfinite(norm)||norm<1e-6)throw std::runtime_error("invalid_optical_rotation");
      double x=q.x/norm,y=q.y/norm,z=q.z/norm,w=q.w/norm;
      out.camera_pose.pose.orientation.x=x;out.camera_pose.pose.orientation.y=y;
      out.camera_pose.pose.orientation.z=z;out.camera_pose.pose.orientation.w=w;
      std::array<double,9> r={{1-2*y*y-2*z*z,2*x*y-2*z*w,2*x*z+2*y*w,
        2*x*y+2*z*w,1-2*x*x-2*z*z,2*y*z-2*x*w,2*x*z-2*y*w,2*y*z+2*x*w,1-2*x*x-2*y*y}};
      auto p=pose->pose.position;
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))throw std::runtime_error("invalid_optical_translation");
      auto result=onboardDetector::detectDepth(depth,640,480,k_,r,{{p.x,p.y,p.z}},sensor_max_,max_object_height_);
      cv::Mat labels(480,640,CV_32SC1,result.labels.data());
      out.labels=*cv_bridge::CvImage(image->header,"32SC1",labels).toImageMsg();
      for(size_t i=0;i<result.objects.size();++i){
        const auto& b=result.objects[i];onboard_detector::DepthDetection d;d.cluster_id=i+1;
        d.position.x=b.center[0];d.position.y=b.center[1];d.position.z=b.center[2];
        d.size.x=b.size[0];d.size.y=b.size[1];d.size.z=b.size[2];
        d.point_count=b.pixels.size();d.u_depth_support=b.support;out.detections.push_back(d);
      }
      out.valid=true;out.status="ready";last_=image->header.stamp;
    }catch(const std::exception& e){out.valid=false;out.status=e.what();ROS_WARN_THROTTLE(2,"Depth detection: %s",e.what());}
    out.processing_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();pub_.publish(out);
  }
};
int main(int argc,char** argv){ros::init(argc,argv,"depth_detector");try{DepthNode node;ros::spin();}catch(const std::exception& e){ROS_FATAL("%s",e.what());return 1;}return 0;}
