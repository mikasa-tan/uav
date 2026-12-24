#include <chrono>
#include <std_msgs/String.h>
#include "plan_env/grid_map.h"
#include "plan_env/voxel_snapshot_policy.h"
#include "plan_env/occupancy_inflation.h"
#include <plan_env/VoxelMap.h>
#include <plan_env/CollisionMap.h>
#include <plan_env/DepthScene.h>
#include <boost/make_shared.hpp>
#include <stdexcept>

// #define current_img_ md_.depth_image_[image_cnt_ & 1]
// #define last_img_ md_.depth_image_[!(image_cnt_ & 1)]

void GridMap::initMap(ros::NodeHandle &nh)
{
  node_ = nh;

  /* get parameter */
  double x_size, y_size, z_size;
  node_.param("grid_map/resolution", mp_.resolution_, -1.0);
  node_.param("grid_map/map_size_x", x_size, -1.0);
  node_.param("grid_map/map_size_y", y_size, -1.0);
  node_.param("grid_map/map_size_z", z_size, -1.0);
  node_.param("grid_map/local_update_range_x", mp_.local_update_range_(0), -1.0);
  node_.param("grid_map/local_update_range_y", mp_.local_update_range_(1), -1.0);
  node_.param("grid_map/local_update_range_z", mp_.local_update_range_(2), -1.0);
  node_.param("grid_map/obstacles_inflation", mp_.obstacles_inflation_, -1.0);

  node_.param("grid_map/fx", mp_.fx_, -1.0);
  node_.param("grid_map/fy", mp_.fy_, -1.0);
  node_.param("grid_map/cx", mp_.cx_, -1.0);
  node_.param("grid_map/cy", mp_.cy_, -1.0);

  node_.param("grid_map/use_depth_filter", mp_.use_depth_filter_, true);
  node_.param("grid_map/depth_filter_tolerance", mp_.depth_filter_tolerance_, -1.0);
  node_.param("grid_map/depth_filter_maxdist", mp_.depth_filter_maxdist_, -1.0);
  node_.param("grid_map/depth_filter_mindist", mp_.depth_filter_mindist_, -1.0);
  node_.param("grid_map/depth_filter_margin", mp_.depth_filter_margin_, -1);
  node_.param("grid_map/k_depth_scaling_factor", mp_.k_depth_scaling_factor_, -1.0);
  node_.param("grid_map/skip_pixel", mp_.skip_pixel_, -1);

  node_.param("grid_map/p_hit", mp_.p_hit_, 0.70);
  node_.param("grid_map/p_miss", mp_.p_miss_, 0.35);
  node_.param("grid_map/p_min", mp_.p_min_, 0.12);
  node_.param("grid_map/p_max", mp_.p_max_, 0.97);
  node_.param("grid_map/p_occ", mp_.p_occ_, 0.80);
  node_.param("grid_map/min_ray_length", mp_.min_ray_length_, -0.1);
  node_.param("grid_map/max_ray_length", mp_.max_ray_length_, -0.1);

  node_.param("grid_map/visualization_truncate_height", mp_.visualization_truncate_height_, 999.0);

  node_.param("grid_map/show_occ_time", mp_.show_occ_time_, false);
  node_.param("grid_map/pose_type", mp_.pose_type_, 1);

  node_.param("grid_map/frame_id", mp_.frame_id_, string("world"));
  node_.param("grid_map/local_map_margin", mp_.local_map_margin_, 1);
  node_.param("grid_map/ground_height", mp_.ground_height_, 1.0);
  node_.param("grid_map/export_voxels", snapshot_enabled_, false);
  if (snapshot_enabled_ && (!mp_.use_depth_filter_ || mp_.skip_pixel_ <= 0 ||
      mp_.depth_filter_margin_ < 0 || mp_.depth_filter_margin_ >= 240 || mp_.pose_type_ != POSE_STAMPED ||
      !std::isfinite(mp_.fx_) || !std::isfinite(mp_.fy_) || mp_.fx_ <= 0 || mp_.fy_ <= 0 ||
      !std::isfinite(mp_.cx_) || !std::isfinite(mp_.cy_) ||
      !std::isfinite(mp_.depth_filter_mindist_) || !std::isfinite(mp_.depth_filter_maxdist_) ||
      mp_.depth_filter_mindist_ <= 0 || mp_.depth_filter_maxdist_ <= mp_.depth_filter_mindist_ ||
      !std::isfinite(mp_.resolution_) || mp_.resolution_ <= 0 ||
      !std::isfinite(mp_.k_depth_scaling_factor_) || mp_.k_depth_scaling_factor_ <= 0))
    throw std::runtime_error("Voxel snapshot requires filtered depth and valid resolution/scaling");

  mp_.resolution_inv_ = 1 / mp_.resolution_;
  mp_.map_origin_ = Eigen::Vector3d(-x_size / 2.0, -y_size / 2.0, mp_.ground_height_);
  mp_.map_size_ = Eigen::Vector3d(x_size, y_size, z_size);

  mp_.prob_hit_log_ = logit(mp_.p_hit_);
  mp_.prob_miss_log_ = logit(mp_.p_miss_);
  mp_.clamp_min_log_ = logit(mp_.p_min_);
  mp_.clamp_max_log_ = logit(mp_.p_max_);
  mp_.min_occupancy_log_ = logit(mp_.p_occ_);
  mp_.unknown_flag_ = 0.01;

  cout << "hit: " << mp_.prob_hit_log_ << endl;
  cout << "miss: " << mp_.prob_miss_log_ << endl;
  cout << "min log: " << mp_.clamp_min_log_ << endl;
  cout << "max: " << mp_.clamp_max_log_ << endl;
  cout << "thresh log: " << mp_.min_occupancy_log_ << endl;

  for (int i = 0; i < 3; ++i)
    mp_.map_voxel_num_(i) = ceil(mp_.map_size_(i) / mp_.resolution_);

  mp_.map_min_boundary_ = mp_.map_origin_;
  mp_.map_max_boundary_ = mp_.map_origin_ + mp_.map_size_;

  // initialize data buffers

  int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);

  md_.occupancy_buffer_ = vector<double>(buffer_size, mp_.clamp_min_log_ - mp_.unknown_flag_);
  md_.occupancy_buffer_inflate_ = vector<char>(buffer_size, 0);
  if (snapshot_enabled_) snapshot_hit_.assign(buffer_size, 0);

  md_.count_hit_and_miss_ = vector<short>(buffer_size, 0);
  md_.count_hit_ = vector<short>(buffer_size, 0);
  md_.flag_rayend_ = vector<char>(buffer_size, -1);
  md_.flag_traverse_ = vector<char>(buffer_size, -1);

  md_.raycast_num_ = 0;

  md_.proj_points_.resize(((640 + mp_.skip_pixel_ - 1) / mp_.skip_pixel_) *
                          ((480 + mp_.skip_pixel_ - 1) / mp_.skip_pixel_));
  md_.proj_points_cnt = 0;
  md_.cam2body_ << 0.0, 0.0, 1.0, 0.0,
      -1.0, 0.0, 0.0, 0.0,
      0.0, -1.0, 0.0, -0.02,
      0.0, 0.0, 0.0, 1.0;

  node_.param("grid_map/visual_input", visual_input_, false);
  node_.param("grid_map/clear_free_rays", clear_free_rays_, false);
  if (visual_input_ && (!snapshot_enabled_ || mp_.skip_pixel_!=2 || mp_.depth_filter_margin_!=1))
    throw std::runtime_error("Visual separation requires voxel export, skip_pixel=2, depth_filter_margin=1");
  node_.param("grid_map/external_collision", external_collision_, false);
  if (external_collision_) {
    // This subscriber and EGO planning share one spin thread; no mutable grid is shared with fusion.
    md_.occ_need_update_=false; md_.local_updated_=false; md_.has_first_depth_=false;
    md_.has_odom_=false; md_.has_cloud_=false; md_.image_cnt_=0;
    collision_sub_=node_.subscribe("/grid_map/collision_snapshot",1,&GridMap::collisionCallback,this);
    indep_odom_sub_=node_.subscribe<nav_msgs::Odometry>("/grid_map/odom",10,&GridMap::odomCallback,this);
    return;
  }
  /* init callback */
  if (visual_input_) {
    scene_sub_ = node_.subscribe("/grid_map/depth_scene", 1, &GridMap::depthSceneCallback, this);
  } else {

  depth_sub_.reset(new message_filters::Subscriber<sensor_msgs::Image>(node_, "/grid_map/depth", 50));

  if (mp_.pose_type_ == POSE_STAMPED)
  {
    pose_sub_.reset(
        new message_filters::Subscriber<geometry_msgs::PoseStamped>(node_, "/grid_map/pose", 25));

    sync_image_pose_.reset(new message_filters::Synchronizer<SyncPolicyImagePose>(
        SyncPolicyImagePose(100), *depth_sub_, *pose_sub_));
    sync_image_pose_->registerCallback(boost::bind(&GridMap::depthPoseCallback, this, _1, _2));
  }
  else if (mp_.pose_type_ == ODOMETRY)
  {
    odom_sub_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(node_, "/grid_map/odom", 100));

    sync_image_odom_.reset(new message_filters::Synchronizer<SyncPolicyImageOdom>(
        SyncPolicyImageOdom(100), *depth_sub_, *odom_sub_));
    sync_image_odom_->registerCallback(boost::bind(&GridMap::depthOdomCallback, this, _1, _2));
  }

  }
  // use odometry and point cloud
  indep_cloud_sub_ =
      node_.subscribe<sensor_msgs::PointCloud2>("/grid_map/cloud", 10, &GridMap::cloudCallback, this);
  indep_odom_sub_ =
      node_.subscribe<nav_msgs::Odometry>("/grid_map/odom", 10, &GridMap::odomCallback, this);

  occ_timer_ = node_.createTimer(ros::Duration(0.05), &GridMap::updateOccupancyCallback, this);
  vis_timer_ = node_.createTimer(ros::Duration(0.05), &GridMap::visCallback, this);

  map_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/grid_map/occupancy", 10);
  static_map_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/grid_map/static_occupancy", 1);
  pending_map_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/grid_map/pending_occupancy", 1);
  map_inf_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/grid_map/occupancy_inflate", 10);

  unknown_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/grid_map/unknown", 10);

  md_.occ_need_update_ = false;
  md_.local_updated_ = false;
  md_.has_first_depth_ = false;
  md_.has_odom_ = false;
  md_.has_cloud_ = false;
  md_.image_cnt_ = 0;

  md_.fuse_time_ = 0.0;
  md_.update_num_ = 0;
  md_.max_fuse_time_ = 0.0;
  if (snapshot_enabled_) {
    snapshot_id_ = ros::this_node::getName() + ":" + std::to_string(ros::WallTime::now().toNSec());
    map_timing_pub_=node_.advertise<std_msgs::String>("/grid_map/processing_timing",10);
    collision_pub_=node_.advertise<plan_env::CollisionMap>("/grid_map/collision_snapshot",1,true);
    collision_status_pub_=node_.advertise<plan_env::CollisionMap>("/grid_map/collision_status",1);
    snapshot_pub_ = node_.advertise<plan_env::VoxelMap>("/grid_map/voxel_snapshot", 1);
    double snapshot_period;
    node_.param("grid_map/snapshot_period", snapshot_period, 0.5);
    if (!std::isfinite(snapshot_period) || snapshot_period < 0.05 || snapshot_period > 0.5)
      throw std::runtime_error("Voxel snapshot_period must be in [0.05, 0.5] seconds");
    snapshot_timer_ = node_.createTimer(ros::Duration(snapshot_period), &GridMap::snapshotCallback, this);
  }

  // rand_noise_ = uniform_real_distribution<double>(-0.2, 0.2);
  // rand_noise2_ = normal_distribution<double>(0, 0.2);
  // random_device rd;
  // eng_ = default_random_engine(rd());
}

void GridMap::resetBuffer()
{
  Eigen::Vector3d min_pos = mp_.map_min_boundary_;
  Eigen::Vector3d max_pos = mp_.map_max_boundary_;

  resetBuffer(min_pos, max_pos);

  md_.local_bound_min_ = Eigen::Vector3i::Zero();
  md_.local_bound_max_ = mp_.map_voxel_num_ - Eigen::Vector3i::Ones();
}

void GridMap::resetBuffer(Eigen::Vector3d min_pos, Eigen::Vector3d max_pos)
{

  Eigen::Vector3i min_id, max_id;
  posToIndex(min_pos, min_id);
  posToIndex(max_pos, max_id);

  boundIndex(min_id);
  boundIndex(max_id);

  /* reset occ and dist buffer */
  for (int x = min_id(0); x <= max_id(0); ++x)
    for (int y = min_id(1); y <= max_id(1); ++y)
      for (int z = min_id(2); z <= max_id(2); ++z)
      {
        resetVoxel(toAddress(x, y, z));
      }
}

int GridMap::setCacheOccupancy(Eigen::Vector3d pos, int occ)
{
  if (occ != 1 && occ != 0)
    return INVALID_IDX;

  Eigen::Vector3i id;
  posToIndex(pos, id);
  if (!isInMap(id)) return INVALID_IDX;
  int idx_ctns = toAddress(id);

  md_.count_hit_and_miss_[idx_ctns] += 1;

  if (md_.count_hit_and_miss_[idx_ctns] == 1)
  {
    md_.cache_voxel_.push(id);
  }

  if (occ == 1)
    md_.count_hit_[idx_ctns] += 1;

  return idx_ctns;
}

void GridMap::projectDepthImage()
{
  // md_.proj_points_.clear();
  md_.proj_points_cnt = 0;
  projected_owners_.clear();

  uint16_t *row_ptr;
  // int cols = current_img_.cols, rows = current_img_.rows;
  int cols = md_.depth_image_.cols;
  int rows = md_.depth_image_.rows;

  double depth;

  Eigen::Matrix3d camera_r = md_.camera_q_.toRotationMatrix();

  // cout << "rotate: " << md_.camera_q_.toRotationMatrix() << endl;
  // std::cout << "pos in proj: " << md_.camera_pos_ << std::endl;

  if (!mp_.use_depth_filter_)
  {
    for (int v = 0; v < rows; v++)
    {
      row_ptr = md_.depth_image_.ptr<uint16_t>(v);

      for (int u = 0; u < cols; u++)
      {

        Eigen::Vector3d proj_pt;
        depth = (*row_ptr++) / mp_.k_depth_scaling_factor_;
        proj_pt(0) = (u - mp_.cx_) * depth / mp_.fx_;
        proj_pt(1) = (v - mp_.cy_) * depth / mp_.fy_;
        proj_pt(2) = depth;

        proj_pt = camera_r * proj_pt + md_.camera_pos_;

        if (u == 320 && v == 240)
          std::cout << "depth: " << depth << std::endl;
        md_.proj_points_[md_.proj_points_cnt++] = proj_pt;
      }
    }
  }
  /* use depth filter */
  else
  {

    if (!md_.has_first_depth_)
      md_.has_first_depth_ = true;
    else
    {
      Eigen::Vector3d pt_cur, pt_world, pt_reproj;

      Eigen::Matrix3d last_camera_r_inv;
      last_camera_r_inv = md_.last_camera_q_.inverse();
      const double inv_factor = 1.0 / mp_.k_depth_scaling_factor_;

      for (int v = mp_.depth_filter_margin_; v < rows - mp_.depth_filter_margin_; v += mp_.skip_pixel_)
      {
        row_ptr = md_.depth_image_.ptr<uint16_t>(v) + mp_.depth_filter_margin_;

        for (int u = mp_.depth_filter_margin_; u < cols - mp_.depth_filter_margin_;
             u += mp_.skip_pixel_)
        {

          const uint16_t raw_depth = *row_ptr;
          depth = raw_depth * inv_factor;
          row_ptr = row_ptr + mp_.skip_pixel_;
          int32_t owner = visual_input_ ? object_labels_.at<int32_t>(v,u) : 0;
          const bool open_free_ray = (clear_free_rays_ && raw_depth == 0
                                      && v >= 4 && v < rows - 4 && u >= 4 && u < cols - 4);
          if (open_free_ray)
          {
            depth = mp_.max_ray_length_ + 0.1;
            owner = -3;
          }
          else
          {
            if (visual_input_ && owner == -2) continue;
            // Invalid depth is not evidence of free space for the exported grid.
            if (snapshot_enabled_ && !plan_env_snapshot::validDepth(raw_depth, mp_.k_depth_scaling_factor_,
                                                                   mp_.depth_filter_mindist_, visual_input_?visual_sensor_max_-1e-6:mp_.depth_filter_maxdist_))
              continue;
            if (raw_depth == 0)
            {
              depth = mp_.max_ray_length_ + 0.1;
            }
            else if (depth < mp_.depth_filter_mindist_)
            {
              continue;
            }
            else if (!visual_input_ && depth > mp_.depth_filter_maxdist_)
            {
              depth = mp_.max_ray_length_ + 0.1;
            }
          }

          // project to world frame
          pt_cur(0) = (u - mp_.cx_) * depth / mp_.fx_;
          pt_cur(1) = (v - mp_.cy_) * depth / mp_.fy_;
          pt_cur(2) = depth;

          pt_world = camera_r * pt_cur + md_.camera_pos_;
          // if (!isInMap(pt_world)) {
          //   pt_world = closetPointInMap(pt_world, md_.camera_pos_);
          // }

          if (visual_input_) projected_owners_.push_back(owner);
          md_.proj_points_[md_.proj_points_cnt++] = pt_world;

          // check consistency with last image, disabled...
          if (false)
          {
            pt_reproj = last_camera_r_inv * (pt_world - md_.last_camera_pos_);
            double uu = pt_reproj.x() * mp_.fx_ / pt_reproj.z() + mp_.cx_;
            double vv = pt_reproj.y() * mp_.fy_ / pt_reproj.z() + mp_.cy_;

            if (uu >= 0 && uu < cols && vv >= 0 && vv < rows)
            {
              if (fabs(md_.last_depth_image_.at<uint16_t>((int)vv, (int)uu) * inv_factor -
                       pt_reproj.z()) < mp_.depth_filter_tolerance_)
              {
                md_.proj_points_[md_.proj_points_cnt++] = pt_world;
              }
            }
            else
            {
              md_.proj_points_[md_.proj_points_cnt++] = pt_world;
            }
          }
        }
      }
    }
  }

  /* maintain camera pose for consistency check */

  md_.last_camera_pos_ = md_.camera_pos_;
  md_.last_camera_q_ = md_.camera_q_;
  md_.last_depth_image_ = md_.depth_image_;
}

void GridMap::raycastProcess()
{
  // if (md_.proj_points_.size() == 0)
  if (md_.proj_points_cnt == 0)
    return;

  ros::Time t1, t2;

  // Avoid char wraparound colliding with old traversal stamps.
  std::fill(md_.flag_rayend_.begin(), md_.flag_rayend_.end(), -1);
  std::fill(md_.flag_traverse_.begin(), md_.flag_traverse_.end(), -1);
  md_.raycast_num_ = 0;
  const auto endpoints_started=std::chrono::steady_clock::now();
  std::unordered_set<int> protected_endpoints;
  if (visual_input_) {
    for (int i=0; i<md_.proj_points_cnt; ++i) {
      const auto& p = md_.proj_points_[i];
      if (projected_owners_[i]==-3 || !isInMap(p) || (p-md_.camera_pos_).norm()>mp_.max_ray_length_) continue;
      Eigen::Vector3i index; posToIndex(p,index);
      int address = toAddress(index);
      protected_endpoints.insert(address);
      int32_t id = projected_owners_[i];
      if (id) {
        for (int dx=-1;dx<=1;++dx) for(int dy=-1;dy<=1;++dy) for(int dz=-1;dz<=1;++dz) {
          Eigen::Vector3i guard=index+Eigen::Vector3i(dx,dy,dz);
          if (isInMap(guard)) protected_endpoints.insert(toAddress(guard));
        }
      }
      if (id > 0) {
        if(objects_.dynamic(static_cast<uint32_t>(id)))surfaces_.claimDynamic(address);
        objects_.hit(address,static_cast<uint32_t>(id));
      } else surfaces_.hit(address,snapshot_pending_.toSec(),id==0);
    }
  }

  endpoint_fusion_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-endpoints_started).count();
  int vox_idx;
  double length;

  // bounding box of updated region
  double min_x = mp_.map_max_boundary_(0);
  double min_y = mp_.map_max_boundary_(1);
  double min_z = mp_.map_max_boundary_(2);

  double max_x = mp_.map_min_boundary_(0);
  double max_y = mp_.map_min_boundary_(1);
  double max_z = mp_.map_min_boundary_(2);

  RayCaster raycaster;
  Eigen::Vector3d half = Eigen::Vector3d(0.5, 0.5, 0.5);
  Eigen::Vector3d ray_pt, pt_w;

  for (int i = 0; i < md_.proj_points_cnt; ++i)
  {
    pt_w = md_.proj_points_[i];

    // set flag for projected point

    if (!isInMap(pt_w))
    {
      pt_w = closetPointInMap(pt_w, md_.camera_pos_);

      length = (pt_w - md_.camera_pos_).norm();
      if (length > mp_.max_ray_length_)
      {
        pt_w = (pt_w - md_.camera_pos_) / length * mp_.max_ray_length_ + md_.camera_pos_;
      }
      vox_idx = setCacheOccupancy(pt_w, 0);
    }
    else
    {
      length = (pt_w - md_.camera_pos_).norm();

      if (length > mp_.max_ray_length_)
      {
        pt_w = (pt_w - md_.camera_pos_) / length * mp_.max_ray_length_ + md_.camera_pos_;
        vox_idx = setCacheOccupancy(pt_w, 0);
      }
      else
      {
        if (visual_input_) {
          Eigen::Vector3i index; posToIndex(pt_w,index);
          vox_idx = toAddress(index);
        } else vox_idx = setCacheOccupancy(pt_w, 1);
      }
    }

    max_x = max(max_x, pt_w(0));
    max_y = max(max_y, pt_w(1));
    max_z = max(max_z, pt_w(2));

    min_x = min(min_x, pt_w(0));
    min_y = min(min_y, pt_w(1));
    min_z = min(min_z, pt_w(2));

    // raycasting between camera center and point

    if (vox_idx != INVALID_IDX)
    {
      if (!visual_input_ && md_.flag_rayend_[vox_idx] == md_.raycast_num_)
      {
        continue;
      }
      else
      {
        md_.flag_rayend_[vox_idx] = md_.raycast_num_;
      }
    }

    raycaster.setInput(pt_w / mp_.resolution_, md_.camera_pos_ / mp_.resolution_);

    while (raycaster.step(ray_pt))
    {
      Eigen::Vector3d tmp = (ray_pt + half) * mp_.resolution_;
      length = (tmp - md_.camera_pos_).norm();

      Eigen::Vector3i traversed_index;
      posToIndex(tmp, traversed_index);
      if (!isInMap(traversed_index)) continue;
      const int traversed_address = toAddress(traversed_index);
      // Shared cells do not imply that the remaining ray paths are identical.
      if (md_.flag_traverse_[traversed_address] == md_.raycast_num_) continue;
      md_.flag_traverse_[traversed_address] = md_.raycast_num_;

      // if (length < mp_.min_ray_length_) break;

      if (visual_input_) {
        Eigen::Vector3i index; posToIndex(tmp,index);
        if (!isInMap(index)) continue;
        int address = toAddress(index);
        // Stop at the real surface; never free endpoints, even on a different ray.
        if (protected_endpoints.count(address)) continue;
        // Free rays can remove old object hits; independent background uses log odds.
        objects_.reset(address);
        surfaces_.miss(address,snapshot_pending_.toSec());
      }
      vox_idx = setCacheOccupancy(tmp, 0);

    }
  }

  min_x = min(min_x, md_.camera_pos_(0));
  min_y = min(min_y, md_.camera_pos_(1));
  min_z = min(min_z, md_.camera_pos_(2));

  max_x = max(max_x, md_.camera_pos_(0));
  max_y = max(max_y, md_.camera_pos_(1));
  max_z = max(max_z, md_.camera_pos_(2));
  max_z = max(max_z, mp_.ground_height_);

  posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
  posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);
  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);

  md_.local_updated_ = true;

  // update occupancy cached in queue
  Eigen::Vector3d local_range_min = md_.camera_pos_ - mp_.local_update_range_;
  Eigen::Vector3d local_range_max = md_.camera_pos_ + mp_.local_update_range_;

  Eigen::Vector3i min_id, max_id;
  posToIndex(local_range_min, min_id);
  posToIndex(local_range_max, max_id);
  boundIndex(min_id);
  boundIndex(max_id);

  // std::cout << "cache all: " << md_.cache_voxel_.size() << std::endl;

  while (!md_.cache_voxel_.empty())
  {

    Eigen::Vector3i idx = md_.cache_voxel_.front();
    int idx_ctns = toAddress(idx);
    md_.cache_voxel_.pop();

    double log_odds_update =
        md_.count_hit_[idx_ctns] >= md_.count_hit_and_miss_[idx_ctns] - md_.count_hit_[idx_ctns] ? mp_.prob_hit_log_ : mp_.prob_miss_log_;

    // A first hit can still have negative accumulated log odds; never export it as free.
    if (snapshot_enabled_) snapshot_hit_[idx_ctns] = md_.count_hit_[idx_ctns] > 0;

    md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;

    if (log_odds_update >= 0 && md_.occupancy_buffer_[idx_ctns] >= mp_.clamp_max_log_)
    {
      continue;
    }
    else if (log_odds_update <= 0 && md_.occupancy_buffer_[idx_ctns] <= mp_.clamp_min_log_)
    {
      md_.occupancy_buffer_[idx_ctns] = mp_.clamp_min_log_;
      continue;
    }

    bool in_local = idx(0) >= min_id(0) && idx(0) <= max_id(0) && idx(1) >= min_id(1) &&
                    idx(1) <= max_id(1) && idx(2) >= min_id(2) && idx(2) <= max_id(2);
    if (!in_local)
    {
      md_.occupancy_buffer_[idx_ctns] = mp_.clamp_min_log_;
    }

    md_.occupancy_buffer_[idx_ctns] =
        std::min(std::max(md_.occupancy_buffer_[idx_ctns] + log_odds_update, mp_.clamp_min_log_),
                 mp_.clamp_max_log_);
  }
}

Eigen::Vector3d GridMap::closetPointInMap(const Eigen::Vector3d &pt, const Eigen::Vector3d &camera_pt)
{
  Eigen::Vector3d diff = pt - camera_pt;
  Eigen::Vector3d max_tc = mp_.map_max_boundary_ - camera_pt;
  Eigen::Vector3d min_tc = mp_.map_min_boundary_ - camera_pt;

  double min_t = 1000000;

  for (int i = 0; i < 3; ++i)
  {
    if (fabs(diff[i]) > 0)
    {

      double t1 = max_tc[i] / diff[i];
      if (t1 > 0 && t1 < min_t)
        min_t = t1;

      double t2 = min_tc[i] / diff[i];
      if (t2 > 0 && t2 < min_t)
        min_t = t2;
    }
  }

  return camera_pt + (min_t - 1e-3) * diff;
}

void GridMap::clearAndInflateLocalMap()
{
  /*clear outside local*/
  const int vec_margin = 5;
  // Eigen::Vector3i min_vec_margin = min_vec - Eigen::Vector3i(vec_margin,
  // vec_margin, vec_margin); Eigen::Vector3i max_vec_margin = max_vec +
  // Eigen::Vector3i(vec_margin, vec_margin, vec_margin);

  Eigen::Vector3i min_cut = md_.local_bound_min_ -
                            Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
  Eigen::Vector3i max_cut = md_.local_bound_max_ +
                            Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
  boundIndex(min_cut);
  boundIndex(max_cut);

  Eigen::Vector3i min_cut_m = min_cut - Eigen::Vector3i(vec_margin, vec_margin, vec_margin);
  Eigen::Vector3i max_cut_m = max_cut + Eigen::Vector3i(vec_margin, vec_margin, vec_margin);
  boundIndex(min_cut_m);
  boundIndex(max_cut_m);

  // clear data outside the local range

  for (int x = min_cut_m(0); x <= max_cut_m(0); ++x)
    for (int y = min_cut_m(1); y <= max_cut_m(1); ++y)
    {

      for (int z = min_cut_m(2); z < min_cut(2); ++z)
      {
        int idx = toAddress(x, y, z);
        resetVoxel(idx);
      }

      for (int z = max_cut(2) + 1; z <= max_cut_m(2); ++z)
      {
        int idx = toAddress(x, y, z);
        resetVoxel(idx);
      }
    }

  for (int z = min_cut_m(2); z <= max_cut_m(2); ++z)
    for (int x = min_cut_m(0); x <= max_cut_m(0); ++x)
    {

      for (int y = min_cut_m(1); y < min_cut(1); ++y)
      {
        int idx = toAddress(x, y, z);
        resetVoxel(idx);
      }

      for (int y = max_cut(1) + 1; y <= max_cut_m(1); ++y)
      {
        int idx = toAddress(x, y, z);
        resetVoxel(idx);
      }
    }

  for (int y = min_cut_m(1); y <= max_cut_m(1); ++y)
    for (int z = min_cut_m(2); z <= max_cut_m(2); ++z)
    {

      for (int x = min_cut_m(0); x < min_cut(0); ++x)
      {
        int idx = toAddress(x, y, z);
        resetVoxel(idx);
      }

      for (int x = max_cut(0) + 1; x <= max_cut_m(0); ++x)
      {
        int idx = toAddress(x, y, z);
        resetVoxel(idx);
      }
    }

  // Rebuild from every remaining source. Clearing a footprint alone would erase
  // another obstacle's inflation; full rebuild also removes old halo outside the crop.
  const int step = ceil(mp_.obstacles_inflation_ / mp_.resolution_);
  plan_env::rebuildInflation(md_.occupancy_buffer_inflate_,mp_.map_voxel_num_.x(),
      mp_.map_voxel_num_.y(),mp_.map_voxel_num_.z(),step,[this](int i){ return occupiedCell(i); });

}

bool GridMap::occupiedCell(int address) const {
  return md_.occupancy_buffer_[address] >= mp_.min_occupancy_log_ ||
      (snapshot_enabled_ && snapshot_hit_[address]) || objects_.occupied(address) || surfaces_.occupied(address);
}

bool GridMap::staticCell(int address) const {
  return md_.occupancy_buffer_[address]>=mp_.min_occupancy_log_ ||
      (snapshot_enabled_ && snapshot_hit_[address]) || objects_.staticOccupied(address) || surfaces_.stable(address);
}

void GridMap::resetVoxel(int address) {
  md_.occupancy_buffer_[address] = mp_.clamp_min_log_-mp_.unknown_flag_;
  md_.occupancy_buffer_inflate_[address] = 0;
  md_.count_hit_[address] = md_.count_hit_and_miss_[address] = 0;
  md_.flag_rayend_[address] = md_.flag_traverse_[address] = -1;
  if (snapshot_enabled_) snapshot_hit_[address] = 0;
  objects_.reset(address);
  surfaces_.reset(address);
}

void GridMap::depthSceneCallback(const plan_env::DepthSceneConstPtr& scene) {
  scene_valid_ = false;
  if (scene->separation_version != 6 || !scene->valid || scene->session.empty() || scene->sequence == 0 ||
      scene->header.frame_id != mp_.frame_id_ ||
      scene->header.stamp != scene->depth.header.stamp ||
      scene->labels.header.stamp != scene->depth.header.stamp ||
      scene->labels.encoding != sensor_msgs::image_encodings::TYPE_32SC1 ||
      scene->labels.width != scene->depth.width || scene->labels.height != scene->depth.height)
    return;
  // Never mix identities across camera/tracker restarts. New session requires map restart.
  if (!scene_session_.empty() && scene_session_ != scene->session) {
    snapshot_epoch_invalid_ = true;
    return;
  }
  if (scene->sequence <= scene_sequence_) return;
  std::unordered_set<uint32_t> ids(scene->dynamic_ids.begin(),scene->dynamic_ids.end());
  if (ids.size()!=scene->dynamic_ids.size() || ids.size()>32 || ids.count(0)) return;
  std::unordered_set<uint32_t> confirmed(scene->confirmed_dynamic_ids.begin(),scene->confirmed_dynamic_ids.end());
  std::unordered_set<uint32_t> resolved(scene->resolved_risk_ids.begin(),scene->resolved_risk_ids.end());
  if(confirmed.size()>4096 || confirmed.count(0) || confirmed.size()!=scene->confirmed_dynamic_ids.size())return;
  for(auto id:ids)if(!confirmed.count(id)||resolved.count(id))return;
  const size_t retired_count=scene->retired_risk_ids.size();
  if(retired_count>4096 || scene->retired_risk_stamps.size()!=retired_count ||
      scene->retired_risk_reasons.size()!=retired_count || scene->retired_risk_sequences.size()!=retired_count)return;
  std::unordered_set<uint32_t> retired;
  for(size_t i=0;i<retired_count;++i){
    auto id=scene->retired_risk_ids[i];const auto& reason=scene->retired_risk_reasons[i];
    if(!confirmed.count(id)||ids.count(id)||!retired.insert(id).second||
       scene->retired_risk_stamps[i].isZero()||scene->retired_risk_stamps[i]>ros::Time::now()||
       scene->retired_risk_sequences[i]==0||scene->retired_risk_sequences[i]>scene->sequence||
       (reason!="expired_3s"&&reason!="out_of_local_range"))return;
  }
  for(auto id:dynamic_ids_)if(!ids.count(id)&&!resolved.count(id)&&!retired.count(id))return;
  std::unordered_set<uint32_t> live(scene->live_track_ids.begin(),scene->live_track_ids.end());
  if(live.size()>32||live.count(0)||live.size()!=scene->live_track_ids.size())return;
  for(auto id:ids)if(!live.count(id))return;
  for(auto id:scene->stationary_ids)if(!live.count(id))return;
  try {
    auto labels = cv_bridge::toCvCopy(scene->labels, scene->labels.encoding);
    for(int v=mp_.depth_filter_margin_;v<labels->image.rows-mp_.depth_filter_margin_;v+=mp_.skip_pixel_)
      for(int u=mp_.depth_filter_margin_;u<labels->image.cols-mp_.depth_filter_margin_;u+=mp_.skip_pixel_) {
        auto owner=labels->image.at<int32_t>(v,u);if(owner>0&&!live.count(owner))return;
      }
    double minimum; cv::minMaxLoc(labels->image, &minimum, nullptr);
    if (minimum < -3 || !std::isfinite(scene->sensor_depth_max) ||
        scene->sensor_depth_max<5. || scene->sensor_depth_max>60.) return;
    visual_sensor_max_=scene->sensor_depth_max;
    const auto previous = snapshot_pending_;
    depthPoseCallback(boost::make_shared<sensor_msgs::Image>(scene->depth),
                      boost::make_shared<geometry_msgs::PoseStamped>(scene->camera_pose));
    if (snapshot_epoch_invalid_ || !md_.occ_need_update_ || snapshot_pending_ == previous) return;
    object_labels_ = labels->image;
    scene_session_ = scene->session;
    scene_sequence_ = scene->sequence;
    dynamic_ids_ = std::move(ids);
    retired_ids_=scene->retired_risk_ids;retired_stamps_=scene->retired_risk_stamps;
    retired_reasons_=scene->retired_risk_reasons;retired_sequences_=scene->retired_risk_sequences;
    if(confirmed!=confirmed_dynamic_ids_)++cleanup_revision_;
    confirmed_dynamic_ids_=std::move(confirmed);
    objects_.setDynamic(confirmed_dynamic_ids_, cleaned_object_voxels_, restored_object_voxels_);
    objects_.collectHistory(confirmed_dynamic_ids_);
    objects_.setStationary(std::unordered_set<uint32_t>(scene->stationary_ids.begin(),scene->stationary_ids.end()));
    // Fuse immediately so the exported version always describes completed work.
    scene_valid_ = true;
    updateOccupancyCallback(ros::TimerEvent());
  } catch (const std::exception& e) {
    scene_valid_=false;
    ROS_ERROR_THROTTLE(2, "Invalid visual scene image: %s", e.what());
  }
}

void GridMap::visCallback(const ros::TimerEvent & /*event*/)
{

  const auto started=std::chrono::steady_clock::now();
  publishMap();
  publishMapInflate(true);
  visualization_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
}

void GridMap::updateOccupancyCallback(const ros::TimerEvent & /*event*/)
{
  if (!md_.occ_need_update_)
    return;
  const auto fusion_started=std::chrono::steady_clock::now();

  /* update occupancy */
  // ros::Time t1, t2, t3, t4;
  // t1 = ros::Time::now();

  projectDepthImage();
  const auto projected=std::chrono::steady_clock::now();
  raycastProcess();
  const auto traced=std::chrono::steady_clock::now();

  if (md_.local_updated_)
    clearAndInflateLocalMap();
  if (snapshot_enabled_ && md_.local_updated_ && !snapshot_pending_.isZero()) {
    snapshot_fused_ = snapshot_pending_;
    ++snapshot_revision_;
  }

  // t4 = ros::Time::now();

  // cout << setprecision(7);
  // cout << "t2=" << (t2-t1).toSec() << " t3=" << (t3-t2).toSec() << " t4=" << (t4-t3).toSec() << endl;;

  // md_.fuse_time_ += (t2 - t1).toSec();
  // md_.max_fuse_time_ = max(md_.max_fuse_time_, (t2 - t1).toSec());

  // if (mp_.show_occ_time_)
  //   ROS_WARN("Fusion: cur t = %lf, avg t = %lf, max t = %lf", (t2 - t1).toSec(),
  //            md_.fuse_time_ / md_.update_num_, md_.max_fuse_time_);

  md_.occ_need_update_ = false;
  md_.local_updated_ = false;
  const auto done=std::chrono::steady_clock::now();
  projection_ms_=std::chrono::duration<double,std::milli>(projected-fusion_started).count();
  ray_fusion_ms_=std::chrono::duration<double,std::milli>(traced-projected).count();
  inflation_ms_=std::chrono::duration<double,std::milli>(done-traced).count();
  last_fusion_ms_=std::chrono::duration<double,std::milli>(done-fusion_started).count();
}

void GridMap::depthPoseCallback(const sensor_msgs::ImageConstPtr &img,
                                const geometry_msgs::PoseStampedConstPtr &pose)
{
  if (snapshot_enabled_ && !snapshotInput(img->header.stamp, pose->header.stamp, pose->header.frame_id)) return;
  if (snapshot_enabled_ && (img->width != 640 || img->height != 480 ||
      (img->encoding != sensor_msgs::image_encodings::TYPE_32FC1 && img->encoding != sensor_msgs::image_encodings::TYPE_16UC1))) {
    snapshot_epoch_invalid_ = true;
    ROS_ERROR_THROTTLE(2, "Voxel snapshot requires the configured 640x480 depth stream; restart after correcting input");
    return;
  }
  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);

  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
  {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  // std::cout << "depth: " << md_.depth_image_.cols << ", " << md_.depth_image_.rows << std::endl;

  /* get pose */
  md_.camera_pos_(0) = pose->pose.position.x;
  md_.camera_pos_(1) = pose->pose.position.y;
  md_.camera_pos_(2) = pose->pose.position.z;
  md_.camera_q_ = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x,
                                     pose->pose.orientation.y, pose->pose.orientation.z);
  if (snapshot_enabled_) {
    if (!md_.camera_pos_.allFinite() || !md_.camera_q_.coeffs().allFinite() || md_.camera_q_.norm() < 1e-6) {
      snapshot_epoch_invalid_ = true;
      return;
    }
    md_.camera_q_.normalize();
  }
  if (isInMap(md_.camera_pos_))
  {
    md_.has_odom_ = true;
    md_.update_num_ += 1;
    md_.occ_need_update_ = true;
  }
  else
  {
    md_.occ_need_update_ = false;
  }
}
void GridMap::odomCallback(const nav_msgs::OdometryConstPtr &odom)
{
  if (md_.has_first_depth_)
    return;

  md_.camera_pos_(0) = odom->pose.pose.position.x;
  md_.camera_pos_(1) = odom->pose.pose.position.y;
  md_.camera_pos_(2) = odom->pose.pose.position.z;

  md_.has_odom_ = true;
}

void GridMap::cloudCallback(const sensor_msgs::PointCloud2ConstPtr &img)
{
  if (visual_input_) return;
  if (snapshot_enabled_) snapshot_cloud_input_ = true;

  pcl::PointCloud<pcl::PointXYZ> latest_cloud;
  pcl::fromROSMsg(*img, latest_cloud);

  md_.has_cloud_ = true;

  if (!md_.has_odom_)
  {
    std::cout << "no odom!" << std::endl;
    return;
  }

  if (latest_cloud.points.size() == 0)
    return;

  if (isnan(md_.camera_pos_(0)) || isnan(md_.camera_pos_(1)) || isnan(md_.camera_pos_(2)))
    return;

  this->resetBuffer(md_.camera_pos_ - mp_.local_update_range_,
                    md_.camera_pos_ + mp_.local_update_range_);

  pcl::PointXYZ pt;
  Eigen::Vector3d p3d, p3d_inf;

  int inf_step = ceil(mp_.obstacles_inflation_ / mp_.resolution_);
  int inf_step_z = 1;

  double max_x, max_y, max_z, min_x, min_y, min_z;

  min_x = mp_.map_max_boundary_(0);
  min_y = mp_.map_max_boundary_(1);
  min_z = mp_.map_max_boundary_(2);

  max_x = mp_.map_min_boundary_(0);
  max_y = mp_.map_min_boundary_(1);
  max_z = mp_.map_min_boundary_(2);

  for (size_t i = 0; i < latest_cloud.points.size(); ++i)
  {
    pt = latest_cloud.points[i];
    p3d(0) = pt.x, p3d(1) = pt.y, p3d(2) = pt.z;

    /* point inside update range */
    Eigen::Vector3d devi = p3d - md_.camera_pos_;
    Eigen::Vector3i inf_pt;

    if (fabs(devi(0)) < mp_.local_update_range_(0) && fabs(devi(1)) < mp_.local_update_range_(1) &&
        fabs(devi(2)) < mp_.local_update_range_(2))
    {

      /* inflate the point */
      for (int x = -inf_step; x <= inf_step; ++x)
        for (int y = -inf_step; y <= inf_step; ++y)
          for (int z = -inf_step_z; z <= inf_step_z; ++z)
          {

            p3d_inf(0) = pt.x + x * mp_.resolution_;
            p3d_inf(1) = pt.y + y * mp_.resolution_;
            p3d_inf(2) = pt.z + z * mp_.resolution_;

            max_x = max(max_x, p3d_inf(0));
            max_y = max(max_y, p3d_inf(1));
            max_z = max(max_z, p3d_inf(2));

            min_x = min(min_x, p3d_inf(0));
            min_y = min(min_y, p3d_inf(1));
            min_z = min(min_z, p3d_inf(2));

            posToIndex(p3d_inf, inf_pt);

            if (!isInMap(inf_pt))
              continue;

            int idx_inf = toAddress(inf_pt);

            md_.occupancy_buffer_inflate_[idx_inf] = 1;
          }
    }
  }

  min_x = min(min_x, md_.camera_pos_(0));
  min_y = min(min_y, md_.camera_pos_(1));
  min_z = min(min_z, md_.camera_pos_(2));

  max_x = max(max_x, md_.camera_pos_(0));
  max_y = max(max_y, md_.camera_pos_(1));
  max_z = max(max_z, md_.camera_pos_(2));

  max_z = max(max_z, mp_.ground_height_);

  posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
  posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);

  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);
}

void GridMap::publishMap()
{

  if (map_pub_.getNumSubscribers()+static_map_pub_.getNumSubscribers()+pending_map_pub_.getNumSubscribers() <= 0)
    return;

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::PointCloud<pcl::PointXYZ> static_cloud,pending_cloud;

  Eigen::Vector3i min_cut = md_.local_bound_min_;
  Eigen::Vector3i max_cut = md_.local_bound_max_;

  int lmm = mp_.local_map_margin_ / 2;
  min_cut -= Eigen::Vector3i(lmm, lmm, lmm);
  max_cut += Eigen::Vector3i(lmm, lmm, lmm);

  boundIndex(min_cut);
  boundIndex(max_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {
        if (!occupiedCell(toAddress(x, y, z)))
          continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (pos(2) > mp_.visualization_truncate_height_)
          continue;
        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        cloud.push_back(pt);
        if(staticCell(toAddress(x,y,z)))static_cloud.push_back(pt);else pending_cloud.push_back(pt);
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  map_pub_.publish(cloud_msg);
  auto publishLayer=[&](pcl::PointCloud<pcl::PointXYZ>& layer,ros::Publisher& publisher){
    layer.width=layer.points.size();layer.height=1;layer.is_dense=true;layer.header.frame_id=mp_.frame_id_;
    sensor_msgs::PointCloud2 msg;pcl::toROSMsg(layer,msg);msg.header.stamp=snapshot_fused_;publisher.publish(msg);
  };
  publishLayer(static_cloud,static_map_pub_);publishLayer(pending_cloud,pending_map_pub_);
}

void GridMap::publishMapInflate(bool all_info)
{

  if (map_inf_pub_.getNumSubscribers() <= 0)
    return;

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = md_.local_bound_min_;
  Eigen::Vector3i max_cut = md_.local_bound_max_;

  if (all_info)
  {
    int lmm = mp_.local_map_margin_;
    min_cut -= Eigen::Vector3i(lmm, lmm, lmm);
    max_cut += Eigen::Vector3i(lmm, lmm, lmm);
  }

  boundIndex(min_cut);
  boundIndex(max_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {
        if (md_.occupancy_buffer_inflate_[toAddress(x, y, z)] == 0)
          continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (pos(2) > mp_.visualization_truncate_height_)
          continue;

        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        cloud.push_back(pt);
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  map_inf_pub_.publish(cloud_msg);

  // ROS_INFO("pub map");
}

void GridMap::publishUnknown()
{
  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = md_.local_bound_min_;
  Eigen::Vector3i max_cut = md_.local_bound_max_;

  boundIndex(max_cut);
  boundIndex(min_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {

        if (md_.occupancy_buffer_[toAddress(x, y, z)] < mp_.clamp_min_log_ - 1e-3)
        {
          Eigen::Vector3d pos;
          indexToPos(Eigen::Vector3i(x, y, z), pos);
          if (pos(2) > mp_.visualization_truncate_height_)
            continue;

          pt.x = pos(0);
          pt.y = pos(1);
          pt.z = pos(2);
          cloud.push_back(pt);
        }
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;

  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  unknown_pub_.publish(cloud_msg);
}

bool GridMap::odomValid() { return md_.has_odom_; }

bool GridMap::hasDepthObservation() { return md_.has_first_depth_; }

Eigen::Vector3d GridMap::getOrigin() { return mp_.map_origin_; }

// int GridMap::getVoxelNum() {
//   return mp_.map_voxel_num_[0] * mp_.map_voxel_num_[1] * mp_.map_voxel_num_[2];
// }

void GridMap::getRegion(Eigen::Vector3d &ori, Eigen::Vector3d &size)
{
  ori = mp_.map_origin_, size = mp_.map_size_;
}

void GridMap::depthOdomCallback(const sensor_msgs::ImageConstPtr &img,
                                const nav_msgs::OdometryConstPtr &odom)
{
  // The current bridge supplies an optical pose; other input paths need their own provenance check.
  if (snapshot_enabled_) {
    snapshot_epoch_invalid_ = true;
    ROS_ERROR_THROTTLE(2, "Voxel snapshot currently requires pose_type=1 (optical pose)");
    return;
  }
  /* get pose */
  Eigen::Quaterniond body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                 odom->pose.pose.orientation.x,
                                                 odom->pose.pose.orientation.y,
                                                 odom->pose.pose.orientation.z);    
  Eigen::Matrix3d body_r_m = body_q.toRotationMatrix();   
  Eigen::Matrix4d body2world;
  body2world.block<3, 3>(0, 0) = body_r_m;
  body2world(0, 3) = odom->pose.pose.position.x;
  body2world(1, 3) = odom->pose.pose.position.y;
  body2world(2, 3) = odom->pose.pose.position.z;
  body2world(3, 3) = 1.0;
  
  Eigen::Matrix4d cam_T = body2world * md_.cam2body_;
  md_.camera_pos_(0) = cam_T(0, 3);
  md_.camera_pos_(1) = cam_T(1, 3);
  md_.camera_pos_(2) = cam_T(2, 3);
  md_.camera_q_ = Eigen::Quaterniond(cam_T.block<3, 3>(0, 0));

  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
  {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  md_.occ_need_update_ = true;
}

// GridMap

bool GridMap::snapshotInput(const ros::Time& depth, const ros::Time& pose, const std::string& frame) {
  const ros::Time now = ros::Time::now();
  if (!snapshot_last_clock_.isZero() && now < snapshot_last_clock_) snapshot_epoch_invalid_ = true;
  snapshot_last_clock_ = now;
  if (frame != mp_.frame_id_) { snapshot_epoch_invalid_ = true; return false; }
  if (snapshot_epoch_invalid_ || depth.isZero() || pose.isZero() ||
      std::abs((depth-pose).toSec()) > 0.05 || (now-depth).toSec() < 0 || (now-pose).toSec() < 0 ||
      (now-depth).toSec() > 0.5 || (now-pose).toSec() > 0.5) return false;
  const ros::Time stamp = depth < pose ? depth : pose;
  if (!snapshot_pending_.isZero() && stamp <= snapshot_pending_) return false;
  snapshot_pending_ = stamp;
  return true;
}

void GridMap::snapshotCallback(const ros::TimerEvent&) {
  const ros::Time now = ros::Time::now();
  if (!snapshot_last_clock_.isZero() && now < snapshot_last_clock_) snapshot_epoch_invalid_ = true;
  snapshot_last_clock_ = now;
  const bool diagnostic=snapshot_pub_.getNumSubscribers()>0;
  const bool compact=collision_pub_.getNumSubscribers()>0;
  if (!diagnostic && !compact && collision_status_pub_.getNumSubscribers()==0) return;
  const auto started=std::chrono::steady_clock::now();
  plan_env::VoxelMap out;
  std::vector<uint8_t> collision;
  const int padding=int(std::ceil(mp_.obstacles_inflation_/mp_.resolution_));
  out.header.frame_id = mp_.frame_id_;
  out.header.stamp = snapshot_fused_;
  out.generated_at = now;
  out.map_id = snapshot_id_;
  out.revision = snapshot_revision_;
  out.resolution = mp_.resolution_;
  out.scene_session = scene_session_;
  out.scene_sequence = scene_sequence_;
  out.removed_object_ids.assign(confirmed_dynamic_ids_.begin(), confirmed_dynamic_ids_.end());
  out.active_risk_ids.assign(dynamic_ids_.begin(),dynamic_ids_.end());
  out.cleanup_revision=cleanup_revision_;
  out.retired_risk_ids=retired_ids_;out.retired_risk_stamps=retired_stamps_;
  out.retired_risk_reasons=retired_reasons_;out.retired_risk_sequences=retired_sequences_;
  out.fusion_ms=last_fusion_ms_;
  out.separation_version=visual_input_?6:0;
  out.cleaned_object_voxels = cleaned_object_voxels_;
  out.restored_object_voxels = restored_object_voxels_;
  if (snapshot_epoch_invalid_) out.reason = "map_epoch_or_input_invalid_restart_required";
  else if (visual_input_ && !scene_valid_) out.reason = "visual_scene_invalid";
  else if (snapshot_cloud_input_) out.reason = "pointcloud_input_has_no_free_space_evidence";
  else if (snapshot_fused_.isZero()) out.reason = "no_completed_depth_fusion";
  else if ((now-snapshot_fused_).toSec() < 0 || (now-snapshot_fused_).toSec() > 0.5) out.reason = "depth_fusion_stale";
  else {
    Eigen::Vector3i lo, hi;
    posToIndex(md_.camera_pos_ - mp_.local_update_range_, lo);
    posToIndex(md_.camera_pos_ + mp_.local_update_range_, hi);
    boundIndex(lo); boundIndex(hi);
    const Eigen::Vector3i shape = hi-lo+Eigen::Vector3i::Ones();
    const int64_t count = int64_t(shape.x())*shape.y()*shape.z();
    if (count <= 0 || count > 2000000) out.reason = "snapshot_cell_limit";
    else {
      for (int axis=0; axis<3; ++axis) {
        out.origin[axis] = mp_.map_origin_[axis] + lo[axis]*mp_.resolution_;
        out.shape[axis] = shape[axis];
      }
      if(compact) collision.reserve(static_cast<size_t>(count));
      if(diagnostic) out.cells.reserve(static_cast<size_t>(count));
      if(diagnostic) out.inflated_cells.reserve(static_cast<size_t>(count));
      std::ostringstream evidence;evidence<<"[";size_t evidence_count=0;
      if(diagnostic) {out.static_cells.reserve(static_cast<size_t>(count));out.pending_cells.reserve(static_cast<size_t>(count));}
      for (int x=lo.x(); x<=hi.x(); ++x)
        for (int y=lo.y(); y<=hi.y(); ++y)
          for (int z=lo.z(); z<=hi.z(); ++z) {
            const bool edge=x-lo.x()<padding || hi.x()-x<padding || y-lo.y()<padding || hi.y()-y<padding || z-lo.z()<padding || hi.z()-z<padding;
            if(compact) collision.push_back(edge || md_.occupancy_buffer_inflate_[toAddress(x,y,z)] ? 1 : 0);
            if(diagnostic) {
            out.cells.push_back(plan_env_snapshot::classify(md_.occupancy_buffer_[toAddress(x,y,z)],
                                   mp_.clamp_min_log_, mp_.min_occupancy_log_, occupiedCell(toAddress(x,y,z))));
            out.static_cells.push_back(plan_env_snapshot::classify(md_.occupancy_buffer_[toAddress(x,y,z)],
                mp_.clamp_min_log_,mp_.min_occupancy_log_,staticCell(toAddress(x,y,z))));
            out.pending_cells.push_back(occupiedCell(toAddress(x,y,z))&&!staticCell(toAddress(x,y,z))?100:0);
            out.inflated_cells.push_back(md_.occupancy_buffer_inflate_[toAddress(x,y,z)]?100:0);
            if(out.pending_cells.back()==100&&evidence_count<512){
              if(evidence_count++)evidence<<",";
              evidence<<"{\"index\":["<<x-lo.x()<<","<<y-lo.y()<<","<<z-lo.z()<<"],\"owners\":"
                <<objects_.diagnostic(toAddress(x,y,z))<<",\"surface\":"<<surfaces_.diagnostic(toAddress(x,y,z))<<"}";
            }
          }
      } // optional evidence layers
      out.valid = true;
      evidence<<"]";out.pending_evidence_json=evidence.str();
      out.reason = visual_input_ ? "depth_static_separated" : "raw_depth_evidence";
    }
  }
  out.endpoint_fusion_ms=endpoint_fusion_ms_;
  out.projection_ms=projection_ms_;out.ray_fusion_ms=ray_fusion_ms_;
  out.inflation_ms=inflation_ms_;out.visualization_ms=visualization_ms_;
  out.snapshot_build_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
  const auto publish_started=std::chrono::steady_clock::now();
  if(diagnostic) snapshot_pub_.publish(out);
  plan_env::CollisionMap small;
  small.header=out.header;
  small.generated_at=out.generated_at;
  small.map_id=out.map_id;
  small.revision=out.revision;
  small.valid=out.valid;
  small.reason=out.reason;
  small.resolution=out.resolution;
  small.origin=out.origin;
  small.shape=out.shape;
  small.scene_session=out.scene_session;
  small.scene_sequence=out.scene_sequence;
  small.removed_object_ids=out.removed_object_ids;
  small.cleaned_object_voxels=out.cleaned_object_voxels;
  small.restored_object_voxels=out.restored_object_voxels;
  small.separation_version=out.separation_version;
  small.active_risk_ids=out.active_risk_ids;
  small.cleanup_revision=out.cleanup_revision;
  small.retired_risk_ids=out.retired_risk_ids;
  small.retired_risk_stamps=out.retired_risk_stamps;
  small.retired_risk_reasons=out.retired_risk_reasons;
  small.retired_risk_sequences=out.retired_risk_sequences;
  small.fusion_ms=out.fusion_ms;
  small.projection_ms=out.projection_ms;
  small.ray_fusion_ms=out.ray_fusion_ms;
  small.inflation_ms=out.inflation_ms;
  small.snapshot_build_ms=out.snapshot_build_ms;
  small.visualization_ms=out.visualization_ms;
  small.endpoint_fusion_ms=out.endpoint_fusion_ms;
  small.collision_schema=1; small.body_extent=mp_.obstacles_inflation_;
  small.padding_cells=padding; small.collision_policy="cube_unknown_allowed_crop_blocked";
  collision_status_pub_.publish(small); // Metadata only: tracker never decodes voxels.
  if(compact && (!small.valid || small.revision!=last_collision_revision_)) {
    small.collision.swap(collision);
    collision_pub_.publish(small);
    last_collision_revision_=small.valid?small.revision:0;
  }
  std::ostringstream timing;
  timing << "{\"revision\":" << out.revision << ",\"snapshot_build_ms\":" << out.snapshot_build_ms
         << ",\"publish_enqueue_ms\":" << std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-publish_started).count()
         << ",\"acquisition_age_s\":" << (ros::Time::now()-out.header.stamp).toSec() << "}";
  std_msgs::String timing_msg;timing_msg.data=timing.str();map_timing_pub_.publish(timing_msg);
}

void GridMap::collisionCallback(const plan_env::CollisionMapConstPtr& msg) {
  if(collision_input_ && msg->map_id==collision_input_->map_id && msg->revision<collision_input_->revision) return;
  collision_input_.reset(); md_.has_first_depth_=false;
  const uint64_t count=uint64_t(msg->shape[0])*msg->shape[1]*msg->shape[2];
  if(!msg->valid || msg->collision_schema!=1 || msg->header.frame_id!=mp_.frame_id_ ||
     msg->collision_policy!="cube_unknown_allowed_crop_blocked" || msg->map_id.empty() || msg->revision==0 ||
     !std::isfinite(msg->resolution) || msg->resolution<.01 || count==0 || count>2000000 || count!=msg->collision.size() ||
     !std::isfinite(msg->body_extent) || std::abs(msg->body_extent-mp_.obstacles_inflation_)>1e-9 ||
     msg->padding_cells!=uint32_t(std::ceil(msg->body_extent/msg->resolution))) return;
  for(int a=0;a<3;++a) if(!std::isfinite(msg->origin[a]) || msg->shape[a]==0 || msg->shape[a]>2000) return;
  for(auto value:msg->collision) if(value>1) return;
  collision_input_=msg; md_.has_first_depth_=true;
}

int GridMap::externalOccupancy(const Eigen::Vector3d& pos) const {
  const auto& m=collision_input_;
  if(!m || !pos.allFinite()) return 1;
  const double age=(ros::Time::now()-m->header.stamp).toSec();
  if(age<0 || age>1.) return 1;
  int index[3];
  for(int a=0;a<3;++a) {
    const double cell=std::floor((pos[a]-m->origin[a])/m->resolution);
    if(cell<0 || cell>=m->shape[a]) return 1;
    index[a]=int(cell);
  }
  return m->collision[(index[0]*m->shape[1]+index[1])*m->shape[2]+index[2]] ? 1 : 0;
}
