#include "raycast/grid_map.h"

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
  node_.param("grid_map/obstacles_inflation", mp_.obstacles_inflation_, 0.0);
  node_.param("grid_map/obstacles_inflation_z", mp_.obstacles_inflation_z_, 0.0);

  node_.param("grid_map/send_update_range_x", mp_.send_update_range_(0), -1.0);
  node_.param("grid_map/send_update_range_y", mp_.send_update_range_(1), -1.0);
  node_.param("grid_map/send_update_range_z", mp_.send_update_range_(2), -1.0);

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

  node_.param("grid_map/visualization_truncate_height", mp_.visualization_truncate_height_, -0.1);
  node_.param("grid_map/virtual_ceil_height", mp_.virtual_ceil_height_, -0.1);
  node_.param("grid_map/virtual_ceil_yp", mp_.virtual_ceil_yp_, -0.1);
  node_.param("grid_map/virtual_ceil_yn", mp_.virtual_ceil_yn_, -0.1);

  node_.param("grid_map/show_occ_time", mp_.show_occ_time_, false);
  node_.param("grid_map/pose_type", mp_.pose_type_, 1);

  node_.param("grid_map/frame_id", mp_.frame_id_, string("world"));
  node_.param("grid_map/local_map_margin", mp_.local_map_margin_, 1);
  node_.param("grid_map/ground_height", mp_.ground_height_, 1.0);   //地图的z轴零点所在位置，
  node_.param("grid_map/odom_depth_timeout", mp_.odom_depth_timeout_, 1.0);
  node_.param("grid_map/self_id", self_id, 0);
  node_.param("grid_map/half", mp_.half, 0.5);
  

  if( mp_.virtual_ceil_height_ - mp_.ground_height_ > z_size)
  {
    mp_.virtual_ceil_height_ = mp_.ground_height_ + z_size;
  }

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
  // md_.occupancy_buffer_ = vector<double>(buffer_size, mp_.clamp_max_log_);
  md_.occupancy_buffer_inflate_ = vector<char>(buffer_size, 0);

  md_.count_hit_and_miss_ = vector<short>(buffer_size, 0);
  md_.count_hit_ = vector<short>(buffer_size, 0);
  md_.flag_rayend_ = vector<char>(buffer_size, -1);
  md_.flag_traverse_ = vector<char>(buffer_size, -1);

  md_.raycast_num_ = 0;

  md_.proj_points_cnt = 0;

  // use odometry and point cloud
  indep_cloud_sub_ =
      node_.subscribe<sensor_msgs::PointCloud2>("/grid_map/cloud", 10, &GridMap::cloudCallback, this);//drone_$(arg drone_id)_pcl_render_node/cloud"
  indep_odom_sub_ =
      node_.subscribe<nav_msgs::Odometry>("/grid_map/odom", 10, &GridMap::odomCallback, this);

  //with template can't compile successfully???
  // broadcast_odom_sub_ = 
      // node_.subscribe("/broadcast_odom2", 10, &GridMap::BroadcastOdomCallback, this);

  lidar_cloud_sub_ =
      node_.subscribe<sensor_msgs::PointCloud2>("grid_map/realcloud", 10, &GridMap::lidarCloudCallback, this);
  lidar_odom_sub_ =
      node_.subscribe<nav_msgs::Odometry>("grid_map/realodom", 10, &GridMap::lidarOdomCallback, this);
  ugv_odom_sub_ =
      node_.subscribe<nav_msgs::Odometry>("grid_map/ugvodom", 10, &GridMap::UGVOdomCallback, this);
  // occ_timer_ = node_.createTimer(ros::Duration(0.048), &GridMap::updateOccupancyCallback, this);
  // pub_timer_ = node_.createTimer(ros::Duration(0.10), &GridMap::pubCallback, this);
  vis_timer_ = node_.createTimer(ros::Duration(0.10), &GridMap::visCallback, this);

  map_pub_ = node_.advertise<sensor_msgs::PointCloud2>("grid_map/occupancy", 10);
  map_inf_pub_ = node_.advertise<sensor_msgs::PointCloud2>("grid_map/occupancy_inflate", 10);
  mapodom_pub_ = node_.advertise<mapmsgs::mapodom>("grid_map/mapodom", 10);

  md_.occ_need_update_ = false;
  md_.local_updated_ = false;
  md_.has_first_depth_ = false;
  md_.has_odom_ = false;
  md_.has_cloud_ = false;
  md_.image_cnt_ = 0;
  md_.last_occ_update_time_.fromSec(0);

  md_.fuse_time_ = 0.0;
  md_.update_num_ = 0;
  md_.max_fuse_time_ = 0.0;

  md_.flag_depth_odom_timeout_ = false;
  md_.flag_use_depth_fusion = false;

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
        md_.occupancy_buffer_inflate_[toAddress(x, y, z)] = 0;//膨胀地图清空
      }
}

int GridMap::setCacheOccupancy(Eigen::Vector3d pos, int occ)
{
  if (occ != 1 && occ != 0)
    return INVALID_IDX;

  Eigen::Vector3i id;
  posToIndex(pos, id);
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


void GridMap::raycastProcess(const pcl::PointCloud<pcl::PointXYZ> &cloud)
{
  // if (md_.proj_points_.size() == 0)
  if (cloud.size() == 0)
    return;

  ros::Time t1, t2;

  md_.raycast_num_ += 1;
  // cout<<"ray_num "<<int(md_.raycast_num_)<<endl;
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
  Eigen::Vector3d raycast_half = Eigen::Vector3d(mp_.half, mp_.half, mp_.half);
  Eigen::Vector3d ray_pt, pt_w;

  for (const auto&pt:cloud)
  {
    pt_w << pt.x, pt.y, pt.z;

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
        vox_idx = setCacheOccupancy(pt_w, 1);
      }
    }

    max_x = max(max_x, pt_w(0));
    max_y = max(max_y, pt_w(1));
    max_z = max(max_z, pt_w(2));

    min_x = min(min_x, pt_w(0));
    min_y = min(min_y, pt_w(1));
    min_z = min(min_z, pt_w(2));

    if (vox_idx != INVALID_IDX)
    {
      if (md_.flag_rayend_[vox_idx] == md_.raycast_num_)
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
      Eigen::Vector3d tmp = (ray_pt + raycast_half) * mp_.resolution_;
      length = (tmp - md_.camera_pos_).norm();

      // if (length < mp_.min_ray_length_) break;

      vox_idx = setCacheOccupancy(tmp, 0);

      if (vox_idx != INVALID_IDX)
      {
        if (md_.flag_traverse_[vox_idx] == md_.raycast_num_)
        {
          break;
        }
        else
        {
          md_.flag_traverse_[vox_idx] = md_.raycast_num_;
        }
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

  md_.local_updated_ = true;

  // update occupancy cached in queue
  // Eigen::Vector3d local_range_min = md_.camera_pos_ - mp_.local_update_range_;
  // Eigen::Vector3d local_range_max = md_.camera_pos_ + mp_.local_update_range_;


  // std::cout << "cache all: " << md_.cache_voxel_.size() << std::endl;

  while (!md_.cache_voxel_.empty())
  {

    Eigen::Vector3i idx = md_.cache_voxel_.front();
    int idx_ctns = toAddress(idx);
    md_.cache_voxel_.pop();

    double log_odds_update =
        md_.count_hit_[idx_ctns] >= md_.count_hit_and_miss_[idx_ctns] - md_.count_hit_[idx_ctns] ? mp_.prob_hit_log_ : mp_.prob_miss_log_;

    md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;
    if (md_.occupancy_buffer_[idx_ctns] < mp_.clamp_min_log_ - 1e-3)
      md_.occupancy_buffer_[idx_ctns] = mp_.min_occupancy_log_;
    bool occupy_ori = md_.occupancy_buffer_[idx_ctns] > mp_.min_occupancy_log_? true : false;
    md_.occupancy_buffer_[idx_ctns] =
        std::min(std::max(md_.occupancy_buffer_[idx_ctns] + log_odds_update, mp_.clamp_min_log_),
                 mp_.clamp_max_log_);
    bool occupy = md_.occupancy_buffer_[idx_ctns] > mp_.min_occupancy_log_? true : false;
    // if(occupy_ori != occupy)
    // {
    //   if(occupy_ori == true && occupy == false)//down
    //     inflateCount(idx, false);
    //   else
    //     inflateCount(idx, true);
    // }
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



void GridMap::inflateCount(const Eigen::Vector3i idx, const bool is_up)//true means  free change to occ
{
  int inf_step = ceil(mp_.obstacles_inflation_ / mp_.resolution_);
  int inf_step_z = ceil(mp_.obstacles_inflation_z_ / mp_.resolution_);
  Eigen::Vector3i index_inf;
  if(is_up)
  {
    for (int x = -inf_step; x <= inf_step; ++x)
      for (int y = -inf_step; y <= inf_step; ++y)
        for (int z = -inf_step_z; z <= inf_step_z; ++z)
        {
          index_inf(0) = idx(0) + x;
          index_inf(1) = idx(1) + y;
          index_inf(2) = idx(2) + z;

          if (!isInMap(index_inf))
            continue;
          
          int idx_inf = toAddress(index_inf);
          md_.occupancy_buffer_inflate_[idx_inf] += 1;
      }
  }
  else
  {
    for (int x = -inf_step; x <= inf_step; ++x)
      for (int y = -inf_step; y <= inf_step; ++y)
        for (int z = -inf_step_z; z <= inf_step_z; ++z)
        {
          index_inf(0) =  idx(0) + x;
          index_inf(1) =  idx(1) + y;
          index_inf(2) =  idx(2) + z;

          if (!isInMap(index_inf))
            continue;

          int idx_inf = toAddress(index_inf);
          md_.occupancy_buffer_inflate_[idx_inf] -= 1;
        }
  }
}

void GridMap::clearAndInflateLocalMap()
{
  /*clear outside local*/
  const int vec_margin = 8;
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


  // inflate occupied voxels to compensate robot size

  int inf_step = ceil(mp_.obstacles_inflation_ / mp_.resolution_);
  int inf_step_z = ceil(mp_.obstacles_inflation_z_ / mp_.resolution_);
  vector<Eigen::Vector3i> inf_pts(pow(2 * inf_step + 1, 3));
  // inf_pts.resize(4 * inf_step + 3);
  Eigen::Vector3i inf_pt;

  // clear outdated data
  for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
    for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
      for (int z = md_.local_bound_min_(2); z <= md_.local_bound_max_(2); ++z)
      {
        md_.occupancy_buffer_inflate_[toAddress(x, y, z)] = 0;//过时的点云
      }

  // inflate obstacles
  for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
    for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
      for (int z = md_.local_bound_min_(2); z <= md_.local_bound_max_(2); ++z)
      {

        if (md_.occupancy_buffer_[toAddress(x, y, z)] > mp_.min_occupancy_log_)
        {
          inflatePoint(Eigen::Vector3i(x, y, z), inf_step, inf_pts);

          for (int k = 0; k < (int)inf_pts.size(); ++k)
          {
            inf_pt = inf_pts[k];
            int idx_inf = toAddress(inf_pt);
            if (idx_inf < 0 ||
                idx_inf >= mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2))
            {
              continue;
            }
            md_.occupancy_buffer_inflate_[idx_inf] = 1;
          }
        }
      }
}


void GridMap::visCallback(const ros::TimerEvent & /*event*/)
{
  // publishMapInflate(true);
  publishMap();
}

void GridMap::updateOccupancyCallback(const ros::TimerEvent & /*event*/)
{
 



  if (md_.last_occ_update_time_.toSec() < 1.0 ) md_.last_occ_update_time_ = ros::Time::now();
    // ROS_WARN("diff_1");
  if (!md_.occ_need_update_ || !md_.have_sensor_pos_)
  {
    return;
  }
    // ROS_WARN("diff_2");
  md_.last_occ_update_time_ = ros::Time::now();
  

  if (md_.local_updated_)
    clearAndInflateLocalMap();

  md_.occ_need_update_ = false;
  md_.local_updated_ = false;
}

void GridMap::depthPoseCallback(const sensor_msgs::ImageConstPtr &img,
                                const geometry_msgs::PoseStampedConstPtr &pose)
{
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
  md_.camera_r_m_ = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x,
                                       pose->pose.orientation.y, pose->pose.orientation.z)
                        .toRotationMatrix();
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

  md_.flag_use_depth_fusion = true;
}

// void GridMap::BroadcastOdomCallback(const  fake_car::IDodomPtr &msg) //
// {
//   other_x = msg -> odom.pose.pose.position.x;
//   other_y = msg -> odom.pose.pose.position.y;
//   other_z = msg -> odom.pose.pose.position.z;
//   //have_other_odom = true;
// }

// void GridMap::BroadcastOdomCallback(const   nav_msgs::OdometryConstPtr  &msg) //
// {
//   other_x = msg -> pose.pose.position.x;
//   other_y = msg -> pose.pose.position.y;
//   other_z = msg -> pose.pose.position.z;
//   have_other_odom = true;
// }

void GridMap::odomCallback(const nav_msgs::OdometryConstPtr &odom) //机体在世界系下的坐标
{
  // if (md_.has_first_depth_)
  //   return;

  // md_.camera_pos_(0) = odom->pose.pose.position.x;
  // md_.camera_pos_(1) = odom->pose.pose.position.y;
  // md_.camera_pos_(2) = odom->pose.pose.position.z;

  // md_.has_odom_ = true;
  // md_.cur_odom = *odom;

  if(!md_.have_sensor_pos_)
  {
    md_.have_sensor_pos_ = true;
  }
  // Eigen::Vector3d temp_pos;
  Eigen::Matrix4d T_ex;
  T_ex<<1,0,0,0.00,
        0,1,0,0.00,
        0,0,1,-0.0,
        0,0,0,1.00;
  Eigen::Matrix4d T_body;
  T_body.setIdentity();
  T_body.block(0, 0, 3, 3) = Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x, odom->pose.pose.orientation.y, odom->pose.pose.orientation.z).toRotationMatrix();
  T_body.block(0, 3, 3, 1) = Eigen::Vector3d(odom->pose.pose.position.x, odom->pose.pose.position.y, odom->pose.pose.position.z);
  
  Eigen::Matrix4d T_lidar = T_body * T_ex;
  md_.camera_pos_ <<T_lidar(0, 3),T_lidar(1,3),T_lidar(2,3);
  md_.has_odom_ = true;
}

void GridMap::UGVOdomCallback(const nav_msgs::OdometryConstPtr &msg) //地面机器人的位置，用于清除点云
{
    std::string numstr = msg -> child_frame_id.substr(4);
    int id  = std::stoi(numstr);
    if (md_.ugv_odom_buf_.size() <= id)
    {
      for (size_t i = md_.ugv_odom_buf_.size(); i <= id; i++)
      {
        OneIDodomOfSwarm blank;
        blank.drone_id = -1;
        md_.ugv_odom_buf_.push_back(blank);
      }
    }
    md_.ugv_odom_buf_[id].drone_id = id;
    md_.ugv_odom_buf_[id].pos(0) = msg->pose.pose.position.x;
    md_.ugv_odom_buf_[id].pos(1) = msg->pose.pose.position.y;
    md_.ugv_odom_buf_[id].pos(2) = msg->pose.pose.position.z;
    md_.ugv_odom_buf_[id].vel(0) = msg->twist.twist.linear.x;
    md_.ugv_odom_buf_[id].vel(1) = msg->twist.twist.linear.y;
    md_.ugv_odom_buf_[id].vel(2) = msg->twist.twist.linear.z;
    //cout<<"here"<<endl;
}

void GridMap::lidarCloudCallback(const sensor_msgs::PointCloud2ConstPtr &img)
{
  md_.proj_points_cnt = 0;
  md_.proj_points_.clear();
  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::fromROSMsg(*img,  cloud);
  // ros::Time start_time = ros::Time::now();
  md_.now_map_stamp_ = img->header.stamp.toSec();
  raycastProcess(cloud);

  
  // for (const auto&pt:cloud)
  // {
  //   bool  erase_flag = false;
  //   // {todo}
  //   if(erase_flag) continue;
  //   md_.proj_points_.push_back( Eigen::Vector3d(pt.x, pt.y, pt.z));
  //   md_.proj_points_cnt ++;
  // }
  if(!md_.occ_need_update_ )
  {
    md_.occ_need_update_ = true;
  }
}

void GridMap::lidarOdomCallback(const nav_msgs::OdometryConstPtr &odom)
{
  if(!md_.have_sensor_pos_)
  {
    md_.have_sensor_pos_ = true;
  }
  // Eigen::Vector3d temp_pos;
  Eigen::Matrix4d T_ex;
  T_ex<<1,0,0,0.00,
        0,1,0,0.00,
        0,0,1,-0.0,
        0,0,0,1.00;
  Eigen::Matrix4d T_body;
  T_body.setIdentity();
  T_body.block(0, 0, 3, 3) = Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x, odom->pose.pose.orientation.y, odom->pose.pose.orientation.z).toRotationMatrix();
  T_body.block(0, 3, 3, 1) = Eigen::Vector3d(odom->pose.pose.position.x, odom->pose.pose.position.y, odom->pose.pose.position.z);
  
  Eigen::Matrix4d T_lidar = T_body * T_ex;
  md_.camera_pos_ <<T_lidar(0, 3),T_lidar(1,3),T_lidar(2,3);


  // double temp_time = odom->header.stamp.toSec();
  // if(md_.camera_pos_win_.size()<5)
  // {
  //   md_.camera_pos_win_.insert(pair<double,Eigen::Vector3d>(temp_time, temp_pos));
  // }
  // else
  // {
  //   md_.camera_pos_win_.erase(md_.camera_pos_win_.begin());
  //   md_.camera_pos_win_.insert(pair<double,Eigen::Vector3d>(temp_time, temp_pos));
  // }
}

void GridMap::cloudCallback(const sensor_msgs::PointCloud2ConstPtr &img)
{

  // md_.proj_points_cnt = 0;
  // md_.proj_points_.clear();

  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::fromROSMsg(*img,  cloud);
  mapstamp = img -> header.stamp;

 

  md_.has_cloud_ = true;
  if (!md_.has_odom_)
  {
    std::cout << "no odom!" << std::endl;
    return;
  }

  if (cloud.points.size() == 0)
    return;

  if (isnan(md_.camera_pos_(0)) || isnan(md_.camera_pos_(1)) || isnan(md_.camera_pos_(2)))
    return;

  // this->resetBuffer(md_.camera_pos_ - mp_.local_update_range_-0.1*Eigen::Vector3d::Ones(),
  //                   md_.camera_pos_ + mp_.local_update_range_+0.1*Eigen::Vector3d::Ones());

  pcl::PointXYZ pt;
  Eigen::Vector3d p3d, p3d_inf;

  int inf_step = ceil(mp_.obstacles_inflation_ / mp_.resolution_);
  int inf_step_z = ceil(mp_.obstacles_inflation_z_ / mp_.resolution_);

  double max_x, max_y, max_z, min_x, min_y, min_z;

  min_x = mp_.map_max_boundary_(0);
  min_y = mp_.map_max_boundary_(1);
  min_z = mp_.map_max_boundary_(2);

  max_x = mp_.map_min_boundary_(0);
  max_y = mp_.map_min_boundary_(1);
  max_z = mp_.map_min_boundary_(2);

  for (size_t i = 0; i < cloud.points.size(); ++i)
  {
    pt = cloud.points[i];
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

            max_x = max(max_x, p3d(0));
            max_y = max(max_y, p3d(1));
            max_z = max(max_z, p3d(2));

            min_x = min(min_x, p3d(0));
            min_y = min(min_y, p3d(1));
            min_z = min(min_z, p3d(2));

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

  md_.now_map_stamp_ = img->header.stamp.toSec();
  // ros::Time start_time = ros::Time::now();
  
  raycastProcess(cloud);
    if(!md_.occ_need_update_ )
  {
    md_.occ_need_update_ = true;
  }
  // if (md_.local_updated_) {
  //   clearAndInflateLocalMap();
  //   md_.local_updated_ = false;
  // }
  
}

void GridMap::publishMap()
{

  // if (map_pub_.getNumSubscribers() <= 0)
  //   return;

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  // Eigen::Vector3i min_cut = md_.local_bound_min_;
  // Eigen::Vector3i max_cut = md_.local_bound_max_;

  // int lmm = mp_.local_map_margin_ / 2;
  // min_cut -= Eigen::Vector3i(lmm, lmm, lmm);
  // max_cut += Eigen::Vector3i(lmm, lmm, lmm);

  // boundIndex(min_cut);
  // boundIndex(max_cut);

  Eigen::Vector3i min_cut = Eigen::Vector3i::Zero();
  Eigen::Vector3i max_cut = Eigen::Vector3i::Zero();

  if (isnan(md_.camera_pos_(0)) || isnan(md_.camera_pos_(1)) || isnan(md_.camera_pos_(2)))
    return;

  posToIndex(md_.camera_pos_ - mp_.local_update_range_, min_cut);
  posToIndex(md_.camera_pos_ + mp_.local_update_range_, max_cut);

  // std::cout << "min_cut: " << min_cut(0) << ", " << min_cut(1) << ", " << min_cut(2) << std::endl;
  // std::cout << "max_cut: " << max_cut(0) << ", " << max_cut(1) << ", " << max_cut(2) << std::endl;

  boundIndex(min_cut);
  boundIndex(max_cut);

  // std::cout << "min_cut2: " << min_cut(0) << ", " << min_cut(1) << ", " << min_cut(2) << std::endl;
  // std::cout << "max_cut2: " << max_cut(0) << ", " << max_cut(1) << ", " << max_cut(2) << std::endl;

  for (int x = min_cut(0) + 1; x < max_cut(0); ++x)
    for (int y = min_cut(1) + 1; y < max_cut(1); ++y)
      for (int z = min_cut(2) + 1; z < max_cut(2); ++z)
      {
        // modified by czk
        double unknown_ = -2.0;
        int x_plus = x + 1;
        int x_redu = x - 1;
        int y_plus = y + 1;
        int y_redu = y - 1;
        int z_plus = z + 1;
        int z_redu = z - 1;
        // if(x > min_cut(0) && x < max_cut(0) && y > min_cut(1) && y < max_cut(1) && z > min_cut(2) && z < max_cut(2))
        // {
        Eigen::Vector3d pos;
        if (md_.occupancy_buffer_[toAddress(x, y, z)] < unknown_)
        { 
          // std::cout << "toAddress(x, y, z) = " << toAddress(x, y, z) << std::endl;
          // std::cout << "occupancy_buffer_[toAddress(x, y, z)] = " << md_.occupancy_buffer_[toAddress(x, y, z)] << std::endl;
          if (md_.occupancy_buffer_[toAddress(x_plus, y, z)] < unknown_ &&
            md_.occupancy_buffer_[toAddress(x_redu, y, z)] < unknown_ &&
            md_.occupancy_buffer_[toAddress(x, y_plus, z)] < unknown_ &&
            md_.occupancy_buffer_[toAddress(x, y_redu, z)] < unknown_ &&
            md_.occupancy_buffer_[toAddress(x, y, z_plus)] < unknown_ &&
            md_.occupancy_buffer_[toAddress(x, y, z_redu)] < unknown_)
              continue;
          else{
            indexToPos(Eigen::Vector3i(x, y, z), pos);
            pt.x = pos(0);
            pt.y = pos(1);
            pt.z = pos(2);
            cloud.push_back(pt);
          }
        }

          // std::cout << "free num: " << cloud.points.size() << std::endl;
          if (md_.occupancy_buffer_[toAddress(x, y, z)] < mp_.min_occupancy_log_)
            continue;

          // Eigen::Vector3d pos;
          indexToPos(Eigen::Vector3i(x, y, z), pos);
          // if (pos(2) > mp_.visualization_truncate_height_)
          //   continue;

          pt.x = pos(0);
          pt.y = pos(1);
          pt.z = pos(2);
          cloud.push_back(pt);
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;

  // std::cout << "cloud size: " << cloud.points.size() << std::endl;

  sensor_msgs::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  map_pub_.publish(cloud_msg);

  Eigen::Vector3d origin;
  Eigen::Vector3i origin_index = Eigen::Vector3i::Zero();
  posToIndex(md_.camera_pos_, origin_index);
  indexToPos(origin_index, origin);

  mapmsgs::mapodom msg;
  msg.header = cloud_msg.header;
  msg.Odometry.pose.pose.position.x = origin(0);
  msg.Odometry.pose.pose.position.y = origin(1);
  msg.Odometry.pose.pose.position.z = origin(2);
  msg.pointcloud = cloud_msg;
  mapodom_pub_.publish(msg);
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
        // if (pos(2) > mp_.visualization_truncate_height_)
        //   continue;

        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        cloud.push_back(pt);
      }

  // for (double x = 0; x <= 1; x = x+0.1)
  //   for (double y = -1; y <= 0;  y = y+1)
  //     for (double  z = 0; z <= 2;  z = z+0.1)
  //     {
  //       pt.x = x;
  //       pt.y = y;
  //       pt.z = z;
  //       cloud.push_back(pt);
  //     }
  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  cloud_msg.header.stamp = mapstamp;
  map_inf_pub_.publish(cloud_msg);

  // mapmsgs::mapodom msg;
  // msg.header = cloud_msg.header;
  // msg.Odometry = md_.cur_odom;
  // msg.pointcloud = cloud_msg;
  // mapodom_pub_.publish(msg);

  // ROS_INFO("pub map");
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

void GridMap::extrinsicCallback(const nav_msgs::OdometryConstPtr &odom)
{
  Eigen::Quaterniond cam2body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                     odom->pose.pose.orientation.x,
                                                     odom->pose.pose.orientation.y,
                                                     odom->pose.pose.orientation.z);
  Eigen::Matrix3d cam2body_r_m = cam2body_q.toRotationMatrix();
  md_.cam2body_.block<3, 3>(0, 0) = cam2body_r_m;
  md_.cam2body_(0, 3) = odom->pose.pose.position.x;
  md_.cam2body_(1, 3) = odom->pose.pose.position.y;
  md_.cam2body_(2, 3) = odom->pose.pose.position.z;
  md_.cam2body_(3, 3) = 1.0;
}

void GridMap::depthOdomCallback(const sensor_msgs::ImageConstPtr &img,
                                const nav_msgs::OdometryConstPtr &odom)
{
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
  md_.camera_r_m_ = cam_T.block<3, 3>(0, 0);

  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
  {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  md_.occ_need_update_ = true;
  md_.flag_use_depth_fusion = true;
}

