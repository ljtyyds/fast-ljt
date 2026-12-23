#include "gcopter/global_planning.h"


GlobalPlanner::GlobalPlanner(const Config &conf,
                             ros::NodeHandle &nh_)
                            : config(conf),
                            nh(nh_),
                            mapInitialized(false),
                            visualizer(nh)
{
    const Eigen::Vector3i xyz(std::ceil((config.mapBound[1] - config.mapBound[0]) / config.voxelWidth) + 2.0 * std::ceil(config.extandBoundaryDis / config.voxelWidth),
                              std::ceil((config.mapBound[3] - config.mapBound[2]) / config.voxelWidth) + 2.0 * std::ceil(config.extandBoundaryDis / config.voxelWidth),
                              std::ceil((config.mapBound[5] - config.mapBound[4]) / config.voxelWidth) + 2.0 * std::ceil(config.extandBoundaryDis / config.voxelWidth));

    offset_odom2pos = Eigen::Vector3d(std::ceil((config.mapBound[1] - config.mapBound[0]) / config.voxelWidth) * config.voxelWidth / 2.0 + std::ceil(config.extandBoundaryDis / config.voxelWidth) * config.voxelWidth,
                                      std::ceil((config.mapBound[3] - config.mapBound[2]) / config.voxelWidth) * config.voxelWidth / 2.0 + std::ceil(config.extandBoundaryDis / config.voxelWidth) * config.voxelWidth,
                                      std::ceil((config.mapBound[5] - config.mapBound[4]) / config.voxelWidth) * config.voxelWidth / 2.0 + std::ceil(config.extandBoundaryDis / config.voxelWidth) * config.voxelWidth
                                      );

    std::cout<<"xyz: "<<xyz.transpose()<<std::endl;
    Eigen::Vector3i origin_xyz((config.mapBound[1] - config.mapBound[0]) / config.voxelWidth,
                               (config.mapBound[3] - config.mapBound[2]) / config.voxelWidth,
                               (config.mapBound[5] - config.mapBound[4]) / config.voxelWidth);

    Eigen::Vector3d size_rrt((config.mapBound[1] - config.mapBound[0] + 2 * config.extandBoundaryDis), 
                                (config.mapBound[3] - config.mapBound[2] + 2 * config.extandBoundaryDis),
                               (config.mapBound[5] - config.mapBound[4]+ 2 * config.extandBoundaryDis) );

    std::cout<<"origin_xyz: "<<origin_xyz.transpose()<<std::endl;
    std::cout<<"offset_odom2pos: "<<offset_odom2pos.transpose()<<std::endl;

    const Eigen::Vector3d offset(config.mapBound[0], config.mapBound[2], config.mapBound[4]);
    Eigen::Vector3d offset_rrt(config.mapBound[0], config.mapBound[2], config.mapBound[4]);

    voxelMap = voxel_map::VoxelMap(xyz, offset, config.voxelWidth);
    voxelMapforQuery = voxel_map::VoxelMap(xyz, offset, config.voxelWidth);

    // mapSub = nh.subscribe(config.mapTopic, 1, &GlobalPlanner::mapCallBack, this,
    //                       ros::TransportHints().tcpNoDelay());

    mapOdomSub = nh.subscribe(config.mapOdomTopic, 1, &GlobalPlanner::mapOdomCallBack, this,
                          ros::TransportHints().tcpNoDelay());

    odomSub = nh.subscribe(config.odomTopic, 1, &GlobalPlanner::odomCallBack, this,
                          ros::TransportHints().tcpNoDelay());

    targetSub = nh.subscribe(config.targetTopic, 1, &GlobalPlanner::targetCallBack, this,
                             ros::TransportHints().tcpNoDelay());
    
    fromOdomTargetSub = nh.subscribe(config.fromOdomTargetTopic, 1, &GlobalPlanner::fromOdomTargetCallBack, this,
                             ros::TransportHints().tcpNoDelay());
    

    surfPub = nh.advertise<sensor_msgs::PointCloud2>("surface", 1);

    traj_pub_ = nh.advertise<gcopter::traj>("traj", 1);

    state_pub_ = nh.advertise<std_msgs::Int32>(config.stateTopic, 1);

    error_pub_ = nh.advertise<std_msgs::Int32>(config.errorTopic, 1);

    mainThreadTimer = nh.createTimer(ros::Duration(1.0 / config.loopRate), &GlobalPlanner::MainThreadCallBack, this);

    stateMachine = StateMachine::INIT;

    flag_escape_emergency_ = true;

    // RRT
      nh_.param("RRT_Star/steer_length", steer_length_, 0.0);
      nh_.param("RRT_Star/search_radius", search_radius_, 0.0);
      nh_.param("RRT_Star/search_time", search_time_, 0.0);
      nh_.param("RRT_Star/max_tree_node_nums", max_tree_node_nums_, 0);
      nh_.param("RRT_Star/use_informed_sampling", use_informed_sampling_, true);
      nh_.param("RRT_Star/use_GUILD_sampling", use_GUILD_sampling_, true);
      ROS_WARN_STREAM("[RRT*] param: steer_length: " << steer_length_);
      ROS_WARN_STREAM("[RRT*] param: search_radius: " << search_radius_);
      ROS_WARN_STREAM("[RRT*] param: search_time: " << search_time_);
      ROS_WARN_STREAM("[RRT*] param: max_tree_node_nums: " << max_tree_node_nums_);
      ROS_WARN_STREAM("[RRT*] param: use_informed_sampling: " << use_informed_sampling_);
      ROS_WARN_STREAM("[RRT*] param: use_GUILD_sampling: " << use_GUILD_sampling_);

      sampler_.setSamplingRange(offset_rrt, size_rrt);

      valid_tree_node_nums_ = 0;
      nodes_pool_.resize(max_tree_node_nums_);
      for (int i = 0; i < max_tree_node_nums_; ++i)
      {
        nodes_pool_[i] = new TreeNode;
      }


}


inline void GlobalPlanner::mapCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
    // if (!mapInitialized)
    // {

    // TODO
    // o(origin)
    // oc(origin)
    auto start = std::chrono::high_resolution_clock::now();

    size_t cur = 0;
    const size_t total = msg->data.size() / msg->point_step;
    float *fdata = (float *)(&msg->data[0]);

    voxelMap.renewVoxels();
    // Eigen::Vector3d pos();
    // voxelMap.setOrigin();

    
    for (size_t i = 0; i < total; i++)
    {
        cur = msg->point_step / sizeof(float) * i;

        if (std::isnan(fdata[cur + 0]) || std::isinf(fdata[cur + 0]) ||
            std::isnan(fdata[cur + 1]) || std::isinf(fdata[cur + 1]) ||
            std::isnan(fdata[cur + 2]) || std::isinf(fdata[cur + 2]))
        {
            continue;
        }
        voxelMap.setOccupied(Eigen::Vector3d(fdata[cur + 0],
                                             fdata[cur + 1],
                                             fdata[cur + 2]));
    }

    voxelMap.dilate(std::ceil(config.dilateRadius / voxelMap.getScale()));

    mapInitialized = true;

    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end - start;
    ROS_INFO("Map initialization took: %f seconds", elapsed.count());
    // }
}

inline void GlobalPlanner::mapOdomCallBack(const mapmsgs::mapodom::ConstPtr &msg){
    auto start = std::chrono::high_resolution_clock::now();

    size_t cur = 0;
    const size_t total = msg->pointcloud.data.size() / msg->pointcloud.point_step;
    float *fdata = (float *)(&msg->pointcloud.data[0]);

    // std::cout<<"total: "<<total<<std::endl;

    voxelMap.renewVoxels();
    voxelMapforQuery.renewVoxels();
    Eigen::Vector3d odom_pos(msg->Odometry.pose.pose.position.x, msg->Odometry.pose.pose.position.y, msg->Odometry.pose.pose.position.z);

    // std::cout<<"\n\n  odom_pos: "<<odom_pos.transpose()<<std::endl;
    
    voxelMap.setOrigin(odom_pos - offset_odom2pos);
    voxelMapforQuery.setOrigin(odom_pos - offset_odom2pos);

    // std::cout<<"origin: "<<(odom_pos - offset_odom2pos).transpose()<<std::endl;

    // std::cout<<"map_infomation: "<<std::endl;
    // std::cout<<"origin: "<<voxelMap.getOrigin().transpose()<<std::endl;
    // std::cout<<"corner: "<<voxelMap.getCorner().transpose()<<std::endl;
    // std::cout<<"scale: "<<voxelMap.getScale()<<std::endl;

    for (size_t i = 0; i < total; i++)
    {
        cur = msg->pointcloud.point_step / sizeof(float) * i;

        if (std::isnan(fdata[cur + 0]) || std::isinf(fdata[cur + 0]) ||
            std::isnan(fdata[cur + 1]) || std::isinf(fdata[cur + 1]) ||
            std::isnan(fdata[cur + 2]) || std::isinf(fdata[cur + 2]))
        {
            continue;
        }
        voxelMap.setOccupied(Eigen::Vector3d(fdata[cur + 0],
                                             fdata[cur + 1],
                                             fdata[cur + 2]));
        voxelMapforQuery.setOccupied(Eigen::Vector3d(fdata[cur + 0],
                                             fdata[cur + 1],
                                             fdata[cur + 2]));
    }

    voxelMap.dilate(std::ceil(config.dilateRadius / voxelMap.getScale()));
    voxelMapforQuery.dilate(std::ceil((config.dilateRadius - config.voxelWidth) / voxelMap.getScale()));

    curMapId ++;

    mapInitialized = true;

    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end - start;
    // ROS_INFO("mapOdomCallBack initialization took: %f seconds", elapsed.count());

    // voxelMap.printMapState();

    // 可视化
    std::vector<Eigen::Vector3d> surf_points;
    voxelMap.getSurf(surf_points);
    pcl::PointCloud<pcl::PointXYZ> surfPCL;
    for (const Eigen::Vector3d &point : surf_points)
    {
        surfPCL.push_back(pcl::PointXYZ(point(0), point(1), point(2)));
    }
    // std::cout<<"surf_points: "<<surf_points.size()<<std::endl;
    sensor_msgs::PointCloud2 surfMsg;
    pcl::toROSMsg(surfPCL, surfMsg);
    surfMsg.header.frame_id = "world";
    surfPub.publish(surfMsg);

    return;
}

inline void GlobalPlanner::odomCallBack(const nav_msgs::Odometry::ConstPtr &msg)
{
    curOdom = Eigen::Vector4d(msg->pose.pose.position.x,
                              msg->pose.pose.position.y,
                              msg->pose.pose.position.z,
                              tf::getYaw(msg->pose.pose.orientation));
    curQuat = Eigen::Quaterniond(msg->pose.pose.orientation.w,
                                 msg->pose.pose.orientation.x,
                                 msg->pose.pose.orientation.y,
                                 msg->pose.pose.orientation.z);

    curVel = Eigen::Vector3d(msg->twist.twist.linear.x,
                             msg->twist.twist.linear.y,
                             msg->twist.twist.linear.z);

    curOmg = Eigen::Vector3d(msg->twist.twist.angular.x,
                             msg->twist.twist.angular.y,
                             msg->twist.twist.angular.z);

    haveCurOdom = true;
    return;
}
inline Eigen::Vector3d GlobalPlanner::steer(const Eigen::Vector3d &nearest_node_p, const Eigen::Vector3d &rand_node_p, double len)
    {
      Eigen::Vector3d diff_vec = rand_node_p - nearest_node_p;
      double dist = diff_vec.norm();
      if (diff_vec.norm() <= len)
        return rand_node_p;
      else
        return nearest_node_p + diff_vec * len / dist;
    }

inline double GlobalPlanner::calDist(const Eigen::Vector3d &p1, const Eigen::Vector3d &p2)
    {
      return (p1 - p2).norm();
    }

inline RRTNode3DPtr GlobalPlanner::addTreeNode(RRTNode3DPtr &parent, const Eigen::Vector3d &state,
                             const double &cost_from_start, const double &cost_from_parent)
    {
      RRTNode3DPtr new_node_ptr = nodes_pool_[valid_tree_node_nums_];
      valid_tree_node_nums_++;
      new_node_ptr->parent = parent;
      parent->children.push_back(new_node_ptr);
      new_node_ptr->x = state;
      new_node_ptr->cost_from_start = cost_from_start;
      new_node_ptr->cost_from_parent = cost_from_parent;
      return new_node_ptr;
    }
inline void GlobalPlanner::changeNodeParent(RRTNode3DPtr &node, RRTNode3DPtr &parent, const double &cost_from_parent)
    {
      if (node->parent)
        node->parent->children.remove(node); // DON'T FORGET THIS, remove it form its parent's children list
      node->parent = parent;
      node->cost_from_parent = cost_from_parent;
      node->cost_from_start = parent->cost_from_start + cost_from_parent;
      parent->children.push_back(node);

      // for all its descedants, change the cost_from_start and tau_from_start;
      RRTNode3DPtr descendant(node);
      std::queue<RRTNode3DPtr> Q;
      Q.push(descendant);
      while (!Q.empty())
      {
        descendant = Q.front();
        Q.pop();
        for (const auto &leafptr : descendant->children)
        {
          leafptr->cost_from_start = leafptr->cost_from_parent + descendant->cost_from_start;
          Q.push(leafptr);
        }
      }
    }

  inline  void GlobalPlanner::fillPath(const RRTNode3DPtr &n, std::vector<Eigen::Vector3d> &path)
    {
      path.clear();
      RRTNode3DPtr node_ptr = n;
      while (node_ptr->parent)
      {
        path.push_back(node_ptr->x);
        node_ptr = node_ptr->parent;
      }
      path.push_back(start_node_->x);
      std::reverse(std::begin(path), std::end(path));
    }
  
  inline  void GlobalPlanner::sampleWholeTree(const RRTNode3DPtr &root, std::vector<Eigen::Vector3d> &vertice, std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> &edges)
    {
      if (root == nullptr)
        return;

      // whatever dfs or bfs
      RRTNode3DPtr node = root;
      std::queue<RRTNode3DPtr> Q;
      Q.push(node);
      while (!Q.empty())
      {
        node = Q.front();
        Q.pop();
        for (const auto &leafptr : node->children)
        {
          vertice.push_back(leafptr->x);
          edges.emplace_back(std::make_pair(node->x, leafptr->x));
          Q.push(leafptr);
        }
      }
    }
inline bool GlobalPlanner::planPath_rrtStar(const Eigen::Vector3d &s,
                           const Eigen::Vector3d &g,
                          //  const Eigen::Vector3d &lb,
                          //  const Eigen::Vector3d &hb,
                           const voxel_map::VoxelMap *mapPtr
                          //  const double &timeout,
                          //  std::vector<Eigen::Vector3d> &p,
                          )
    {
      double resolution_ = 1/config.voxelWidth;
      // reset
      final_path_.clear();
      path_list_.clear();
      solution_cost_time_pair_list_.clear();
      for (int i = 0; i < valid_tree_node_nums_; i++)
      {
        nodes_pool_[i]->parent = nullptr;
        nodes_pool_[i]->children.clear();
      }
      valid_tree_node_nums_ = 0;

      //check start and goal
      if (mapPtr->query(s))
      {
        ROS_ERROR("[RRT*]: Start pos collide or out of bound");
        return false;
      }
      if (mapPtr->query(g))
      {
        ROS_ERROR("[RRT*]: Goal pos collide or out of bound");
        return false;
      }

      /* construct start and goal nodes */
      start_node_ = nodes_pool_[1];
      start_node_->x = s;
      start_node_->cost_from_start = 0.0;
      goal_node_ = nodes_pool_[0];
      goal_node_->x = g;
      goal_node_->cost_from_start = DBL_MAX; // important
      valid_tree_node_nums_ = 2;             // put start and goal in tree

      ROS_INFO("[RRT*]: RRT starts planning a path");
      sampler_.reset(); // !important

      ros::Time rrt_start_time = ros::Time::now();
      bool goal_found = false;
      double c_square = (g - s).squaredNorm() / 4.0;

      /* kd tree init */
      kdtree *kd_tree = kd_create(3);
      // Add start and goal nodx_randes to kd tree
      kd_insert3(kd_tree, start_node_->x[0], start_node_->x[1], start_node_->x[2], start_node_);

      /* main loop */
      int idx = 0;
      for (idx = 0; (ros::Time::now() - rrt_start_time).toSec() < search_time_ && valid_tree_node_nums_ < max_tree_node_nums_; ++idx)
      {
        /* biased random sampling */
        Eigen::Vector3d x_rand;
        sampler_.samplingOnce(x_rand);
        // samplingOnce(x_rand);
        Eigen::Vector3d position(x_rand[0],
                                 x_rand[1],
                                 x_rand[2]);
        x_rand += s;
        if (mapPtr->query(x_rand))
        {
          // std::cout<<"x_rand: "<<x_rand.transpose()<<std::endl;
          // ROS_WARN("sampled point collide");
          continue;
        }

        struct kdres *p_nearest = kd_nearest3(kd_tree, x_rand[0], x_rand[1], x_rand[2]);
        if (p_nearest == nullptr)
        {
          ROS_ERROR("nearest query error");
          continue;
        }
        RRTNode3DPtr nearest_node = (RRTNode3DPtr)kd_res_item_data(p_nearest);
        kd_res_free(p_nearest);

        Eigen::Vector3d x_new = steer(nearest_node->x, x_rand, steer_length_);
        // ROS_WARN("isSegmentValid1 begin~");
        if (!mapPtr->isSegmentValid(nearest_node->x, x_new))
        {
          continue;
        }
        // ROS_WARN("isSegmentValid1 Pass~");

        /* 1. find parent */
        /* kd_tree bounds search for parent */
        Neighbour neighbour_nodes;
        neighbour_nodes.nearing_nodes.reserve(50);
        neighbour_nodes.center = x_new;
        struct kdres *nbr_set;
        nbr_set = kd_nearest_range3(kd_tree, x_new[0], x_new[1], x_new[2], search_radius_);
        if (nbr_set == nullptr)
        {
          ROS_ERROR("bkwd kd range query error");
          break;
        }
        while (!kd_res_end(nbr_set))
        {
          RRTNode3DPtr curr_node = (RRTNode3DPtr)kd_res_item_data(nbr_set);
          neighbour_nodes.nearing_nodes.emplace_back(curr_node, false, false);
          // store range query result so that we dont need to query again for rewire;
          kd_res_next(nbr_set); // go to next in kd tree range query result
        }
        kd_res_free(nbr_set); // reset kd tree range query

        /* choose parent from kd tree range query result*/
        double dist2nearest = calDist(nearest_node->x, x_new);
        double min_dist_from_start(nearest_node->cost_from_start + dist2nearest);
        double cost_from_p(dist2nearest);
        RRTNode3DPtr min_node(nearest_node); // set the nearest_node as the default parent
        // TODO sort by potential cost-from-start
        for (auto &curr_node : neighbour_nodes.nearing_nodes)
        {
          if (curr_node.node_ptr == nearest_node) // the nearest_node already calculated and checked collision free
          {
            continue;
          }

          // check potential first, then check edge collision
          double curr_dist = calDist(curr_node.node_ptr->x, x_new);
          double potential_dist_from_start = curr_node.node_ptr->cost_from_start + curr_dist;
          if (min_dist_from_start > potential_dist_from_start)
          {
            bool connected = mapPtr->isSegmentValid(curr_node.node_ptr->x, x_new);
            curr_node.is_checked = true;
            if (connected)
            {
              // ROS_WARN("isSegmentValid2 Pass~");
              curr_node.is_valid = true;
              cost_from_p = curr_dist;
              min_dist_from_start = potential_dist_from_start;
              min_node = curr_node.node_ptr;
            }
          }
        }

        /* parent found within radius, then add a node to rrt and kd_tree */
        // sample-rejection
        double dist_to_goal = calDist(x_new, goal_node_->x);
        // if (min_dist_from_start + dist_to_goal >= goal_node_->cost_from_start)
        // {
        //   // ROS_WARN("parent found but sample rejected");
        //   continue;
        // }

        /* 1.1 add the randomly sampled node to rrt_tree */
        RRTNode3DPtr new_node(nullptr);
        new_node = addTreeNode(min_node, x_new, min_dist_from_start, cost_from_p);

        /* 1.2 add the randomly sampled node to kd_tree */
        kd_insert3(kd_tree, x_new[0], x_new[1], x_new[2], new_node);
        // end of find parent

        /* 2. try to connect to goal if possible */
        if (dist_to_goal <= search_radius_)
        {
          bool is_connected2goal = mapPtr->isSegmentValid(x_new, goal_node_->x);
          // this test can be omitted if sample-rejction is applied
          bool is_better_path = goal_node_->cost_from_start > dist_to_goal + new_node->cost_from_start;
          if (is_connected2goal && is_better_path)
          {
            // ROS_WARN("isSegmentValid3 Pass~");
            if (!goal_found)
            {
              first_path_use_time_ = (ros::Time::now() - rrt_start_time).toSec();
            }
            goal_found = true;
            changeNodeParent(goal_node_, new_node, dist_to_goal);
            std::vector<Eigen::Vector3d> curr_best_path;
            fillPath(goal_node_, curr_best_path);
            path_list_.emplace_back(curr_best_path);
            solution_cost_time_pair_list_.emplace_back(goal_node_->cost_from_start, (ros::Time::now() - rrt_start_time).toSec());
            // vis_ptr_->visualize_path(curr_best_path, "rrt_star_final_path");
            // vis_ptr_->visualize_pointcloud(curr_best_path, "rrt_star_final_wpts");
            // if (use_informed_sampling_)
            // {
            //   scale_[0] = goal_node_->cost_from_start / 2.0;
            //   scale_[1] = sqrt(scale_[0] * scale_[0] - c_square);
            //   scale_[2] = scale_[1];
            //   sampler_.setInformedSacling(scale_);
            //   std::vector<visualization::ELLIPSOID> ellps;
            //   ellps.emplace_back(trans_, scale_, rot_);
            //   vis_ptr_->visualize_ellipsoids(ellps, "informed_set", visualization::yellow, 0.2);
            // }
            // else if (use_GUILD_sampling_)
            // {
            //   RRTNode3DPtr beacon_node = beaconSelect();
            //   calInformedSet(beacon_node->cost_from_start, start_node_->x, beacon_node->x, scale1_, trans1_, rot1_);
            //   calInformedSet(goal_node_->cost_from_start - beacon_node->cost_from_start, beacon_node->x, goal_node_->x, scale2_, trans2_, rot2_);
            //   sampler_.setGUILDInformed(scale1_, trans1_, rot1_, scale2_, trans2_, rot2_);
            //   std::vector<visualization::ELLIPSOID> ellps;
            //   ellps.emplace_back(trans1_, scale1_, rot1_);
            //   ellps.emplace_back(trans2_, scale2_, rot2_);
            //   vis_ptr_->visualize_ellipsoids(ellps, "local_set", visualization::green, 0.2);
            // }
          }
        }

        /* 3.rewire */
        for (auto &curr_node : neighbour_nodes.nearing_nodes)
        {
          // new_node->x = x_new
          double dist_to_potential_child = calDist(new_node->x, curr_node.node_ptr->x);
          bool not_consistent = new_node->cost_from_start + dist_to_potential_child < curr_node.node_ptr->cost_from_start ? 1 : 0;
          bool promising = new_node->cost_from_start + dist_to_potential_child + calDist(curr_node.node_ptr->x, goal_node_->x) < goal_node_->cost_from_start ? 1 : 0;
          if (not_consistent && promising)
          {
            bool connected(false);
            if (curr_node.is_checked)
              connected = curr_node.is_valid;
            else
              connected = mapPtr->isSegmentValid(new_node->x, curr_node.node_ptr->x);

            // If we can get to a node via the sampled_node faster than via it's existing parent then change the parent
            if (connected)
            {
              // ROS_WARN("isSegmentValid4 Pass~");
              double best_cost_before_rewire = goal_node_->cost_from_start;
              changeNodeParent(curr_node.node_ptr, new_node, dist_to_potential_child);
              if (best_cost_before_rewire > goal_node_->cost_from_start)
              {
                std::vector<Eigen::Vector3d> curr_best_path;
                fillPath(goal_node_, curr_best_path);
                path_list_.emplace_back(curr_best_path);
                solution_cost_time_pair_list_.emplace_back(goal_node_->cost_from_start, (ros::Time::now() - rrt_start_time).toSec());
                // vis_ptr_->visualize_path(curr_best_path, "rrt_star_final_path");
                // vis_ptr_->visualize_pointcloud(curr_best_path, "rrt_star_final_wpts");
                // if (use_informed_sampling_)
                // {
                //   scale_[0] = goal_node_->cost_from_start / 2.0;
                //   scale_[1] = sqrt(scale_[0] * scale_[0] - c_square);
                //   scale_[2] = scale_[1];
                //   sampler_.setInformedSacling(scale_);
                //   std::vector<visualization::ELLIPSOID> ellps;
                //   ellps.emplace_back(trans_, scale_, rot_);
                //   vis_ptr_->visualize_ellipsoids(ellps, "informed_set", visualization::yellow, 0.2);
                // }
                // else if (use_GUILD_sampling_)
                // {
                //   RRTNode3DPtr beacon_node = beaconSelect();
                //   calInformedSet(beacon_node->cost_from_start, start_node_->x, beacon_node->x, scale1_, trans1_, rot1_);
                //   calInformedSet(goal_node_->cost_from_start - beacon_node->cost_from_start, beacon_node->x, goal_node_->x, scale2_, trans2_, rot2_);
                //   sampler_.setGUILDInformed(scale1_, trans1_, rot1_, scale2_, trans2_, rot2_);
                //   std::vector<visualization::ELLIPSOID> ellps;
                //   ellps.emplace_back(trans1_, scale1_, rot1_);
                //   ellps.emplace_back(trans2_, scale2_, rot2_);
                //   vis_ptr_->visualize_ellipsoids(ellps, "local_set", visualization::green, 0.2);
                // }
              }
            }
          }
          /* go to the next entry */
        }
        /* end of rewire */
      }
      /* end of sample once */

      std::vector<Eigen::Vector3d> vertice;
      std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> edges;
      sampleWholeTree(start_node_, vertice, edges);
      // std::vector<visualization::BALL> balls;
      // balls.reserve(vertice.size());
      // visualization::BALL node_p;
      // node_p.radius = 0.2;
      // for (size_t i = 0; i < vertice.size(); ++i)
      // {
      //   node_p.center = vertice[i];
      //   balls.push_back(node_p);
      // }
      // vis_ptr_->visualize_balls(balls, "tree_vertice", visualization::Color::blue, 1.0);
      // vis_ptr_->visualize_pairline(edges, "tree_edges", visualization::Color::green, 0.1);

      if (goal_found)
      {
        final_path_use_time_ = (ros::Time::now() - rrt_start_time).toSec();
        fillPath(goal_node_, final_path_);
        ROS_INFO_STREAM("[RRT*]: first_path_use_time: " << first_path_use_time_ << ", length: " << solution_cost_time_pair_list_.front().first);
      }
      else if (valid_tree_node_nums_ == max_tree_node_nums_)
      {
        ROS_ERROR_STREAM("[RRT*]: NOT CONNECTED TO GOAL after " << max_tree_node_nums_ << " nodes added to rrt-tree");
      }
      else
      {
        ROS_ERROR_STREAM("[RRT*]: NOT CONNECTED TO GOAL after " << (ros::Time::now() - rrt_start_time).toSec() << " seconds");
      }
      return goal_found;
    }

inline bool GlobalPlanner::plan()
{
    // std::vector<Eigen::Vector3d> route;
    
    // bool front_result = sfc_gen::planPath<voxel_map::VoxelMap>(plan_start_state_XYZYaw_.head(3),
    //                                         goalState.head(3),
    //                                         voxelMap.getOrigin(),
    //                                         voxelMap.getCorner(),
    //                                         &voxelMap, config.timeoutRRT,
    //                                         route);
    if (&(this->voxelMap) == nullptr) {
    std::cerr << "Error: mapPtr is null!" << std::endl;
    return false;
    }


    bool front_result_rrt_star = GlobalPlanner::planPath_rrtStar(plan_start_state_XYZYaw_.head(3),
                                            goalState.head(3),
                                            &voxelMap
                                            );
    route = final_path_;
    std::cout<<"final_path.size: "<<final_path_.size()<<std::endl;
    if (route.size()==2)
    {
        ROS_ERROR("2222222222222222222222222222222222");
        // exit(1);
    }
    if(!front_result_rrt_star){
        std::cout<<"PLANPATH FAIL!!"<<std::endl;
        return false;
    }
    
    std::cout<<"plan_start_state_XYZYaw_: "<<plan_start_state_XYZYaw_.head(3).transpose()<<std::endl;
    std::cout<<"plan_start_state_XYZYaw_: "<<plan_start_state_XYZYaw_[3]<<std::endl;
    std::cout<<"plan_start_state_XYZYaw_: "<<plan_start_state_XYZYaw_.transpose()<<std::endl;
    std::cout<<"goalState: "<<goalState.transpose()<<std::endl;
    std::cout<<"route of planPath: ";
    for(auto pt:route)
        std::cout<<pt.transpose()<<std::endl;                                      

    std::vector<Eigen::MatrixX4d> hPolys;
    std::vector<Eigen::Vector3d> pc;
    voxelMap.getSurf(pc);
    
    sfc_gen::convexCover(route,
                         pc,
                         voxelMap.getOrigin(),
                         voxelMap.getCorner(),
                         2.0,
                         1.0,
                         hPolys);
    if(hPolys.size() == 0)
    {
      ROS_ERROR("hPolys.size() == 0, plan failed!");
      return false;
    }
    sfc_gen::shortCut(hPolys);

    std::cout<<"route of shortCut: \n";
    for(auto pt:route)
        std::cout<<pt.transpose()<<std::endl;

    if (route.size() > 1){
        visualizer.visualizePolytope(hPolys);
        
        // Eigen::Matrix3d iniState;
        // Eigen::Matrix3d finState;
        // iniState << route.front(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero();
        // finState << route.back(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero();
        
        Eigen::Matrix<double, 4, 3> headState;
        Eigen::Matrix<double, 4, 3> finalState;   
        finalState.setZero();
        headState.col(0) = plan_start_state_XYZYaw_;
        headState.col(1) = plan_start_state_V_;
        headState.col(2) = plan_start_state_A_;
        
        finalState.col(0) = goalState;
        
        gcopter::GCOPTER_PolytopeSFC gcopter;
        
        // magnitudeBounds = [v_max, omg_max, theta_max, thrust_min, thrust_max]^T
        // penaltyWeights = [pos_weight, vel_weight, omg_weight, theta_weight, thrust_weight]^T
        // physicalParams = [vehicle_mass, gravitational_acceleration, horitonral_drag_coeff,
        //                   vertical_drag_coeff, parasitic_drag_coeff, speed_smooth_factor]^T
        // initialize some constraint parameters
        Eigen::VectorXd magnitudeBounds(5);
        Eigen::VectorXd penaltyWeights(6);
        Eigen::VectorXd physicalParams(6);
        magnitudeBounds(0) = config.maxVelMag;
        magnitudeBounds(1) = config.maxBdrMag;
        magnitudeBounds(2) = config.maxTiltAngle;
        magnitudeBounds(3) = config.minThrust;
        magnitudeBounds(4) = config.maxThrust;
        penaltyWeights(0) = (config.chiVec)[0];
        penaltyWeights(1) = (config.chiVec)[1];
        penaltyWeights(2) = (config.chiVec)[2];
        penaltyWeights(3) = (config.chiVec)[3];
        penaltyWeights(4) = (config.chiVec)[4];
        penaltyWeights(5) = (config.chiVec)[5];
        physicalParams(0) = config.vehicleMass;
        physicalParams(1) = config.gravAcc;
        physicalParams(2) = config.horizDrag;
        physicalParams(3) = config.vertDrag;
        physicalParams(4) = config.parasDrag;
        physicalParams(5) = config.speedEps;
        const int quadratureRes = config.integralIntervs;
        
        traj.clear();
        
        if (!gcopter.setup(config.weightT,
                            headState, finalState,
                            hPolys, INFINITY,
                            config.smoothingEps,
                            quadratureRes,
                            magnitudeBounds,
                            penaltyWeights,
                            physicalParams,
                            config.energyWeights))
        {
            return false;
        }

        if (std::isinf(gcopter.optimize(traj, config.relCostTol)))
        {
            return false;
        }
        
        if (traj.getPieceNum() > 0)
        {
            trajStamp = ros::Time::now().toSec();
            visualizer.visualize(traj, route);
            return true;
        }
    }
    
    return false;
}

inline void GlobalPlanner::targetCallBack(const geometry_msgs::PoseStamped::ConstPtr &msg)
{
    if (!mapInitialized) return;
    ROS_INFO_STREAM("map inited start plan");

    goalState << msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, tf::getYaw(msg->pose.orientation);

    if(!voxelMap.isInMap(goalState.head(3))){
        ROS_WARN("goal state is not in the map!");
        goalState.head(3) = voxelMap.getRayIntersectsCube(curOdom.head(3), goalState.head(3));
        goalState.head(3) -= (goalState - curOdom).head(3).normalized() * config.extandBoundaryDis / 2.0;
        goalState(3) = atan2(goalState(1) - curOdom(1), goalState(0) - curOdom(0));
    }
    ROS_INFO_STREAM("goal state: " << goalState.transpose());

    // Eigen::Vector3d goal_pos = goalState.head(3);
    // if(voxelMap.query(goal_pos))
    // {
    //     std::cout << "Current goal occupied, force return!!!" << std::endl;
    //     return;
    // }
    
    // exit(0);
    // if(stateMachine == StateMachine::REPLAN || stateMachine == StateMachine::ERROR_REPLAN){
    //     changeFSMExecState(StateMachine::CHANGING_GOAL, "GOAL");
    // }

    haveGoalState = true;
}


inline void GlobalPlanner::fromOdomTargetCallBack(const geometry_msgs::PoseStamped::ConstPtr &msg)
{

    if (!mapInitialized) return;

    goalState << msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, tf::getYaw(msg->pose.orientation);

    if(!voxelMap.isInMap(goalState.head(3))){
        ROS_WARN("goal state is not in the map!");
        goalState.head(3) = voxelMap.getRayIntersectsCube(curOdom.head(3), goalState.head(3));
        goalState.head(3) -= (goalState - curOdom).head(3).normalized() * config.extandBoundaryDis / 2.0;
        goalState(3) = atan2(goalState(1) - curOdom(1), goalState(0) - curOdom(0));
    }

    ROS_INFO_STREAM("fromOdomTarget goal state: " << goalState.transpose());

    // Eigen::Vector3d goal_pos = goalState.head(3);
    // if(voxelMap.query(goal_pos))
    // {
    //     std::cout << "Current goal occupied, force return!!!" << std::endl;
    //     return;
    // }
    haveGoalState = true;

    requested_state = StateMachine::ODOMPLANNING;
    request_state_change = true;
}

inline void GlobalPlanner::printStateMachine(){
  if(stateMachine == INIT) ROS_INFO("state_machine_ == INIT");
  if(stateMachine == IDLE) ROS_INFO("state_machine_ == IDLE");
  if(stateMachine == PLANNING) ROS_INFO("state_machine_ == PLANNING");
  if(stateMachine == ODOMPLANNING) ROS_INFO("state_machine_ == ODOMPLANNING");
  if(stateMachine == CHANGING_GOAL) ROS_INFO("state_machine_ == CHANGING_GOAL");
  if(stateMachine == REPLAN) ROS_INFO("state_machine_ == REPLAN");
  if(stateMachine == ERROR_REPLAN) ROS_INFO("state_machine_ == ERROR_REPLAN");
  if(stateMachine == EMERGENCY_STOP) ROS_INFO("state_machine_ == EMERGENCY_STOP");
}

inline void GlobalPlanner::pubStateMachine(){
  std_msgs::Int32 state;
  state.data = stateMachine;
  state_pub_.publish(state);
}

inline void GlobalPlanner::pubErrorState(int error_code){
  std_msgs::Int32 state;
  state.data = error_code;
  error_pub_.publish(state);
}

inline void GlobalPlanner::changeFSMExecState(StateMachine new_state, string pos_call)
{

    static string state_str[8] = {"INIT", "IDLE", "PLANNING", "ODOMPLANNING", "CHANGING_GOAL", "REPLAN", "ERROR_REPLAN", "EMERGENCY_STOP"};
    int pre_s = int(stateMachine);
    if(stateMachine != new_state){
        stateMachine = new_state;
        cout << "[" + pos_call + "]"
            "From " + state_str[pre_s] + " To " + state_str[int(new_state)] << endl;
    }
}

inline void GlobalPlanner::process(const Trajectory<5, 4> &traj, const ros::Time &traj_start_time)
{
    gcopter::traj traj_msg;
    traj_msg.header.frame_id = "world";
    traj_msg.header.stamp = ros::Time::now();
    traj_msg.traj_start_time = traj_start_time;
    
    Eigen::MatrixXd states = traj.getPositions();
    int traj_num = states.cols() - 1;
    double traj_time = traj.getTotalDuration();
    Eigen::Vector4d start_v = traj.getVel(0.0);
    Eigen::Vector4d start_a = traj.getAcc(0.0);

    Eigen::Vector4d final_v = traj.getVel(traj_time);
    Eigen::Vector4d final_a = traj.getAcc(traj_time);

    for(int i = 0; i < 4; i++){
        traj_msg.init_p.push_back(states.col(0)[i]);
        traj_msg.init_v.push_back(start_v[i]);
        traj_msg.init_a.push_back(start_a[i]);
    
        traj_msg.tail_p.push_back(states.col(traj_num)[i]);
        traj_msg.tail_v.push_back(final_v[i]);
        traj_msg.tail_a.push_back(final_a[i]);
    }

    for(int i = 0; i < traj_num - 1; i++){
        traj_msg.innerpoints.push_back(states.col(i+1)[0]);
        traj_msg.innerpoints.push_back(states.col(i+1)[1]);
        traj_msg.innerpoints.push_back(states.col(i+1)[2]);
        traj_msg.innerpoints.push_back(states.col(i+1)[3]);
    }

    Eigen::VectorXd traj_times = traj.getDurations();
    for(int i = 0; i < traj_num; i++){
        traj_msg.t_pts.push_back(traj_times[i]);
    }

    traj_pub_.publish(traj_msg);
}

inline void GlobalPlanner::publishStopTrajectory(const Eigen::Vector4d &curr_pos, const ros::Time &stop_start_time, double stop_duration)
{
    gcopter::traj traj_msg;
    traj_msg.header.frame_id = "world";
    traj_msg.header.stamp = ros::Time::now();
    traj_msg.traj_start_time = stop_start_time;

    for (int i = 0; i < 4; ++i) {
        double val = curr_pos[i];
        traj_msg.init_p.push_back(val);
        traj_msg.init_v.push_back(0.0);
        traj_msg.init_a.push_back(0.0);

        traj_msg.tail_p.push_back(val);
        traj_msg.tail_v.push_back(0.0);
        traj_msg.tail_a.push_back(0.0);
    }

    traj_msg.innerpoints.clear();

    traj_msg.t_pts.push_back(stop_duration);

    traj_pub_.publish(traj_msg);
}

inline void GlobalPlanner::trajCollisionCheck(const Trajectory<5, 4> &traj, const double &t_cur)
{
    double T = 0.01;
    double t_total = traj.getTotalDuration();
    for (double t = t_cur; t < std::min(t_total, t_cur + config.trajCheckTime); t += T)
    {
        Eigen::Vector3d X = traj.getPos(t).head(3);
        // std::cout << "X: " << X[0] << " " << X[1] << " " << X[2] << std::endl;
        if(voxelMapforQuery.query(X))
        {
            ROS_WARN("Checked Trajectory Collision in %f seconds. Emergency Stop!", t - t_cur);
            changeFSMExecState(StateMachine::EMERGENCY_STOP, "TRAJ_ERROR");
            break;
        }
    }
}

inline void GlobalPlanner::MainThreadCallBack(const ros::TimerEvent& event){
    double current = ros::Time::now().toSec();
    double t_cur = current - plan_start_time_;
    // ROS_WARN("plan_start: %f, t_cur: %f, t_total: %f", plan_start_time_, t_cur, traj.getTotalDuration());
    if(traj.getPieceNum() > 0 && t_cur < traj.getTotalDuration())
    {
      // ROS_WARN("Enter trajCollisionCheck");
      trajCollisionCheck(traj, t_cur);
    }
    if (request_state_change) {
      changeFSMExecState(requested_state, "FSM_REQ");
      request_state_change = false;
    }

    pubStateMachine();
    current = ros::Time::now().toSec();
    switch(stateMachine)
    {
      case StateMachine::INIT:
      {
        if(!haveCurOdom){
          return;
        }
        else{
          changeFSMExecState(StateMachine::IDLE, "FSM");
          return;
        }
        // break;
      }

      case StateMachine::IDLE:
      {
        if(!haveGoalState){
          return;
        }
        else{
          changeFSMExecState(StateMachine::PLANNING, "FSM");
          return;
        }
        // break;
      }

      case StateMachine::PLANNING:
      case StateMachine::ODOMPLANNING:
      {
        plan_start_time_ = -1;
        predicted_traj_start_time_ = -1;
        plan_start_state_XYZYaw_ = curOdom;
        plan_start_state_V_ = Eigen::Vector4d::Zero();
        plan_start_state_V_.head(3) = curVel;
        plan_start_state_A_ = Eigen::Vector4d::Zero();

        Eigen::Vector3d cur_pos = curOdom.head(3);
        if(voxelMap.query(cur_pos))
        {
            pubErrorState(1);
            std::cout << "Current odom occupied, force return!!!" << std::endl;
            changeFSMExecState(StateMachine::IDLE, "FSM");
            haveGoalState = false;
            return;
        }
        Eigen::Vector3d goal_pos = goalState.head(3);
        if(voxelMap.query(goal_pos))
        {
            pubErrorState(2);
            std::cout << "Current goal occupied, force return!!!" << std::endl;
            changeFSMExecState(StateMachine::IDLE, "FSM");
            haveGoalState = false;
            return;
        }
        pubErrorState(0);
        break;
      }

      case StateMachine::CHANGING_GOAL:
      case StateMachine::REPLAN:
      case StateMachine::ERROR_REPLAN:
      {
        if(planMapId == curMapId) return;
        predicted_traj_start_time_ = current + config.maxReplanTime - plan_start_time_;
        get_the_predicted_state(predicted_traj_start_time_, plan_start_state_XYZYaw_, plan_start_state_V_, plan_start_state_A_);
        if((plan_start_state_XYZYaw_.head(3) - goalState.head(3)).norm() < config.goalTol){
          changeFSMExecState(StateMachine::IDLE, "FSM");
          haveGoalState = false;
          return;
        }

        Eigen::Vector3d goal_pos = goalState.head(3);
        if(voxelMap.query(goal_pos))
        {
            pubErrorState(2);
            std::cout << "Current goal occupied, EMERGENCY STOP!!!" << std::endl;
            changeFSMExecState(StateMachine::EMERGENCY_STOP, "FSM");
            haveGoalState = false;
            return;
        }
        pubErrorState(0);
        changeFSMExecState(StateMachine::REPLAN, "FSM");
        break;
      }
        
      case StateMachine::EMERGENCY_STOP:
      {
        if (flag_escape_emergency_) // Avoiding repeated calls
        {
          ros::Time cur_time = ros::Time::now();
          publishStopTrajectory(curOdom, cur_time, 2.0);
          traj.clear();
        }
        else
        {
          if (curVel.norm() < 0.1)
            changeFSMExecState(StateMachine::ODOMPLANNING, "FSM");
        }

        flag_escape_emergency_ = false;
        return;
        // break;
      }
  }

  ROS_INFO("\033[32;40m \n\n\n\n\n-------------------------------------start new plan------------------------------------------ \033[0m");

  visualizer.finalnodePub(plan_start_state_XYZYaw_, goalState);
  ROS_INFO("init_state_: %.10f  %.10f  %.10f  %.10f", plan_start_state_XYZYaw_(0), plan_start_state_XYZYaw_(1), plan_start_state_XYZYaw_(2), plan_start_state_XYZYaw_(3));
  ROS_INFO("goal_state_: %.10f  %.10f  %.10f  %.10f", goalState(0), goalState(1), goalState(2), goalState(3));

  std::cout<<"plan_start_state_V_: "<<plan_start_state_V_.transpose()<<std::endl;
  std::cout<<"plan_start_state_A_: "<<plan_start_state_A_.transpose()<<std::endl;
  
  bool result = plan();
  if(result){
      ROS_INFO("Plan success!");
      changeFSMExecState(StateMachine::REPLAN, "FSM");
      flag_escape_emergency_ = true;
  }
  else{
      ROS_ERROR("Plan failed!");
      // exit(0);
      if(stateMachine == StateMachine::PLANNING || stateMachine == StateMachine::ODOMPLANNING){
        changeFSMExecState(StateMachine::IDLE, "FSM");
      }
      else if(stateMachine == StateMachine::REPLAN){
        changeFSMExecState(StateMachine::ERROR_REPLAN, "FSM");
          // exit(0);
      }
      return;
  }

  planMapId = curMapId;
  // 处理重规划时间
  if(plan_start_time_ < 0){
      plan_start_time_ = ros::Time::now().toSec();
  }
  else{
      plan_start_time_ = current + config.maxReplanTime;
  }

  process(traj, ros::Time(plan_start_time_));
}

inline void GlobalPlanner::get_the_predicted_state(const double& time, Eigen::Vector4d& Pos, Eigen::Vector4d& Vel, Eigen::Vector4d& Acc){
    double traj_time = std::min(time, traj.getTotalDuration());
    Pos = traj.getPos(traj_time);
    Vel = traj.getVel(traj_time);
    Acc = traj.getAcc(traj_time);
}

/////////////////////////////////////////
int main(int argc, char **argv)
{
    ros::init(argc, argv, "global_planning_node");
    ros::NodeHandle nh_("~");

    GlobalPlanner global_planner(Config(ros::NodeHandle("~")), nh_);

    // ros::Rate lr(1000);
    // while (ros::ok())
    // {
    //     // global_planner.process();
    //     ros::spinOnce();
    //     // lr.sleep();
    // }

    ros::spin();

    return 0;
}
