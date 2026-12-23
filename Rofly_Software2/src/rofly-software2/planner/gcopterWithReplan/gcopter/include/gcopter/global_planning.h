#include "misc/visualizer.hpp"
#include "gcopter/trajectory.hpp"
#include "gcopter/gcopter.hpp"
#include "gcopter/firi.hpp"
#include "gcopter/flatness.hpp"
#include "gcopter/voxel_map.hpp"
#include "gcopter/sfc_gen.hpp"
#include "ros/publisher.h"
#include "ros/subscriber.h"

#include <Eigen/src/Core/Matrix.h>
#include <Eigen/src/Geometry/Quaternion.h>
#include <ros/ros.h>
#include <ros/console.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Int32.h>
#include <atomic>

#include <cmath>
#include <iostream>
#include <string>
#include <sys/types.h>
#include <vector>
#include <memory>
#include <chrono>
#include <random>

#include "mapmsgs/mapodom.h"

#include "sensor_msgs/PointCloud2.h"
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include "tf/transform_datatypes.h"

#include "gcopter/traj.h"

enum StateMachine{
    INIT,
    IDLE,
    PLANNING,
    ODOMPLANNING, 
    CHANGING_GOAL,
    REPLAN,
    ERROR_REPLAN,
    EMERGENCY_STOP,
  };

struct Config
{
    std::string mapTopic;
    std::string targetTopic;
    std::string fromOdomTargetTopic;
    std::string mapOdomTopic;
    std::string odomTopic;
    std::string stateTopic;
    std::string errorTopic;
    double loopRate;
    double dilateRadius;
    double voxelWidth;
    std::vector<double> mapBound;
    double timeoutRRT;
    double maxVelMag;
    double maxBdrMag;
    double maxTiltAngle;
    double minThrust;
    double maxThrust;
    double vehicleMass;
    double gravAcc;
    double horizDrag;
    double vertDrag;
    double parasDrag;
    double speedEps;
    double weightT;
    std::vector<double> chiVec;
    double smoothingEps;
    int integralIntervs;
    double relCostTol;
    Eigen::VectorXd energyWeights;

    // new add 
    double extandBoundaryDis;
    double goalTol;
    // 期望规划时间
    double maxReplanTime;

    double trajCheckTime; // 轨迹检查时间

    Config(const ros::NodeHandle &nh_priv)
    {
        nh_priv.getParam("MapTopic", mapTopic);
        nh_priv.getParam("TargetTopic", targetTopic);
        nh_priv.getParam("FromOdomTargetTopic", fromOdomTargetTopic);
        nh_priv.getParam("MapOdomTopic", mapOdomTopic);
        nh_priv.getParam("OdomTopic", odomTopic);
        nh_priv.getParam("StateTopic", stateTopic);
        nh_priv.getParam("ErrorTopic", errorTopic);
        nh_priv.getParam("LoopRate", loopRate);
        nh_priv.getParam("DilateRadius", dilateRadius);
        nh_priv.getParam("VoxelWidth", voxelWidth);
        nh_priv.getParam("MapBound", mapBound);
        nh_priv.getParam("TimeoutRRT", timeoutRRT);
        nh_priv.getParam("MaxVelMag", maxVelMag);
        nh_priv.getParam("MaxBdrMag", maxBdrMag);
        nh_priv.getParam("MaxTiltAngle", maxTiltAngle);
        nh_priv.getParam("MinThrust", minThrust);
        nh_priv.getParam("MaxThrust", maxThrust);
        nh_priv.getParam("VehicleMass", vehicleMass);
        nh_priv.getParam("GravAcc", gravAcc);
        nh_priv.getParam("HorizDrag", horizDrag);
        nh_priv.getParam("VertDrag", vertDrag);
        nh_priv.getParam("ParasDrag", parasDrag);
        nh_priv.getParam("SpeedEps", speedEps);
        nh_priv.getParam("WeightT", weightT);
        nh_priv.getParam("ChiVec", chiVec);
        nh_priv.getParam("SmoothingEps", smoothingEps);
        nh_priv.getParam("IntegralIntervs", integralIntervs);
        nh_priv.getParam("RelCostTol", relCostTol);
        nh_priv.getParam("ExtandBoundaryDis", extandBoundaryDis);
        nh_priv.getParam("GoalTol", goalTol);
        nh_priv.getParam("MaxReplanTime", maxReplanTime);
        nh_priv.getParam("TrajCheckTime", trajCheckTime);
        std::vector<double> temp;
        nh_priv.getParam("EnergyWeights", temp);
        energyWeights = Eigen::VectorXd::Map(temp.data(), temp.size());
        std::cout<<"energyWeights: "<<energyWeights.transpose()<<std::endl;
        std::cout<<"maxVelMag: "<< maxVelMag <<std::endl;
    }
};

class GlobalPlanner
{
private:
    Config config;

    ros::NodeHandle nh;
    ros::Subscriber mapSub;
    ros::Subscriber mapOdomSub;
    ros::Subscriber odomSub;
    ros::Subscriber targetSub;
    ros::Subscriber fromOdomTargetSub;

    ros::Publisher surfPub;

    Eigen::Vector3d offset_odom2pos;

    bool mapInitialized = false;
    voxel_map::VoxelMap voxelMap, voxelMapforQuery;
    Visualizer visualizer;
    // std::vector<Eigen::Vector3d> startGoal;

    Trajectory<5, 4> traj;
    double trajStamp;

    // for 重规划
    Eigen::Vector4d curOdom;
    Eigen::Quaterniond curQuat;
    Eigen::Vector3d curVel;
    Eigen::Vector3d curOmg;
    bool haveCurOdom = false;

    Eigen::Vector4d goalState;
    bool haveGoalState = false;

    uint32_t curMapId = 0;
    uint32_t planMapId = 0;

    StateMachine stateMachine = StateMachine::INIT;

    std::atomic<bool> request_state_change{false};
    StateMachine requested_state;

    ros::Timer mainThreadTimer;

    // 处理规划时间
    double plan_start_time_;
    double predicted_traj_start_time_;
    Eigen::Vector4d plan_start_state_XYZYaw_;
    Eigen::Vector4d plan_start_state_V_;
    Eigen::Vector4d plan_start_state_A_;

    ros::Publisher traj_pub_, state_pub_, error_pub_;

    // RRT
    std::vector<Eigen::Vector3d> route{};

    BiasSampler sampler_;

    std::vector<TreeNode *> nodes_pool_;
    TreeNode *start_node_;
    TreeNode *goal_node_;
    // Eigen::Vector3d start_state_;
    // Eigen::Vector3d goal_state_;
    std::vector<Eigen::Vector3d> final_path_;
    std::vector<std::vector<Eigen::Vector3d>> path_list_;
    std::vector<std::pair<double, double>> solution_cost_time_pair_list_;
    Eigen::Vector3d trans_, scale_;
    
    bool use_informed_sampling_;
    bool use_GUILD_sampling_;
    double steer_length_;
    double search_radius_;
    double search_time_;
    int max_tree_node_nums_;
    int valid_tree_node_nums_;
    double first_path_use_time_;
    double final_path_use_time_;

    bool flag_escape_emergency_;

    // std::shared_ptr<visualization::Visualization> vis_ptr_;
    

public:
    GlobalPlanner(const Config &conf,
                  ros::NodeHandle &nh_);

    inline void mapCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg);

    inline void mapOdomCallBack(const mapmsgs::mapodom::ConstPtr &msg);

    inline bool plan();

    inline void targetCallBack(const geometry_msgs::PoseStamped::ConstPtr &msg);
    inline void fromOdomTargetCallBack(const geometry_msgs::PoseStamped::ConstPtr &msg);

    inline void odomCallBack(const nav_msgs::Odometry::ConstPtr &msg);

    inline void process(const Trajectory<5, 4> &traj, const ros::Time &traj_start_time);

    inline void publishStopTrajectory(const Eigen::Vector4d &curr_pos, const ros::Time &stop_start_time, double stop_duration);

    inline void MainThreadCallBack(const ros::TimerEvent& event);

    inline void get_the_predicted_state(const double& time, Eigen::Vector4d& Pos, Eigen::Vector4d& Vel, Eigen::Vector4d& Acc);
    inline Eigen::Vector3d steer(const Eigen::Vector3d &nearest_node_p, const Eigen::Vector3d &rand_node_p, double len);
    inline double calDist(const Eigen::Vector3d &p1, const Eigen::Vector3d &p2);
    inline RRTNode3DPtr addTreeNode(RRTNode3DPtr &parent, const Eigen::Vector3d &state,
                             const double &cost_from_start, const double &cost_from_parent);
    inline void changeNodeParent(RRTNode3DPtr &node, RRTNode3DPtr &parent, const double &cost_from_parent);
    inline  void fillPath(const RRTNode3DPtr &n, std::vector<Eigen::Vector3d> &path);               
    inline  void sampleWholeTree(const RRTNode3DPtr &root, std::vector<Eigen::Vector3d> &vertice, std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> &edges);
    
    inline bool planPath_rrtStar(const Eigen::Vector3d &s,
                           const Eigen::Vector3d &g,
                        //    const Eigen::Vector3d &lb,
                        //    const Eigen::Vector3d &hb,
                           const voxel_map::VoxelMap *mapPtr
                        //    const double &timeout,
                        //    std::vector<Eigen::Vector3d> &p,
                        );

    inline void printStateMachine();

    inline void pubStateMachine();

    inline void pubErrorState(int error_code);

    inline void changeFSMExecState(StateMachine new_state, string pos_call);

    inline void trajCollisionCheck(const Trajectory<5, 4> &traj, const double &t);
};