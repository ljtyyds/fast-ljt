#include <ros/ros.h>

#include "nav_msgs/Odometry.h"
#include "quadrotor_msgs/PositionCommand.h"
#include "visualization_msgs/Marker.h"

#include "gcopter/minco.hpp"
#include "gcopter/traj.h"
#include "nav_msgs/Path.h"

#include "gcopter/traj_pva_yaw.h"

class Traj_server{
    private: 
        ros::NodeHandle nh_;
        ros::Subscriber traj_sub_;
        ros::Subscriber odom_sub_;
        nav_msgs::Odometry cur_odom_;

        std::vector<Eigen::Vector3d> traj_cmd_, traj_real_;
        ros::Publisher cmd_vis_pub_;
        ros::Publisher traj_pub_;

        ros::Publisher pos_cmd_pub_;
        ros::Timer cmd_timer_;
        ros::Timer vis_timer_;

        ros::Publisher cmd_pos_pub_;

        ros::Publisher traj_pva_yaw_pub_;
        gcopter::traj_pva_yaw traj_pva_yaw_;

        bool receive_traj_ = false;
        int traj_id_ = 0.0;

        Trajectory<5, 4> cur_traj_;
        ros::Time cur_traj_start_time_;
        double cur_traj_duration_;

        Trajectory<5, 4> replan_traj_;
        ros::Time replan_traj_start_time_;
        double replan_traj_duration_;
        bool if_have_replan_traj_;

        quadrotor_msgs::PositionCommand cmd;
        double pos_gain[3] = { 5.7, 5.7, 6.2 };
        double vel_gain[3] = { 3.4, 3.4, 4.0 };

        void traj_call_back(const gcopter::trajConstPtr &msg);
        void odom_call_back(const nav_msgs::OdometryConstPtr &msg);
        void cmdCallback(const ros::TimerEvent& e);
        void visCallback(const ros::TimerEvent& e);

    public:
        Traj_server(const ros::NodeHandle& nh);

};
