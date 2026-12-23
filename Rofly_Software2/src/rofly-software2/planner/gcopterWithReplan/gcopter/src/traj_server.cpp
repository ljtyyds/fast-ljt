#include "traj_server/traj_server.h"
#include "nav_msgs/Odometry.h"
#include "tf/transform_datatypes.h"

void Traj_server::traj_call_back(const gcopter::trajConstPtr &msg){
    replan_traj_start_time_ = msg->traj_start_time;
    minco::MINCO_S3NU<4> minco_traj;

    Eigen::Matrix<double, 4, 3> headState;
    Eigen::Matrix<double, 4, 3> finalState;  

    for(int i = 0; i < 4; i++){
        headState.col(0)[i] = msg->init_p[i];
        headState.col(1)[i] = msg->init_v[i];
        headState.col(2)[i] = msg->init_a[i];

        finalState.col(0)[i] = msg->tail_p[i];
        finalState.col(1)[i] = msg->tail_v[i];
        finalState.col(2)[i] = msg->tail_a[i];
    }

    int traj_num = msg->t_pts.size();
    Eigen::VectorXd traj_time(traj_num);
    for(int i = 0; i < traj_num; i++){
        traj_time[i] = msg->t_pts[i];
    }
    replan_traj_duration_ = traj_time.sum();

    Eigen::MatrixXd innerpoints(4, traj_num-1);
    for(int i = 0; i < traj_num - 1; i++){
        innerpoints.col(i) = Eigen::Vector4d(msg->innerpoints[4*i], msg->innerpoints[4*i+1], msg->innerpoints[4*i+2], msg->innerpoints[4*i+3]);
    }

    minco_traj.setConditions(headState, finalState, traj_num);
    minco_traj.setParameters(innerpoints, traj_time);
    minco_traj.getTrajectory(replan_traj_);

    receive_traj_ = true;
    if_have_replan_traj_ = true;
    traj_id_++;

    return;
}

void Traj_server::odom_call_back(const nav_msgs::OdometryConstPtr &msg){
    cur_odom_ = *msg;

    traj_real_.push_back(
        Eigen::Vector3d(cur_odom_.pose.pose.position.x, cur_odom_.pose.pose.position.y, cur_odom_.pose.pose.position.z));

    if (traj_real_.size() > 10000) traj_real_.erase(traj_real_.begin(), traj_real_.begin() + 1000);
    return;
}



void Traj_server::cmdCallback(const ros::TimerEvent& e) {
    if (!receive_traj_){
        // pos_cmd_pub_.publish(cmd);
        traj_pva_yaw_pub_.publish(traj_pva_yaw_);
        return;
    };

    ros::Time time_now = ros::Time::now();
    if(if_have_replan_traj_ && (time_now - replan_traj_start_time_).toSec() > 0){
        cur_traj_ = replan_traj_;
        cur_traj_start_time_ = replan_traj_start_time_;
        cur_traj_duration_ = replan_traj_duration_;
        if_have_replan_traj_ = false;
    }


    double t_cur = (time_now - cur_traj_start_time_).toSec();

    Eigen::Vector3d pos, vel, acc;
    Eigen::Vector3d pos_f;
    double yaw, yawdot, yawddot;

    if (t_cur < cur_traj_duration_ && t_cur >= 0.0) {
        pos = cur_traj_.getPos(t_cur).head(3);
        vel = cur_traj_.getVel(t_cur).head(3);
        acc = cur_traj_.getAcc(t_cur).head(3);
        yaw = cur_traj_.getPos(t_cur)[3];
        yawdot = cur_traj_.getVel(t_cur)[3];
        yawddot = cur_traj_.getAcc(t_cur)[3];

        // double tf = std::min(cur_traj_duration_, t_cur + 2.0);
        // pos_f = cur_traj_.getPos(tf).head(3);

    } else if (t_cur >= cur_traj_duration_) {
        /* hover when finish traj_ */
        pos = cur_traj_.getPos(cur_traj_duration_).head(3);
        vel.setZero();
        acc.setZero();
        yaw = cur_traj_.getPos(cur_traj_duration_)[3];
        yawdot = cur_traj_.getVel(cur_traj_duration_)[3];
        yawddot = cur_traj_.getAcc(cur_traj_duration_)[3];

        // pos_f = pos;
        receive_traj_ = false;

    } else {
        std::cout << "[Traj server]: invalid time." << std::endl;
    }

    cmd.header.stamp = time_now;
    cmd.header.frame_id = "world";
    cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
    cmd.trajectory_id = traj_id_;

    cmd.position.x = pos(0);
    cmd.position.y = pos(1);
    cmd.position.z = pos(2);

    cmd.velocity.x = vel(0);
    cmd.velocity.y = vel(1);
    cmd.velocity.z = vel(2);

    cmd.acceleration.x = acc(0);
    cmd.acceleration.y = acc(1);
    cmd.acceleration.z = acc(2);

    cmd.yaw = yaw;
    cmd.yaw_dot = yawdot;
    
    pos_cmd_pub_.publish(cmd);

    nav_msgs::Odometry cmd_pos;
    cmd_pos.header.stamp = time_now;
    cmd_pos.header.frame_id = "world";
    cmd_pos.pose.pose.position.x = pos(0);
    cmd_pos.pose.pose.position.y = pos(1);
    cmd_pos.pose.pose.position.z = pos(2);
    cmd_pos.pose.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
    cmd_pos_pub_.publish(cmd_pos);

    traj_pva_yaw_.header.stamp = time_now;
    traj_pva_yaw_.header.frame_id = "world";
    traj_pva_yaw_.pos_x = pos(0);
    traj_pva_yaw_.pos_y = pos(1);
    traj_pva_yaw_.pos_z = pos(2);
    traj_pva_yaw_.vel_x = vel(0);
    traj_pva_yaw_.vel_y = vel(1);
    traj_pva_yaw_.vel_z = vel(2);
    traj_pva_yaw_.vel_all = vel.norm();
    traj_pva_yaw_.acc_x = acc(0);
    traj_pva_yaw_.acc_y = acc(1);
    traj_pva_yaw_.acc_z = acc(2);
    traj_pva_yaw_.acc_all = acc.norm();
    traj_pva_yaw_.yaw = yaw;
    traj_pva_yaw_.yaw_dot = yawdot;
    traj_pva_yaw_.yaw_ddot = yawddot;
    traj_pva_yaw_pub_.publish(traj_pva_yaw_);

    traj_cmd_.push_back(pos);
    if (traj_cmd_.size() > 10000) traj_cmd_.erase(traj_cmd_.begin(), traj_cmd_.begin() + 1000);

    return;
}

void Traj_server::visCallback(const ros::TimerEvent& e){
    // std::vector<Eigen::Vector3d> traj_cmd_, traj_real_;
    nav_msgs::Path traj_cmd_path, traj_real_path;
    geometry_msgs::PoseStamped point;

    for(auto pos:traj_cmd_){
        point.pose.position.x = pos[0];
        point.pose.position.y = pos[1];
        point.pose.position.z = pos[2];
        traj_cmd_path.poses.push_back(point);
    }
    traj_cmd_path.header.frame_id = "world";
    traj_cmd_path.header.stamp = ros::Time::now();
    cmd_vis_pub_.publish(traj_cmd_path);

    for(auto pos:traj_real_){
        point.pose.position.x = pos[0];
        point.pose.position.y = pos[1];
        point.pose.position.z = pos[2];
        traj_real_path.poses.push_back(point);
    }
    traj_real_path.header.frame_id = "world";
    traj_real_path.header.stamp = ros::Time::now();
    traj_pub_.publish(traj_real_path);

}

//////////////////////////////////////////////////////////////////////////////////////

Traj_server::Traj_server(const ros::NodeHandle& nh){
    nh_ = nh;
    traj_sub_ = nh_.subscribe<gcopter::traj>("traj", 10, &Traj_server::traj_call_back, this);
    odom_sub_ = nh_.subscribe<nav_msgs::Odometry>("odom", 10, &Traj_server::odom_call_back, this);

    cmd_timer_ = nh_.createTimer(ros::Duration(0.01), &Traj_server::cmdCallback, this);
    vis_timer_ = nh_.createTimer(ros::Duration(0.10), &Traj_server::visCallback, this);

    pos_cmd_pub_ = nh_.advertise<quadrotor_msgs::PositionCommand>("/position_cmd", 50);
    cmd_pos_pub_ = nh_.advertise<nav_msgs::Odometry>("cmd_pos", 1);
    traj_pub_ = nh_.advertise<nav_msgs::Path>("real_traj", 1);
    cmd_vis_pub_ = nh_.advertise<nav_msgs::Path>("cmd_traj", 1);

    traj_pva_yaw_pub_ = nh_.advertise<gcopter::traj_pva_yaw>("traj_pva_yaw", 1);

    double init_x, init_y, init_z, init_yaw;
    nh_.param("init_x", init_x, 0.0);
    nh_.param("init_y", init_y, 0.0);
    nh_.param("init_z", init_z, 0.0);
    nh_.param("init_yaw", init_yaw, 0.0);

    
    /* control parameter */
    cmd.kx[0] = pos_gain[0];
    cmd.kx[1] = pos_gain[1];
    cmd.kx[2] = pos_gain[2];

    cmd.kv[0] = vel_gain[0];
    cmd.kv[1] = vel_gain[1];
    cmd.kv[2] = vel_gain[2];

    cmd.header.stamp = ros::Time::now();
    cmd.header.frame_id = "world";
    cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
    cmd.trajectory_id = 0;
    cmd.position.x = init_x;
    cmd.position.y = init_y;
    cmd.position.z = init_z;
    cmd.velocity.x = 0.0;
    cmd.velocity.y = 0.0;
    cmd.velocity.z = 0.0;
    cmd.acceleration.x = 0.0;
    cmd.acceleration.y = 0.0;
    cmd.acceleration.z = 0.0;
    cmd.yaw = init_yaw;
    cmd.yaw_dot = 0.0;

    traj_pva_yaw_.pos_x = init_x;
    traj_pva_yaw_.pos_y = init_y;
    traj_pva_yaw_.pos_z = init_z;
    traj_pva_yaw_.vel_x = 0.0;
    traj_pva_yaw_.vel_y = 0.0;
    traj_pva_yaw_.vel_z = 0.0;
    traj_pva_yaw_.vel_all = 0.0;
    traj_pva_yaw_.acc_x = 0.0;
    traj_pva_yaw_.acc_y = 0.0;
    traj_pva_yaw_.acc_z = 0.0;
    traj_pva_yaw_.acc_all = 0.0;
    traj_pva_yaw_.yaw = init_yaw;
    traj_pva_yaw_.yaw_dot = 0.0;
    traj_pva_yaw_.yaw_ddot = 0.0;

}


int main(int argc, char** argv) {
    ros::init(argc, argv, "traj_server");
    ros::NodeHandle node;
    ros::NodeHandle nh("~");

    Traj_server traj_server(nh);  

    ROS_WARN("[Traj server]: ready.");

    ros::spin();

    return 0;
}