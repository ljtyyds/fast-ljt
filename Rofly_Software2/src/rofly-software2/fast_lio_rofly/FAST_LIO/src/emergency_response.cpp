/*******************************************************
 * Copyright (C) 2024, FAST HuZhou Institute of ZheJiang University
 *
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *
 * This file includes the following functionalities:
 * 1. Subscribe to raw sensor data and check for interruptions in sensor data transmission.
 * 2. Subscribe to odometry (odom) information and monitor for odom data interruptions.
 * 3. Identify issues based on velocity information and P-values (control parameters)
 *
 * Date: 20250321
 * Author: Wang PengFei (pfw2024@outlook.com)
 *******************************************************/

 #include <livox_ros_driver/CustomMsg.h>
 #include <nav_msgs/Odometry.h>
 #include <ros/ros.h>
 #include <sensor_msgs/Imu.h>
 #include <sensor_msgs/PointCloud2.h>
 #include <std_msgs/Int32.h>
 #include <Eigen/Dense>
 #include <cerrno>
 #include <string>
 #include "ros/console.h"
 #include "ros/duration.h"
 #include "ros/forwards.h"
 #include "ros/init.h"
 #include "ros/spinner.h"
 #include "ros/time.h"
 #include "ros/timer.h"
 #include "ros/transport_hints.h"
 
 std::string map_file_path, lid_topic, imu_topic, odom_topic;
 int lidar_type = 0;
 enum LID_TYPE { AVIA = 1, VELO16, OUST64, MARSIM, Airy };
 enum Emergency_State {
     NORMAL = 0,
     E_RAW_LID = 10,
     E_RAW_IMU = 11,
     E_ODOM = 20,
     E_VEL = 21,
     E_ACC = 22,
     E_P = 23,
     E_P_VEL = 24
 };
 // Threshold Parameter Setting
 double lidar_max_duration = 0.3, odom_max_duration = 0.3, imu_max_duration = 0.05, vel_max = 2.0, acc_max = 10.0,
        P_max = 0.0015, P_vel_max = 0.002;
 double first_timestamp_odom = -1.0, last_timestamp_lidar = -1.0, last_timestamp_imu = -1.0, last_timestamp_odom = -1.0;
 bool first_lidar = true, first_imu = true, first_odom = true;
 int emergency_state = 0;
 Eigen::Vector3d last_odom_vel(Eigen::Vector3d::Zero());
 double last_P = 0.0;
 ros::Publisher pub_emergency;
 
 ros::Time last_lidar_msg_time;
 ros::Time last_imu_msg_time;
 ros::Time last_odom_msg_time;
 
 void publish_emergency_state() {
     std_msgs::Int32 emergencyState;
     emergencyState.data = emergency_state;
     pub_emergency.publish(emergencyState);
     emergency_state = 0;
 }
 void lidar_timer_callback(const ros::TimerEvent &) {
     if (!first_odom && ((ros::Time::now() - last_lidar_msg_time).toSec() > lidar_max_duration)) {
         emergency_state = E_RAW_LID;
         publish_emergency_state();
     }
 }
 void odom_timer_callback(const ros::TimerEvent &) {
     if (!first_odom && ((ros::Time::now() - last_odom_msg_time).toSec() > odom_max_duration)) {
         emergency_state = E_ODOM;
         publish_emergency_state();
     }
 }
 void livox_pcl_cbk(const livox_ros_driver::CustomMsg::ConstPtr &msg) { last_lidar_msg_time = ros::Time::now(); }
 
 void imu_timer_callback(const ros::TimerEvent &) {
     if (!first_odom && ((ros::Time::now() - last_imu_msg_time).toSec() > imu_max_duration)) {
         emergency_state = E_RAW_IMU;
         publish_emergency_state();
     }
 }
 
 void imu_cbk(const sensor_msgs::Imu::ConstPtr &msg_in) { last_imu_msg_time = ros::Time::now(); }
 
 void standard_pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr &msg) { last_lidar_msg_time = ros::Time::now(); }
 
 void odom_cbk(const nav_msgs::Odometry::ConstPtr &msg_in) {
     last_odom_msg_time = ros::Time::now();
 
     double cur_timestamp_odom = msg_in->header.stamp.toSec();
     Eigen::Vector3d cur_odom_vel(msg_in->twist.twist.linear.x, msg_in->twist.twist.linear.y,
                                  msg_in->twist.twist.linear.z);
     double cur_P = double(msg_in->pose.covariance.at(1));
     if (first_odom) {
         first_timestamp_odom = cur_timestamp_odom;
         last_timestamp_odom = cur_timestamp_odom;
         last_odom_vel = cur_odom_vel;
         last_P = cur_P;
         first_odom = false;
         return;
     }
     auto dur_time = cur_timestamp_odom - last_timestamp_odom;
     if (emergency_state == NORMAL) {
         if (cur_odom_vel.norm() > vel_max) {
             ROS_WARN_STREAM("cur_odom_vel:" << cur_odom_vel.norm());
             emergency_state = E_VEL;
             publish_emergency_state();
         }
         Eigen::Vector3d acc = (cur_odom_vel - last_odom_vel) / dur_time;
         if (acc.norm() > acc_max) {
             emergency_state = E_ACC;
             ROS_WARN_STREAM("acc.norm():" << acc.norm());
             publish_emergency_state();
         }
         if ((cur_timestamp_odom - first_timestamp_odom) > 10.0 && cur_P > P_max) {
             emergency_state = E_P;
             publish_emergency_state();
         }
         double P_vel = (cur_P - last_P) / dur_time;
         if ((cur_timestamp_odom - first_timestamp_odom) > 10.0 && P_vel > P_vel_max) {
             emergency_state = E_P_VEL;
             publish_emergency_state();
         }
     }
 
     last_timestamp_odom = cur_timestamp_odom;
     last_odom_vel = cur_odom_vel;
     last_P = cur_P;
 }
 
 int main(int argc, char **argv) {
     ros::init(argc, argv, "emergency_response");
     ros::NodeHandle nh;
 
     nh.param<std::string>("common/lid_topic", lid_topic, "/livox/lidar");
     nh.param<std::string>("common/imu_topic", imu_topic, "/livox/imu");
     nh.param<std::string>("common/odom_topic", odom_topic, "/Odometry");
     nh.param<int>("preprocess/lidar_type", lidar_type, AVIA);
     nh.param<double>("emergency_response/lidar_max_duration", lidar_max_duration, 0.3);
     nh.param<double>("emergency_response/odom_max_duration", odom_max_duration, 0.3);
     nh.param<double>("emergency_response/imu_max_duration", imu_max_duration, 0.05);
     nh.param<double>("emergency_response/vel_max", vel_max, 2.0);
     nh.param<double>("emergency_response/acc_max", acc_max, 10.0);
     nh.param<double>("emergency_response/P_max", P_max, 0.0015);
     nh.param<double>("emergency_response/P_vel_max", P_vel_max, 0.002);
 
     ros::Subscriber sub_pcl =
         lidar_type == AVIA ? nh.subscribe(lid_topic, 200, livox_pcl_cbk, ros::TransportHints().tcpNoDelay())
                            : nh.subscribe(lid_topic, 200, standard_pcl_cbk, ros::TransportHints().tcpNoDelay());
     ros::Subscriber sub_imu = nh.subscribe(imu_topic, 2000, imu_cbk, ros::TransportHints().tcpNoDelay());
     ros::Subscriber sub_odom = nh.subscribe(odom_topic, 200, odom_cbk, ros::TransportHints().tcpNoDelay());
 
     pub_emergency = nh.advertise<std_msgs::Int32>("/emer_state", 10);
 
     last_lidar_msg_time = ros::Time::now();
     last_imu_msg_time = ros::Time::now();
     last_lidar_msg_time = ros::Time::now();
     ros::Timer lidar_timer = nh.createTimer(ros::Duration(0.1), lidar_timer_callback);
     ros::Timer odom_timer = nh.createTimer(ros::Duration(0.1), odom_timer_callback);
     ros::Timer imu_timer = nh.createTimer(ros::Duration(0.01), imu_timer_callback);
 
     ros::spin();
     return 0;
 }