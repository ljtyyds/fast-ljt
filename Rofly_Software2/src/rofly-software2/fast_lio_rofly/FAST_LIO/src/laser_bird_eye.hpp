#pragma once
#include <Eigen/Core>
#include <vector>
#include <ros/ros.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>

#include <visualization_msgs/Marker.h>
#include <pcl/point_cloud.h>
#include <pcl/common/common.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <opencv2/opencv.hpp>
#include "ros/console.h"
#include "ros/node_handle.h"
#include "std_msgs/Float64MultiArray.h"
#include "tf/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include <cv_bridge/cv_bridge.h>
#include <ikd-Tree/ikd_Tree.h>  
#include <std_msgs/Bool.h>

using PointT = pcl::PointXYZI;
using PointCloudT = pcl::PointCloud<PointT>;
using PointVector =  vector<PointT, Eigen::aligned_allocator<PointT>>;

using Vec3d = Eigen::Vector3d;
using Vec2d = Eigen::Vector2d;
using Vec2i = Eigen::Vector2i;
using Vec3f = Eigen::Vector3f;

KD_TREE<PointT> ikdtree_clip_;
class BirdEye{
public:
    BirdEye();
    ~BirdEye() = default;

private:
    void InitParams();
    void CloudCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg);
    void OdomCallBack(const nav_msgs::Odometry::ConstPtr& msg);
    void ModeCallBack(const std_msgs::Bool::ConstPtr &msg);

    void Process();//todo
    // tools
    void FindNearestPoint(const PointCloudT::Ptr &cloud, const Vec3d &query_point, Vec3d &nearest_point,float &distance);
    void FindNearestPointByKdtree(const PointCloudT::Ptr &cloud, const Vec3d &query_point, Vec3d &nearest_point,float &distance); // todo:
    void GenerateBox(BoxPointType &boxpoint, const PointT &center_pt);
    float DisInPts(const cv::Point &p1, const cv::Point &p2);
    void DrawAgent(cv::Mat &image, cv::Point &point);
    void PointYaw(double yaw_radians, const cv::Point2f &center, cv::Point2f &point_rotation);

    ros::NodeHandle nh_;
    ros::Subscriber cloud_sub_;
    ros::Subscriber odom_sub_;
    ros::Subscriber mode_sub_;
    ros::Publisher box_img_pub_;
    

    int IMG_WIDTH_ = 1000;
    int IMG_HEIGHT_ = 1000;
    double length_x_clipped_ = 10.0;
    double length_y_clipped_ = 10.0;
    double length_z_clipped_ = 0.2;
    Vec3d cur_odom_ = Vec3d::Zero();
    Vec3d clip_box_ = Vec3d::Zero(); // clip the pointcloud box size
    Vec2i IMG_SIZE_ = Vec2i::Zero(); // img size in pix, show in rviz
    double lidar_obstacle_radius_ = 4.0; // point size in img, show in rviz;
    double body_yaw_ = 0.0;
    bool first_cloud_ = true;
    bool land_mode = false;
    cv::Point2f vertices_points[4]; // agent img 
    PointCloudT::Ptr box_acc_ = PointCloudT::Ptr(new PointCloudT());// 裁切之后的点云
};
BirdEye::BirdEye():nh_("~"){
    InitParams();
    cloud_sub_ = nh_.subscribe("/cloud_registered",10,&BirdEye::CloudCallBack,this);
    odom_sub_ = nh_.subscribe("/Odometry",10,&BirdEye::OdomCallBack,this);
    mode_sub_ = nh_.subscribe("/rofly/ground_air_flag", 100, &BirdEye::ModeCallBack,this);
    box_img_pub_ = nh_.advertise<sensor_msgs::Image>("/box_image",10);
    ikdtree_clip_.set_downsample_param(0.1f);
    box_acc_.reset(new PointCloudT);
    ROS_INFO("BirdEye initialized");
}
void BirdEye::InitParams(){
    nh_.param<double>("length_x_clipped",length_x_clipped_,5.0);
    nh_.param<double>("length_y_clipped",length_y_clipped_,5.0);
    nh_.param<double>("length_z_clipped",length_z_clipped_,0.3);
    nh_.param<double>("lidar_obstacle_radius",lidar_obstacle_radius_,4.0);
    nh_.param<int>("IMG_WIDTH", IMG_WIDTH_, 1000);
    nh_.param<int>("IMG_HEIGHT",  IMG_HEIGHT_, 1000);
}

void BirdEye::CloudCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg){
    if(msg->data.empty()) return;
    if(first_cloud_ && !msg->data.empty()){
        PointCloudT::Ptr pc(new PointCloudT);
        pcl::fromROSMsg(*msg, *pc);
        ikdtree_clip_.Build(pc->points);
        first_cloud_ = false;
    }
    PointCloudT::Ptr pc1(new PointCloudT);
    pcl::fromROSMsg(*msg, *pc1);
    ikdtree_clip_.Add_Points(pc1->points,true);

    // step1 ikd树进行裁切
    PointT center_pt;
    center_pt.x = cur_odom_.x();
    center_pt.y = cur_odom_.y();
    center_pt.z = cur_odom_.z();
    BoxPointType boxpoint;
    GenerateBox(boxpoint, center_pt);
    PointVector Searched_Points;
    ikdtree_clip_.Box_Search(boxpoint, Searched_Points);
    if(Searched_Points.size() < 2) return;
    box_acc_->clear();
    box_acc_->points = Searched_Points;
    // step2 ikd树最近邻搜索,返回最近的距离,这里使用ikdtree搜索是不对的
    // PointT target;
    // target.x = cur_odom_.x();
    // target.y = cur_odom_.y();
    // target.z = cur_odom_.z();
    // PointVector search_result;
    // vector<float> PointDist;
    // Vec3d nearest_point = Vec3d::Zero();
    // float distance = 0.0;
    // ikdtree_clip_.Nearest_Search(target, 1, search_result, PointDist);
    // if(search_result.size()>0){
    //     auto pcl_nearest_point = search_result.at(0);
    //     nearest_point = Eigen::Vector3d(pcl_nearest_point.x, pcl_nearest_point.y, pcl_nearest_point.z);
    //     distance = PointDist.at(0);
    // }else{
    //     ROS_WARN_STREAM(" No point found in the point cloud.");
    //     return ;
    // }
    Vec3d nearest_point = Vec3d::Zero();
    float distance = 0;
    FindNearestPoint(box_acc_,cur_odom_,nearest_point,distance);
    // step3 绘图`
    if(box_acc_->empty()) return;
    // 3.1 确定地图原点
    float x_0 = cur_odom_.x() - length_x_clipped_ * 0.5;
    float y_0 = cur_odom_.y() - length_y_clipped_ * 0.5;
    // 3.2 确定缩放因子,宽和高
    float scale_x = static_cast<float>(IMG_WIDTH_) / static_cast<float>(length_x_clipped_);
    float scale_y = static_cast<float>(IMG_HEIGHT_) / static_cast<float>(length_y_clipped_);
    // 3.3 绘制画布 背景为白色
    cv::Mat image(IMG_HEIGHT_, IMG_WIDTH_, CV_8UC3, cv::Scalar(255, 255, 255));
    // 3.4 确定中心
    int x_center = static_cast<int>((cur_odom_.x() - x_0) * scale_x);
    int y_center = static_cast<int>((cur_odom_.y() - y_0) * scale_y);
    cv::Point center(x_center, y_center);
    float min_dis_image = FLT_MAX;
    // 3.5 绘制每一个点
    for (const auto &point: box_acc_->points) {
        int u = static_cast<int>((point.x - x_0) * scale_x);
        int v = static_cast<int>((point.y - y_0) * scale_y);
        cv::Point p1(u, v);
        auto dis = DisInPts(center, p1);
        if (dis < min_dis_image) {
            min_dis_image = dis;
        }
        // 旋转雷达点
        cv::Point2f point_uv_origin(u, v);
        PointYaw(-body_yaw_, center, point_uv_origin);
        cv::circle(image, cv::Point(point_uv_origin.y, point_uv_origin.x), lidar_obstacle_radius_,
                       cv::Scalar(0, 0, 255), cv::FILLED);
        
    }
    // 3.6  Displays the nearest obstacle point;
    int u_n = static_cast<int>((nearest_point.x() - x_0) * scale_x);
    int v_n = static_cast<int>((nearest_point.y() - y_0) * scale_y);
    cv::Point2f point_uv_origin_n(u_n, v_n);
    PointYaw(-body_yaw_, center, point_uv_origin_n);
    cv::circle(image, cv::Point(point_uv_origin_n.y, point_uv_origin_n.x), 10,
               cv::Scalar(0, 255, 0), cv::FILLED);

    // 3.7 Display drone agent,it will be display safe_Zone Only the dis<10m
    DrawAgent(image, center);
    if (distance < 10.0) {
        cv::circle(image, center, int(min_dis_image), cv::Scalar(0, 255, 0), 4);
    }
    cv::flip(image, image, -1);
    // 3.8 添加文字
    std::string mapSize = "Map Size: " + std::to_string(static_cast<int>(length_x_clipped_)) + "m x" +
                          std::to_string(static_cast<int>(length_y_clipped_)) + "m";
    cv::putText(image, mapSize, cv::Point(40, 40), cv::FONT_HERSHEY_COMPLEX, 1.0, cv::Scalar(0, 0, 0), 2);

    float intPart = 0.0;
    int fracPart = static_cast<int>(std::abs(std::modf(distance, &intPart) * 100));
    std::string safe_Zone_Radius = "Safe Radius: " + std::to_string(static_cast<int>(distance)) +
                                   "." + std::to_string(fracPart) + "m";
    cv::putText(image, safe_Zone_Radius, cv::Point(40, 100), cv::FONT_HERSHEY_COMPLEX,
                2.0, cv::Scalar(0, 0, 0), 4);

    if (image.empty()){
        ROS_INFO_STREAM("image is empty");
    } 
    sensor_msgs::ImagePtr img_msg = cv_bridge::CvImage(std_msgs::Header(), "bgr8", image).toImageMsg();

    img_msg->header.frame_id = "camera_init";
    img_msg->header.stamp = ros::Time::now();
    
    box_img_pub_.publish(img_msg);
}
void BirdEye::OdomCallBack(const nav_msgs::Odometry::ConstPtr& msg){
    // get body position
    cur_odom_.x() = msg->pose.pose.position.x;
    cur_odom_.y() = msg->pose.pose.position.y;
    cur_odom_.z() = msg->pose.pose.position.z;
    // get body yaw
    nav_msgs::Odometry new_odom = *msg;
    tf2::Quaternion quat;
    tf2::fromMsg(new_odom.pose.pose.orientation,quat);
    Vec3d new_Euler = Vec3d::Zero();
    tf2::Matrix3x3(quat).getRPY(new_Euler.x(),new_Euler.y(),new_Euler.z());
    body_yaw_ = new_Euler.z();
}

void BirdEye::ModeCallBack(const std_msgs::Bool::ConstPtr &msg){
    if(msg->data){
        land_mode = false;
    }else {
        land_mode = true;
    }
}

void BirdEye::FindNearestPoint(const PointCloudT::Ptr &cloud, const Vec3d &query_point, Vec3d &nearest_point,
                               float &distance) {
    pcl::KdTreeFLANN<PointT> kdtree;
    kdtree.setInputCloud(cloud);
    PointT pcl_query_point;
    pcl_query_point.x = query_point.x();
    pcl_query_point.y = query_point.y();
    pcl_query_point.z = query_point.z();
    std::vector<int> point_idx(1);
    std::vector<float> point_distance(1);
    if (kdtree.nearestKSearch(pcl_query_point, 1, point_idx, point_distance) > 0) {
        auto pcl_nearest_point = cloud->points[point_idx.at(0)];
        nearest_point = Eigen::Vector3d(pcl_nearest_point.x, pcl_nearest_point.y, pcl_nearest_point.z);
        distance = std::sqrt(point_distance.at(0));
    }else{
        ROS_WARN_STREAM("No point found in the point cloud.");
    }
}

void BirdEye::GenerateBox(BoxPointType &boxpoint, const PointT &center_pt) {
    float x_dist = 0.5*length_x_clipped_;
    float y_dist = 0.5*length_y_clipped_;
    float z_dist = 0.5*length_z_clipped_;
    boxpoint.vertex_min[0] = center_pt.x - x_dist;
    boxpoint.vertex_max[0] = center_pt.x + x_dist;
    boxpoint.vertex_min[1] = center_pt.y - y_dist;
    boxpoint.vertex_max[1] = center_pt.y + y_dist;
    if(land_mode == true){
        boxpoint.vertex_min[2] = center_pt.z;
    }else{
        boxpoint.vertex_min[2] = center_pt.z - z_dist;
    }
    boxpoint.vertex_max[2] = center_pt.z + z_dist;
}

float BirdEye::DisInPts(const cv::Point &p1, const cv::Point &p2){
    return std::sqrt((p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y));
}

void BirdEye::DrawAgent(cv::Mat &image, cv::Point &point){
      // 定义四边形的参数
      int size = 50;  // 四边形的大小
      // 计算四边形的顶点坐标
      cv::Point top(point.x, point.y + size / 2);
      cv::Point bottom_left(point.x - size / 2, point.y - size / 2);
      cv::Point bottom_right(point.x + size / 2, point.y - size / 2);
      // 定义四边形的顶点数组
      std::vector<cv::Point> triangle_points = {top, bottom_left, point, bottom_right};
      vertices_points[0] = triangle_points[0];
      vertices_points[1] = triangle_points[1];
      vertices_points[2] = triangle_points[2];
      vertices_points[3] = triangle_points[3];
      // 绘制四边形的轮廓
      cv::line(image, top, bottom_left, cv::Scalar(255, 0, 0), 2);
      cv::line(image, bottom_right, top, cv::Scalar(255, 0, 0), 2);
      cv::line(image, bottom_left, point, cv::Scalar(255, 0, 0), 2);
      cv::line(image, bottom_right, point, cv::Scalar(255, 0, 0), 2);
      // 填充三角形内部，对应四边形的颜色，这里是红色
      cv::fillPoly(image, std::vector<std::vector<cv::Point >>{triangle_points}, cv::Scalar(255, 0, 0));
}

void BirdEye::PointYaw(double yaw_radians, const cv::Point2f &center, cv::Point2f &point_rotation){
        // double radians = yaw * M_PI / 180.0;
    // 计算旋转矩阵的元素
    double cosAngle = cos(yaw_radians);
    double sinAngle = sin(yaw_radians);
    // 将点坐标平移到旋转中心
    double translatedX = point_rotation.x - center.x;
    double translatedY = point_rotation.y - center.y;
    // 计算旋转后的点坐标
    double rotatedX = translatedX * cosAngle - translatedY * sinAngle;
    double rotatedY = translatedX * sinAngle + translatedY * cosAngle;
    //  将点坐标平移回原来位置
    rotatedX += center.x;
    rotatedY += center.y;
    // 返回自身
    point_rotation.x = rotatedX;
    point_rotation.y = rotatedY;
}

