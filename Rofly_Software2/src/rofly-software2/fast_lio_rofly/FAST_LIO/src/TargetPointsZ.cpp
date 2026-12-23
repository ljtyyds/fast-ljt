#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <geometry_msgs/Point.h>
#include <algorithm>
#include <pcl/io/pcd_io.h>             // 用于加载 PCD 文件
#include <pcl/point_cloud.h>           // 点云定义
#include <pcl/point_types.h>           // 点类型定义
#include <pcl/kdtree/kdtree_flann.h>   // KD 树搜索
#include <pcl/visualization/pcl_visualizer.h> // PCL 可视化
#include <Eigen/Dense>                 // Eigen 库
#include <iostream>                    // 输入输出
#include <vector>                      // 标准库容器
#include <pcl/filters/voxel_grid.h>
#include <quadrotor_msgs/GoalSet.h>
#include <std_msgs/Bool.h>


float heightZ = 2.0f; // 高度
float leafSize = 0.3;
float z_min = -10.0f, z_max = 10.0f;
float z_step = 0.5f; // z 坐标的步长
// 圆柱体参数
float radius = 1.0f; // 半径
float height = 2.0f; // 高度

float leaf_size = 0.1;
float leaf_size_filter_accMap = 0.1;
ros::Publisher pub;
ros::Publisher pointCloudACCPub;
ros::Publisher pub_isModified;
float targetZ = 0;
pcl::PointXYZ query_point(0, 0, 0);
bool getSubTarget = false;
std_msgs::Bool msg_bool;

pcl::PointCloud<pcl::PointXYZI>::Ptr accumulated_cloud(new pcl::PointCloud<pcl::PointXYZI>);// 必须定义成全局变量

void cylindricalNeighborhoodSearch(const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud,
                                   const pcl::PointXYZ &query_point,
                                   const Eigen::Vector3f &direction, float radius, float height,
                                   std::vector<Eigen::Vector3d> &result_points) {
    for (size_t i = 0; i < cloud->points.size(); ++i) {
        const pcl::PointXYZI &point = cloud->points[i];

        // 计算点到轴的距离
        Eigen::Vector3f point_vector(point.x - query_point.x, point.y - query_point.y, point.z - query_point.z);
        Eigen::Vector3f projection = point_vector.dot(direction) * direction;
        Eigen::Vector3f perpendicular_vector = point_vector - projection;
        float distance_to_axis = perpendicular_vector.norm();
        float projection_length = projection.norm();

        // 检查点是否在圆柱体内
        if (distance_to_axis <= radius && projection_length <= height / 2) {
            result_points.emplace_back(point.x, point.y, point.z);
        }
    }
}

void call_laser_map(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr pc1(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(*msg, *pc1);
    Eigen::Vector3f direction(0, 0, 1); // 沿着 Z 轴
    direction.normalize();
    std::vector<Eigen::Vector3d> all_points;

    // 对 z 坐标进行遍历
    for (float z = z_min; z <= z_max; z += z_step) {
        // 存储圆柱内的点
        std::vector<Eigen::Vector3d> result_points;
        cylindricalNeighborhoodSearch(pc1, query_point, direction, radius, height, result_points);
        all_points.insert(all_points.end(), result_points.begin(), result_points.end());
    }
    // 去重
    std::sort(all_points.begin(), all_points.end(), [](const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
        return std::tie(a.x(), a.y(), a.z()) < std::tie(b.x(), b.y(), b.z());
    });
    all_points.erase(std::unique(all_points.begin(), all_points.end()), all_points.end());
    std::sort(all_points.begin(), all_points.end(), [](const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
        return a.z() < b.z();
    });


}


void call_point_Cloud(const sensor_msgs::PointCloud2::ConstPtr &msg) {

    pcl::PointCloud<pcl::PointXYZI>::Ptr pc(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr pc_filtered(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(*msg, *pc);
    pcl::VoxelGrid<pcl::PointXYZI> vg;
    vg.setInputCloud(pc);
    vg.setLeafSize(leaf_size, leaf_size, leaf_size);
    vg.filter(*pc_filtered);
    *accumulated_cloud += *pc_filtered;
    pcl::VoxelGrid<pcl::PointXYZI> vg1;
    vg1.setInputCloud(accumulated_cloud);
    vg1.setLeafSize(leaf_size_filter_accMap, leaf_size_filter_accMap, leaf_size_filter_accMap);
    vg1.filter(*accumulated_cloud);
    if (getSubTarget) {
        Eigen::Vector3f direction(0, 0, 1); // 沿着 Z 轴
        direction.normalize();
        std::vector<Eigen::Vector3d> all_points;
        // 对 z 坐标进行遍历
        for (float z = z_min; z <= z_max; z += z_step) {
            query_point.z = z;
            // 存储圆柱内的点
            std::vector<Eigen::Vector3d> result_points;
            cylindricalNeighborhoodSearch(accumulated_cloud, query_point, direction, radius, height, result_points);
            all_points.insert(all_points.end(), result_points.begin(), result_points.end());
        }
        // 去重
        std::sort(all_points.begin(), all_points.end(), [](const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
            return std::tie(a.x(), a.y(), a.z()) < std::tie(b.x(), b.y(), b.z());
        });
        all_points.erase(std::unique(all_points.begin(), all_points.end()), all_points.end());
        std::sort(all_points.begin(), all_points.end(), [](const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
            return a.z() < b.z();
        });
//        if(all_points.size() == 0)
        if (all_points.size() > 5) {
            auto target_Z = std::accumulate(all_points.begin(), all_points.begin() + 5, 0.0,
                                            [](float acc, const Eigen::Vector3d &val) {
                                                return acc + val.z();
                                            }) * 0.2;
            targetZ = static_cast<float>(target_Z);
            // geometry_msgs::Point new_point;
            // new_point.x = query_point.x;
            // new_point.y = query_point.y;
            // new_point.z = targetZ + heightZ;
            quadrotor_msgs::GoalSet new_point;
            new_point.drone_id = 0;
            new_point.goal[0] = query_point.x;
            new_point.goal[1] = query_point.y;
            new_point.goal[2] = targetZ + heightZ;
            pub.publish(new_point);
            msg_bool.data = true;
            getSubTarget = false;
        }else{
//            std_msgs::Bool msg_bool;
            msg_bool.data = false;
//            pub_isModified.publish(msg_bool);
        }
//        else{
//            targetZ = all_points.begin()->z();
//            geometry_msgs::Point new_point;
//            new_point.x = query_point.x;
//            new_point.y = query_point.y;
//            new_point.z = targetZ + heightZ;
//            pub.publish(new_point);
//            getSubTarget = false;
//        }

    }
    pub_isModified.publish(msg_bool);

    sensor_msgs::PointCloud2 accMap;
    pcl::toROSMsg(*accumulated_cloud, accMap);
    accMap.header.frame_id = "camera_init";
    accMap.header.stamp= ros::Time::now();
    pointCloudACCPub.publish(accMap);

}

void call_targetPoint(const geometry_msgs::Point::ConstPtr &msg) {
    // geometry_msgs::Point point = *msg;
    query_point.x = static_cast<float>(msg->x);
    query_point.y = static_cast<float>(msg->y);
    getSubTarget = true; // 说明订阅到目标点；
//    point.z = targetZ + heightZ;
//    pub.publish(point);
//    getSubTarget = false;
}


int main(int argc, char **argv) {
    ros::init(argc, argv, "targetZ");
    ros::NodeHandle nh;
//    nh.param<float>("leaf_size",leaf_size,0.1);
//    nh.param<float>("leaf_size_filter_accMap",leaf_size_filter_accMap,0.1);
//    nh.param<float>("heightZ",heightZ,2.0);
//    nh.param<float>("z_min",z_min,-10.0);
//    nh.param<float>("z_max",z_max,10.0);
//    nh.param<float>("z_step",z_step,0.5);
//    nh.param<float>("radius",radius,1.0);
//    nh.param<float>("height",height,2.0);
    nh.param<float>("target_pointZ/leaf_size",leaf_size,0.1);
    nh.param<float>("target_pointZ/leaf_size_filter_accMap",leaf_size_filter_accMap,0.1);
    nh.param<float>("target_pointZ/heightZ",heightZ,2.0);
    nh.param<float>("target_pointZ/z_min",z_min,-10.0);
    nh.param<float>("target_pointZ/z_max",z_max,10.0);
    nh.param<float>("target_pointZ/z_step",z_step,0.5);
    nh.param<float>("target_pointZ/radius",radius,1.0);
    nh.param<float>("target_pointZ/height",height,2.0);
//    ROS_INFO_STREAM_ONCE("height"<<height);

//    ros::Subscriber laser_map_sub = nh.subscribe("/Laser_map", 100000, &call_laser_map);
    ros::Subscriber point_cloud_sub = nh.subscribe("/cloud_registered", 100000, &call_point_Cloud);
    ros::Subscriber targetPoint_sub = nh.subscribe("/TargetPoint", 100000, &call_targetPoint);
    pub = nh.advertise<quadrotor_msgs::GoalSet>("/goal", 10);
    pub_isModified = nh.advertise<std_msgs::Bool>("/target_isModified", 10);
    pointCloudACCPub =  nh.advertise<sensor_msgs::PointCloud2>("/acc_map", 100000);
    ros::spin();

//    ros::Rate rate(10);
//    bool status = ros::ok();
//    while (status) {
//        ros::spinOnce();
//
//        rate.sleep();
//
//    }

//    // 创建一个点云对象并加载 PCD 文件
//    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
//    if (pcl::io::loadPCDFile<pcl::PointXYZ>(argv[1], *cloud) == -1) {
//        std::cerr << "Couldn't read file " << argv[1] << std::endl;
//        return -1;
//    }
//    std::cout << "Loaded point cloud with " << cloud->width * cloud->height << " points." << std::endl;
//    AT::TargetPointZ tpz;
//    cloud = tpz.downsamplePointCloud(cloud, 0.3f);
//
//    float x = 5.0f, y = 5.0f;
//    float z_min = -10.0f, z_max = 10.0f;
//    float z_step = 0.5f; // z 坐标的步长
//
////   圆柱轴向方向
//    Eigen::Vector3f direction(0, 0, 1); // 沿着 Z 轴
//    direction.normalize();
//
//    // 圆柱体参数
//    float radius = 1.0f; // 半径
//    float height = 2.0f; // 高度
//
//    std::vector<Eigen::Vector3d> all_points;
//
//    // 对 z 坐标进行遍历
//    for (float z = z_min; z <= z_max; z += z_step) {
//        pcl::PointXYZ query_point(x, y, z);
//
//        // 存储圆柱内的点
//        std::vector<Eigen::Vector3d> result_points;
//        tpz.cylindricalNeighborhoodSearch(cloud, query_point, direction, radius, height, result_points);
//        all_points.insert(all_points.end(), result_points.begin(), result_points.end());
//    }
//
//    // 去重
//    std::sort(all_points.begin(), all_points.end(), [](const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
//        return std::tie(a.x(), a.y(), a.z()) < std::tie(b.x(), b.y(), b.z());
//    });
//    all_points.erase(std::unique(all_points.begin(), all_points.end()), all_points.end());
//
//    std::cout << "Found " << all_points.size() << " unique points in the cylindrical region." << std::endl;
//
////    std::sort(all_points.begin(),all_points.end(),[](const Eigen::Vector3d& a, const Eigen::Vector3d& b){
////        return a.z()<b.z();
////    });
////    std::cout<<all_points.begin()->z()<<std::endl;
//
//    for (const auto &point: all_points) {
//
//        std::cout << "Point: (" << point.x() << ", " << point.y() << ", " << point.z() << ")" << std::endl;
//    }
//    auto cloudInCylinder = tpz.convertToPointCloud(all_points);
//    tpz.visualizePointCloud(cloud, all_points);

//    // 目标点和搜索半径
//    double targetX = 5.0;
//    double targetY = 5.0;
//    double radius = 2;
//
//    // 存储圆柱体内的点
//    std::vector<Eigen::Vector3d> pointsInCylinder;
//
//    // 查找圆柱体内的点
////    auto gz = findPointsInCylinder(cloud, targetX, targetY, radius, pointsInCylinder);
//    float gz = findPoint(cloud, targetX, targetY, radius, pointsInCylinder);
//
//    if (!pointsInCylinder.empty()) {
//        std::cout << "Found " << pointsInCylinder.size() << " points within radius " << radius << "z:  " << gz
//                  << std::endl;
//    } else {
//        std::cout << "No points found within radius " << radius << std::endl;
//    }
//    auto cloudInCylinder = convertToPointCloud(pointsInCylinder);
//    visualizePointCloud(cloudInCylinder);
//    visualizePointCloud(cloud);
    // 可视化点云
//    visualizePointCloud(cloud, pointsInCylinder);

    return 0;
}
