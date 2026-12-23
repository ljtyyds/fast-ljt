#include "laser_bird_eye.hpp"

int main(int argc, char** argv){
    ros::init(argc, argv, "Bird");
    ros::NodeHandle nh("~");
    ROS_INFO("hello");
    BirdEye birdEye;
    ros::spin();
    return 0;
}