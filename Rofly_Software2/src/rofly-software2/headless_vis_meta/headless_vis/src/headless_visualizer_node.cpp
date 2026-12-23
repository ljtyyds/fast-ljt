#include <headless_vis/headless_visualizer.h>

int main(int argc, char** argv) {
    ros::init(argc, argv, "headless_vis_node");
    ros::NodeHandle nh("~");

    
    HeadlessVisualizer visualizer(nh);

    ros::Rate rate(10);
    while (ros::ok()) {
        ros::spinOnce();
        rate.sleep();
    }


    return 0;
}
