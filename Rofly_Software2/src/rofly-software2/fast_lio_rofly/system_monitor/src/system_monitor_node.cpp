#include <jsk_rviz_plugins/OverlayText.h>
#include <stdio.h>
#include <stdlib.h>
#include <cstdlib>
#include <iostream>
#include <filesystem>
#include <thread>
#include <fstream>
#include <sys/statvfs.h>
#include <string>
#include <cstring>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <math.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/Range.h>
#include <nav_msgs/Odometry.h>
#include <mavros_msgs/RCIn.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/SetMode.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/UInt64.h>

using namespace std;

// string goal_legal;
int imu_count = 0;
int tf02_count = 0;
int odom_count = 0;
int ori_odom_count = 0;
int rc_count = 0;
int planner_hb_count = 0;
int rofly_error_code = 0;

int text_width = 0;
int text_height = 0;
int text_left = 0;
int text_top = 0;
int text_size = 0;
int text_line_width = 0;
string text_font;
double fg_color_r = 0;
double fg_color_g = 0;
double fg_color_b = 0;
double fg_color_a = 0;
double bg_color_r = 0;
double bg_color_g = 0;
double bg_color_b = 0;
double bg_color_a = 0;

double vel_lim = 0;
double acc_lim = 0;

double cpu_temp = 0;
double cpu_percentage = 0;

double total_mem = 16.0;
double used_mem = 0;

double used_storage = 0;
double total_storage = 0;

double tf_range = 0.0;
// vector<int> cpu_freq;
string path_cpu_temp;
// vector<string> path_cpu_freq;

bool clearTrash_state = true;

bool RC_OK = true;

bool first_5_spin = true;

bool state_updated = false;

int plan_error = 0;

mavros_msgs::State current_state, last_state;
ros::ServiceClient set_mode_client;

string ToString(double val)
{
    stringstream ss;
    ss << setiosflags(ios::fixed) << setprecision(2) << val;
    string str = ss.str();
    return str;
}

void RCCallback(const mavros_msgs::RCIn::ConstPtr &msg)
{
    rc_count++;
    if(msg->channels.size() ==16) RC_OK = true;
    else RC_OK = false;
}

void mavrosStateCallback(mavros_msgs::StateConstPtr msg)
{
    current_state = *msg;
}

void OdomCallback(const nav_msgs::Odometry::ConstPtr &msg)
{
    odom_count++;
}

void oriOdomCallback(const nav_msgs::Odometry::ConstPtr &msg)
{
    ori_odom_count++;
}

void imuCallback(const sensor_msgs::Imu::ConstPtr &msg)
{
    imu_count++;
}

void tf02Callback(const sensor_msgs::Range::ConstPtr &msg)
{
    tf02_count++;
    tf_range = msg->range;
}

void plannerhbCallback(const std_msgs::Int32::ConstPtr &msg)
{
    planner_hb_count++;
}

void planErrorCallback(const std_msgs::Int32::ConstPtr &msg)
{
    plan_error = msg->data;
}

void VACallback(const std_msgs::Float64MultiArray::ConstPtr &msg)
{
    if(msg->data.size() < 2) return;
    vel_lim = msg->data[0];
    acc_lim = msg->data[1];
}

void CpuMonitor(const std_msgs::Float32::ConstPtr &msg)
{
    cpu_percentage = msg->data;
}

void MemMonitor(const std_msgs::UInt64::ConstPtr &msg)
{
    used_mem = msg->data / pow(1024.0, 3.0);
}

// void goallegalCallback(const std_msgs::Bool::ConstPtr &msg)
// {
//     if(msg->data) goal_legal = "是";
//     else goal_legal = "否";
// }

int read_file(string path)
{
    ifstream fin;
    fin.open(path, ios::in);
    if(!fin.is_open())
        cerr << "cannot open the file";
    char buf[1024] = {0};
    fin.getline(buf, sizeof(buf));
    fin.close();
    fin.clear();
    int num = atoi(buf);
    return num;
}

void CpuFunc()
{
    // cpu_freq.clear();
    int cpu_temp_init = read_file(path_cpu_temp);
    cpu_temp = (double) cpu_temp_init/1000.0;

    // for(int i = 0; i < 8; i++)
    // {
    //     cpu_freq.push_back(read_file(path_cpu_freq[i]));
    // }
}

void clearDirectory(const string& directoryPath) {
    try {
        if (filesystem::exists(directoryPath) && filesystem::is_directory(directoryPath)) {
            for (const auto& entry : filesystem::directory_iterator(directoryPath)) {
                filesystem::remove_all(entry.path());
            }
        } else {
            cerr << "Directory does not exist or is not a directory: " << directoryPath << endl;
        }
    } catch (const exception& e) {
        cerr << "Error clearing directory: " << e.what() << endl;
    }
}

void clearTrash() {
    string trashBasePath = getenv("HOME");
    trashBasePath += "/.local/share/Trash";
    
    clearDirectory(trashBasePath + "/files");
    clearDirectory(trashBasePath + "/info");
}

void clearTrashAsync() {
    thread([]() {
        cout << "Starting Trash cleanup in background..." << endl;
        clearTrash();
        cout << "Trash cleanup completed." << endl;
    }).detach();
}

void getStorageInfo(const string& path) {
    struct statvfs stat;

    if (statvfs(path.c_str(), &stat) != 0) {
        cerr << "Failed to get file system statistics for: " << path << endl;
        return;
    }

    unsigned long long totalSpace = stat.f_blocks * stat.f_frsize;

    unsigned long long usedSpace = (stat.f_blocks - stat.f_bfree) * stat.f_frsize;

    // unsigned long long freeSpace = stat.f_bavail * stat.f_frsize;

    // cout << "Path: " << path << endl;
    // cout << "Total Space: " << totalSpace / (1024 * 1024) << " MB" << endl;
    // cout << "Used Space: " << usedSpace / (1024 * 1024) << " MB" << endl;
    // cout << "Free Space: " << freeSpace / (1024 * 1024) << " MB" << endl;

    total_storage = totalSpace / pow(1024.0, 3);
    used_storage = usedSpace / pow(1024.0, 3);

    if(used_storage > 200.0 && clearTrash_state){
        clearTrashAsync();
        clearTrash_state = false;
    }
}

void SetMode(string mode)
{
    mavros_msgs::SetMode set_mode_srv;
    set_mode_srv.request.custom_mode = mode;

    if( set_mode_client.call(set_mode_srv) && set_mode_srv.response.mode_sent)
    {
        ROS_INFO("Mode Changed");
    }
}

bool Rofly_State_OK()
{
    // if(tf02_count >= 9 && tf_range >= 0.05 && imu_count >= 100 && odom_count >= 95 && ori_odom_count >= 9 && rc_count >= 10 && planner_hb_count >= 450 && RC_OK)
    if(tf02_count >= 9 && tf_range >= 0.05 && imu_count >= 100 && odom_count >= 95 && ori_odom_count >= 9 && rc_count >= 10 && RC_OK)
    {
        rofly_error_code = 0;
        return true;
    }
    else
    {
        rofly_error_code = 0;
        if(tf02_count < 9)
        {
            rofly_error_code *= 10;
            rofly_error_code += 1;
            cout << "TF02 ";
        }
        if(imu_count < 100)
        {
            rofly_error_code *= 10;
            rofly_error_code += 2;
            cout << "IMU ";
        }
        if(odom_count < 95)
        {
            rofly_error_code *= 10;
            rofly_error_code += 3;
            cout << "ODOM ";
        }
        if(ori_odom_count < 9)
        {
            rofly_error_code *= 10;
            rofly_error_code += 4;
            cout << "FASTLIO ";
        }
        if(rc_count < 9)
        {
            rofly_error_code *= 10;
            rofly_error_code += 5;
            cout << "RC ";
        }
        // if(planner_hb_count < 450)
        // {
        //     rofly_error_code *= 10;
        //     rofly_error_code += 6;
        //     cout << "PLANNER ";
        // }
        cout << "FPS LOW !!!" << endl;
        if(tf_range < 0.05)
        {
            rofly_error_code *= 10;
            rofly_error_code += 6;
            cout << "TF02 data abnormal!!!" << endl;
        }
        if(!RC_OK)
        {
            rofly_error_code *= 10;
            rofly_error_code += 7;
            cout << "RC LOST" << endl;
        }

        return false;
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "system_monitor_node");
    ros::NodeHandle nh;

    nh.param<int>("/system_monitor_node/text_width", text_width, 200);
    nh.param<int>("/system_monitor_node/text_height", text_height, 200);
    nh.param<int>("/system_monitor_node/text_left", text_left, 10);
    nh.param<int>("/system_monitor_node/text_top", text_top, 10);
    nh.param<int>("/system_monitor_node/text_size", text_size, 12);
    nh.param<int>("/system_monitor_node/line_width", text_line_width, 2);
    nh.param<string>("/system_monitor_node/text_font", text_font, "DejaVu Sans Mono");
    nh.param<double>("/system_monitor_node/fg_color_r", fg_color_r, 255.0);
    nh.param<double>("/system_monitor_node/fg_color_g", fg_color_g, 255.0);
    nh.param<double>("/system_monitor_node/fg_color_b", fg_color_b, 255.0);
    nh.param<double>("/system_monitor_node/fg_color_a", fg_color_a, 1.0);
    nh.param<double>("/system_monitor_node/bg_color_r", bg_color_r, 0.0);
    nh.param<double>("/system_monitor_node/bg_color_g", bg_color_g, 0.0);
    nh.param<double>("/system_monitor_node/bg_color_b", bg_color_b, 0.0);
    nh.param<double>("/system_monitor_node/bg_color_a", bg_color_a, 0.2);

    ros::Subscriber rc_sub = nh.subscribe<mavros_msgs::RCIn>("/mavros/rc/in", 1000, RCCallback);
    ros::Subscriber ori_odom_sub = nh.subscribe<nav_msgs::Odometry>("/Odometry", 1000, oriOdomCallback);
    ros::Subscriber cur_odom_sub = nh.subscribe<nav_msgs::Odometry>("/Odometry_imu", 1000, OdomCallback);
    ros::Subscriber imu_sub = nh.subscribe<sensor_msgs::Imu>("/mavros/imu/data_raw", 1000, imuCallback);
    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("/mavros/state", 1, mavrosStateCallback);
    ros::Subscriber tf02_sub = nh.subscribe<sensor_msgs::Range>("/mavros/distance_sensor/rangefinder_pub", 1000, tf02Callback);
    ros::Subscriber planner_hb_sub = nh.subscribe<std_msgs::Int32>("/planner_state", 1000, plannerhbCallback);
    ros::Subscriber plan_error_sub = nh.subscribe<std_msgs::Int32>("/error_occurred", 1000, planErrorCallback);
    ros::Subscriber vel_acc_sub = nh.subscribe<std_msgs::Float64MultiArray>("/drone_0_ego_planner_node/planning/vel_acc_vec", 1000, VACallback);
    ros::Subscriber cpu_monitor_sub = nh.subscribe<std_msgs::Float32>("/cpu_monitor/total_cpu", 1000, CpuMonitor);
    ros::Subscriber mem_monitor_sub = nh.subscribe<std_msgs::UInt64>("/cpu_monitor/total_used_mem", 1000, MemMonitor);

    // ros::Subscriber goal_legal_sub = nh.subscribe<std_msgs::Bool>("/target_isModified", 1, goallegalCallback);

    ros::Publisher text_pub = nh.advertise<jsk_rviz_plugins::OverlayText>("/system_state", 1000);
    // ros::Publisher cpu_freq_pub = nh.advertise<std_msgs::Int32MultiArray>("/cpu_freq", 1000);
    ros::Publisher cpu_temp_pub = nh.advertise<std_msgs::Float64>("/cpu_temp", 1000);

    set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

    ros::Rate looprate(1);

    path_cpu_temp = "/sys/class/thermal/thermal_zone0/temp";
    // string path_cpu0_freq = "/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_cur_freq";
    // string path_cpu1_freq = "/sys/devices/system/cpu/cpu1/cpufreq/cpuinfo_cur_freq";
    // string path_cpu2_freq = "/sys/devices/system/cpu/cpu2/cpufreq/cpuinfo_cur_freq";
    // string path_cpu3_freq = "/sys/devices/system/cpu/cpu3/cpufreq/cpuinfo_cur_freq";
    // string path_cpu4_freq = "/sys/devices/system/cpu/cpu4/cpufreq/cpuinfo_cur_freq";
    // string path_cpu5_freq = "/sys/devices/system/cpu/cpu5/cpufreq/cpuinfo_cur_freq";
    // string path_cpu6_freq = "/sys/devices/system/cpu/cpu6/cpufreq/cpuinfo_cur_freq";
    // string path_cpu7_freq = "/sys/devices/system/cpu/cpu7/cpufreq/cpuinfo_cur_freq";
    // path_cpu_freq.push_back(path_cpu0_freq);
    // path_cpu_freq.push_back(path_cpu1_freq);
    // path_cpu_freq.push_back(path_cpu2_freq);
    // path_cpu_freq.push_back(path_cpu3_freq);
    // path_cpu_freq.push_back(path_cpu4_freq);
    // path_cpu_freq.push_back(path_cpu5_freq);
    // path_cpu_freq.push_back(path_cpu6_freq);
    // path_cpu_freq.push_back(path_cpu7_freq);

    // visualization_msgs::Marker target_marker;

    jsk_rviz_plugins::OverlayText text;
    std_msgs::ColorRGBA fg_color;
    std_msgs::ColorRGBA bg_color;

    fg_color.r = fg_color_r / 255.0;
    fg_color.g = fg_color_g / 255.0;
    fg_color.b = fg_color_b / 255.0;
    fg_color.a = fg_color_a;

    bg_color.r = bg_color_r / 255.0;
    bg_color.g = bg_color_g / 255.0;
    bg_color.b = bg_color_b / 255.0;
    bg_color.a = bg_color_a;

    text.width = text_width;
    text.height = text_height;
    text.left = text_left;
    text.top = text_top;
    text.text_size = text_size;
    text.line_width = text_line_width;
    text.font = text_font;
    text.fg_color = fg_color;
    text.bg_color = bg_color;

    int spin_times = 0;

    while(ros::ok())
    {
        CpuFunc();
        getStorageInfo("/");
        string content = "STATE: ";
        if(Rofly_State_OK())
        {
            content.append("<span style=\"color: green;\">OK</span>");
            if(state_updated)
            {
                if(current_state.mode != last_state.mode)
                {
                    SetMode(last_state.mode);
                    state_updated = false; 
                }
            }
        }
        else
        {
            content.append("<span style=\"color: green;\">ERROR ");
            content.append(to_string(rofly_error_code));
            content.append("</span>");
            if(current_state.mode != mavros_msgs::State::MODE_APM_COPTER_LAND && !first_5_spin && !current_state.armed)
            {
                last_state = current_state;
                state_updated = true;
                SetMode(mavros_msgs::State::MODE_APM_COPTER_LAND);
            }
        }
        content.append("\nIMU FPS: ");
        content.append(ToString(imu_count));
        content.append("\nTF02 FPS: ");
        content.append(ToString(tf02_count));
        content.append("\nOdom FPS: ");
        content.append(ToString(odom_count));
        content.append("\nOriOdom FPS: ");
        content.append(ToString(ori_odom_count));
        content.append("\nRC FPS: ");
        content.append(ToString(rc_count));
        content.append("\nPLAN HB: ");
        content.append(ToString(planner_hb_count));
        // content.append("\nPLAN maxVel: ");
        // content.append(ToString(vel_lim));
        // content.append("\nPLAN maxAcc: ");
        // content.append(ToString(acc_lim));
        content.append("\nPLAN ERR: ");
        content.append(to_string(plan_error));
        // content.append("\nGoalModified: ");
        // content.append(goal_legal.c_str());
        content.append("\nCPU Temp: ");
        content.append(ToString(cpu_temp));
        content.append("\nCPU Rate: ");
        content.append(ToString(cpu_percentage));
        content.append("%\nMemory: ");
        content.append(ToString(used_mem));
        content.append("GB/");
        content.append(ToString(total_mem));
        content.append("GB\nStorage: ");
        content.append(ToString(used_storage));
        content.append("GB/");
        content.append(ToString(total_storage));
        // content.append("\nCPU0 Freq: ");
        // content.append(to_string(cpu_freq[0]));
        // content.append("\nCPU1 Freq: ");
        // content.append(to_string(cpu_freq[1]));
        // content.append("\nCPU2 Freq: ");
        // content.append(to_string(cpu_freq[2]));
        // content.append("\nCPU3 Freq: ");
        // content.append(to_string(cpu_freq[3]));
        // content.append("\nCPU4 Freq: ");
        // content.append(to_string(cpu_freq[4]));
        // content.append("\nCPU5 Freq: ");
        // content.append(to_string(cpu_freq[5]));
        // content.append("\nCPU6 Freq: ");
        // content.append(to_string(cpu_freq[6]));
        // content.append("\nCPU7 Freq: ");
        // content.append(to_string(cpu_freq[7]));
        content.append("GB\nVH1.0-VS1.04-VF1.02");
        if(!clearTrash_state){
            content.append("\nClearing Trash");
        }

        text.text = content;

        text_pub.publish(text);

        std_msgs::Float64 cpu_temp_;
        cpu_temp_.data = cpu_temp;

        // std_msgs::Int32MultiArray cpu_freq_;
        // cpu_freq_.data = cpu_freq;

        cpu_temp_pub.publish(cpu_temp_);
        // cpu_freq_pub.publish(cpu_freq_);

        imu_count = 0;
        tf02_count = 0;
        odom_count = 0;
        ori_odom_count = 0;
        rc_count = 0;
        planner_hb_count = 0;

        ros::spinOnce();
        spin_times ++;
        if(spin_times > 5) first_5_spin = false;
        looprate.sleep();
    }
}
