#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <filesystem>
#include <iostream>
#include <fstream>
#include <regex>
#include <algorithm>
#include <vector>
#include <ctime>
#include <cstdlib> // for system()
#include <mavros_msgs/RCIn.h>
#include <mavros_msgs/State.h>
#include <jsk_rviz_plugins/OverlayText.h>
#include <string>
#include <std_msgs/Int16MultiArray.h>
#include <fstream>
#include <chrono>

namespace fs = std::filesystem;

class USBHandler {
public:
    USBHandler() {
        // 初始化节点和定时器
        ros::NodeHandle nh("~");
        // check_timer_ = nh.createTimer(ros::Duration(3.0), &USBHandler::checkUSB, this);
        node_monitor_timer_ = nh.createTimer(ros::Duration(1.0), &USBHandler::NodeMonitorCallback, this);
        rc_sub_ = nh.subscribe("/mavros/rc/in", 1, &USBHandler::RCCallback, this);
        stop_sig_sub_ = nh.subscribe("/stop_sig", 1, &USBHandler::StopSigCallback, this);
        state_sub_ = nh.subscribe("/mavros/state", 1, &USBHandler::StateCallback, this);
        // stop_state_sub_ = nh.subscribe("/stop_state", 1, &USBHandler::StopStateCallback, this);

        text_pub_ = nh.advertise<jsk_rviz_plugins::OverlayText>("/Udisk_copy_info", 1000);

        home_path_ = fs::path(getenv("HOME"));
        PCD_path_ = home_path_ / "Rofly_Software/fast_lio_rofly/src/FAST_LIO/PCD";

        nh.param<int>("text_width", text_width, 200);
        nh.param<int>("text_height", text_height, 200);
        nh.param<int>("text_left", text_left, 10);
        nh.param<int>("text_top", text_top, 10);
        nh.param<int>("text_size", text_size, 12);
        nh.param<int>("line_width", text_line_width, 2);
        nh.param<std::string>("text_font", text_font, "DejaVu Sans Mono");
        nh.param<double>("fg_color_r", fg_color_r, 255.0);
        nh.param<double>("fg_color_g", fg_color_g, 255.0);
        nh.param<double>("fg_color_b", fg_color_b, 255.0);
        nh.param<double>("fg_color_a", fg_color_a, 1.0);
        nh.param<double>("bg_color_r", bg_color_r, 0.0);
        nh.param<double>("bg_color_g", bg_color_g, 0.0);
        nh.param<double>("bg_color_b", bg_color_b, 0.0);
        nh.param<double>("bg_color_a", bg_color_a, 0.2);

        ros::Duration(1.0).sleep(); // 防止启动时遗漏
    }

private:
    ros::Timer node_monitor_timer_;
    ros::Subscriber rc_sub_, stop_sig_sub_, state_sub_;
    ros::Publisher text_pub_;
    fs::path home_path_;
    fs::path PCD_path_;
    fs::path usb_path_;
    fs::path target_path_;

    jsk_rviz_plugins::OverlayText content;

    bool bag_state = true;
    bool SLAM_state = true;
    bool stop_sig = false;
    bool bag_copy_state = true;
    bool PCD_copy_state = true;
    bool pub_once = true;
    bool stop_state_pub_flag = false;

    bool cf_change_flag = false;
    bool last_cf_first_flag = true;
    int chan_cf = 0;
    int last_chan_cf = 0;

    mavros_msgs::State mavros_state;

    int text_width = 0;
    int text_height = 0;
    int text_left = 0;
    int text_top = 0;
    int text_size = 0;
    int text_line_width = 0;
    std::string text_font;
    double fg_color_r = 0;
    double fg_color_g = 0;
    double fg_color_b = 0;
    double fg_color_a = 0;
    double bg_color_r = 0;
    double bg_color_g = 0;
    double bg_color_b = 0;
    double bg_color_a = 0;

    void copyFilesWithProgress(const std::vector<fs::path>& bag_files, const fs::path& target_path_)
    {
        for (const auto& file : bag_files) {
            try {
                fs::path dest = target_path_ / file.filename();
                std::ifstream src(file, std::ios::binary);
                std::ofstream dst(dest, std::ios::binary);

                if (!src.is_open() || !dst.is_open()) {
                    throw std::runtime_error("Failed to open source or destination file");
                }

                const auto total_size = fs::file_size(file);
                std::vector<char> buffer(4 * 1024 * 1024); // 4MB buffer
                size_t copied = 0;

                auto start_time = std::chrono::steady_clock::now();
                auto last_publish_time = start_time;

                while (src) {
                    src.read(buffer.data(), buffer.size());
                    std::streamsize bytes_read = src.gcount();
                    dst.write(buffer.data(), bytes_read);
                    copied += bytes_read;

                    auto now = std::chrono::steady_clock::now();
                    double elapsed_since_last_pub = std::chrono::duration<double>(now - last_publish_time).count();

                    if (elapsed_since_last_pub >= 0.5 || copied == total_size) {
                        double progress = (double)copied / total_size * 100.0;
                        double seconds = std::chrono::duration<double>(now - start_time).count();
                        double speed_MBps = (copied / (1024.0 * 1024.0)) / seconds;

                        content.text = "复制中: " + file.filename().string() +
                                       "\n进度: " + std::to_string(int(progress)) + "%" +
                                       "\n速度: " + std::to_string(speed_MBps).substr(0, 5) + " MB/s";
                        text_pub_.publish(content);

                        last_publish_time = now;
                    }
                }

                ROS_INFO_STREAM("Successfully Copied " << file.filename());
                content.text = "成功复制文件: \n" + file.filename().string();
                text_pub_.publish(content);

            } catch (const std::exception& e) {
                ROS_ERROR_STREAM("Failed to copy file: " << file.filename() << " Reason: " << e.what());
                content.text = "文件复制失败: \n" + file.filename().string();
                text_pub_.publish(content);
                bag_copy_state = false;
            }
        }
    }

    void renameScanPcdWithLimit() {
        const std::string directoryPath = "/home/fast/Rofly_Software2/src/rofly-software2/fast_lio_rofly/FAST_LIO/PCD";
        const int maxAllowed = 20;
        fs::path dirPath(directoryPath);

        if (!fs::exists(dirPath) || !fs::is_directory(dirPath)) {
            std::cerr << "Invalid directory path: " << directoryPath << std::endl;
            return;
        }

        fs::path scanFilePath = dirPath / "scans.pcd";

        // 检查是否存在 scans.pcd 文件
        if (!fs::exists(scanFilePath)) {
            std::cerr << "scans.pcd not found in " << directoryPath << std::endl;
            return;
        }

        // 查找以 "Rofly-PCD-" 开头的 .pcd 文件
        std::regex roflyPattern(R"(Rofly-PCD-(\d+)\.pcd)");
        std::vector<int> fileNumbers;

        for (const auto& entry : fs::directory_iterator(dirPath)) {
            if (entry.is_regular_file()) {
                std::string fileName = entry.path().filename().string();
                std::smatch match;
                if (std::regex_match(fileName, match, roflyPattern)) {
                    int number = std::stoi(match[1].str());
                    fileNumbers.push_back(number);
                }
            }
        }

        // 排序以获取最大编号
        std::sort(fileNumbers.begin(), fileNumbers.end());
        int maxNumber = fileNumbers.empty() ? 0 : fileNumbers.back();

        if (maxNumber >= maxAllowed) {
            // 删除 Rofly-PCD-1.pcd
            fs::path fileToDelete = dirPath / "Rofly-PCD-1.pcd";
            if (fs::exists(fileToDelete)) {
                try {
                    fs::remove(fileToDelete);
                    std::cout << "Deleted " << fileToDelete.filename() << std::endl;
                } catch (const fs::filesystem_error& e) {
                    std::cerr << "Error deleting file: " << e.what() << std::endl;
                    return;
                }
            }

            // 文件编号依次前移
            for (size_t i = 1; i < fileNumbers.size(); ++i) {
                fs::path oldPath = dirPath / ("Rofly-PCD-" + std::to_string(fileNumbers[i]) + ".pcd");
                fs::path newPath = dirPath / ("Rofly-PCD-" + std::to_string(fileNumbers[i] - 1) + ".pcd");
                try {
                    fs::rename(oldPath, newPath);
                    std::cout << "Renamed " << oldPath.filename() << " to " << newPath.filename() << std::endl;
                } catch (const fs::filesystem_error& e) {
                    std::cerr << "Error renaming file: " << e.what() << std::endl;
                    return;
                }
            }

            maxNumber = maxAllowed - 1; // 最大编号调整为上限 - 1
        }

        // 重命名 scans.pcd
        fs::path newFilePath = dirPath / ("Rofly-PCD-" + std::to_string(maxNumber + 1) + ".pcd");
        try {
            fs::rename(scanFilePath, newFilePath);
            std::cout << "Renamed scans.pcd to " << newFilePath.filename() << std::endl;
        } catch (const fs::filesystem_error& e) {
            std::cerr << "Error renaming file: " << e.what() << std::endl;
        }
    }

    // 定时检测挂载的U盘
    void checkUSB() {
        std::string media_path = "/media/" + std::string(getenv("USER"));

        for (const auto& entry : fs::directory_iterator(media_path)) {
            if (fs::is_directory(entry)) {
                usb_path_ = entry.path();
                // ROS_INFO_STREAM("检测到U盘挂载路径: " << usb_path_);
                ROS_INFO_STREAM("Checked Udisk path: " << usb_path_);
                return;
            }
        }
        // ROS_WARN("未检测到挂载的U盘。");
        ROS_WARN("No Udisk checked");
        usb_path_.clear();
    }

    // 创建目标文件夹
    void createTargetDirectory() {
        if (usb_path_.empty()) return;

        // 获取当前时间戳并创建文件夹
        std::time_t now = std::time(nullptr);
        std::string folder_name = "rofly-bags-" + std::to_string(now);
        target_path_ = usb_path_ / folder_name;

        if (!fs::exists(target_path_)) {
            fs::create_directory(target_path_);
            // ROS_INFO_STREAM("创建目标文件夹: " << target_path_);
            ROS_INFO_STREAM("Create target folder: " << target_path_);
        }
    }

    bool isNodeActive(const std::string& nodeName) {
        ros::V_string nodeNames;

        // 获取当前活动的节点列表
        if (ros::master::getNodes(nodeNames)) {
            // 检查目标节点是否在活动节点列表中
            return std::find(nodeNames.begin(), nodeNames.end(), nodeName) != nodeNames.end();
        }
        return false; // 查询失败或节点未找到
    }

    void NodeMonitorCallback(const ros::TimerEvent&)
    {
        if(isNodeActive("/bag_record")) bag_state = true;
        else bag_state = false;

        // if(isNodeActive("/laserMapping")) SLAM_state = true;
        // else SLAM_state = false;
    }

    void StateCallback(const mavros_msgs::State::ConstPtr& msg)
    {
        mavros_state = *msg;
    }

    // 监听回调，处理文件复制
    void RCCallback(const mavros_msgs::RCIn::ConstPtr& msg) {
        if(msg->channels.size() < 16) return;
        chan_cf = msg->channels[8];
        if(last_cf_first_flag)
        {
            last_chan_cf = chan_cf;
            last_cf_first_flag = false;
        }

        cf_change_flag = last_chan_cf == chan_cf ? false : true;
        last_chan_cf = chan_cf;

        if(cf_change_flag && !mavros_state.armed) CopyFunc();
    }

    // void BagStateCallback(const std_msgs::Bool::ConstPtr& msg){
    //     bag_state = msg->data;
    //     if(!bag_state && pub_once)
    //     {
    //         content.text = "bag已停止录制";
    //         text_pub_.publish(content);
    //         pub_once = false;
    //     }
    // }

    // void StopStateCallback(const std_msgs::Int16MultiArray::ConstPtr& msg){
    //     if(msg->data.size() < 2) return;
    //     std::string str1, str2;
    //     bag_state = msg->data[0];
    //     PCD_state = msg->data[1];

    //     if(bag_state == 0) str1 = "bag录制已停止\n";
    //     else if(bag_state == -1) str1 = "bag正在停止中\n";
    //     else str1 = "bag录制停止失败\n";

    //     if(PCD_state == 0) str2 = "建图程序已停止";
    //     else if(PCD_state == -1) str2 = "建图正在停止中";
    //     else str1 = "建图程序停止失败";

    //     content.text = str1 + str2;

    //     if(stop_state_pub_flag) text_pub_.publish(content);
    //     if(bag_state == 0 && PCD_state == 0) stop_state_pub_flag = false;
    //     if(PCD_state == 0) renameScanPcdWithLimit();
    // }

    void StopSigCallback(const std_msgs::Bool::ConstPtr& msg){
        stop_sig = msg->data;
        if(stop_sig && pub_once)
        {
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

            content.width = text_width;
            content.height = text_height;
            content.left = text_left;
            content.top = text_top;
            content.text_size = text_size;
            content.line_width = text_line_width;
            content.font = text_font;
            content.fg_color = fg_color;
            content.bg_color = bg_color;
            content.text_size = text_size;
            content.line_width = text_line_width;
            content.font = text_font;
            content.fg_color = fg_color;
            content.bg_color = bg_color;
            
            content.text = "正在停止录制";
            text_pub_.publish(content);
            pub_once = false;
            stop_state_pub_flag = true;
        }

        if(stop_state_pub_flag)
        {
            std::string str1;
            if(bag_state) str1 = "bag录制停止中\n";
            else str1 = "bag录制已停止\n";
            // if(SLAM_state) str2 = "建图程序停止中";
            // else str2 = "建图程序已停止";

            content.text = str1;
            text_pub_.publish(content);

            // if(!bag_state && !SLAM_state) stop_state_pub_flag = false;
            if(!bag_state) stop_state_pub_flag = false;
            // if(!SLAM_state) renameScanPcdWithLimit();
        }
    }

    void CopyFunc(){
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

        content.width = text_width;
        content.height = text_height;
        content.left = text_left;
        content.top = text_top;
        content.text_size = text_size;
        content.line_width = text_line_width;
        content.font = text_font;
        content.fg_color = fg_color;
        content.bg_color = bg_color;
        content.text_size = text_size;
        content.line_width = text_line_width;
        content.font = text_font;
        content.fg_color = fg_color;
        content.bg_color = bg_color;
        bag_copy_state = true;
        PCD_copy_state = true;

        checkUSB();

        if (usb_path_.empty()) {
            // ROS_WARN("未触发复制操作或无目标路径！");
            ROS_WARN("No target path!");
            content.text = "未检测到USB挂载";
            text_pub_.publish(content);
            return;
        }

        if(bag_state){
            ROS_WARN("Current bag not stopped!");
            content.text = "当前未停止录制\n请先停止录制";
            text_pub_.publish(content);
            return;
        }

        // if(SLAM_state){
        //     ROS_WARN("SLAM not stopped!");
        //     content.text = "当前未停止建图\n请先停止建图";
        //     text_pub_.publish(content);
        //     return;
        // }

        createTargetDirectory();

        // 查找主目录下的.bag文件
        std::vector<fs::path> bag_files;
        for (const auto& entry : fs::directory_iterator(home_path_)) {
            if (entry.path().extension() == ".bag" || entry.path().extension() == ".active") {
                bag_files.push_back(entry.path());
            }
        }

        if (bag_files.empty()) {
            // ROS_WARN("主目录下没有找到.bag文件。");
            ROS_WARN("No bag files found under HOME path");
            content.text = "未找到bag文件";
            text_pub_.publish(content);
            return;
        }

        // ROS_INFO_STREAM("开始复制 " << bag_files.size() << " 个.bag文件到: " << target_path_);
        ROS_INFO_STREAM("Copying " << bag_files.size() << " bags to " << target_path_);
        content.text = "开始复制" + std::to_string(bag_files.size()) + "个bag";
        text_pub_.publish(content);
        // for (const auto& file : bag_files) {
        //     try {
        //         fs::copy_file(file, target_path_ / file.filename(), fs::copy_options::overwrite_existing);
        //         // ROS_INFO_STREAM("文件复制完成: " << file.filename());
        //         ROS_INFO_STREAM("Successfully Copied " << file.filename());
        //         content.text = "成功复制文件: \n" + file.filename().string();
        //         text_pub_.publish(content);
        //     } catch (const fs::filesystem_error& e) {
        //         ROS_ERROR_STREAM("Failed to copy bags" << e.what());
        //         content.text = "文件复制失败: \n" + file.filename().string();
        //         text_pub_.publish(content);
        //         bag_copy_state = false;
        //     }
        // }
        copyFilesWithProgress(bag_files, target_path_);
        // 将源文件移到回收站
        if(bag_copy_state) {
            content.text = "bag文件复制完成\n源文件转入回收站";
            text_pub_.publish(content);
            moveFilesToTrash(bag_files);
        }

        // // 查找PCD文件
        // std::vector<fs::path> PCD_files;
        // for (const auto& entry : fs::directory_iterator(PCD_path_)) {
        //     if (entry.path().extension() == ".pcd") {
        //         PCD_files.push_back(entry.path());
        //     }
        // }

        // if (PCD_files.empty()) {
        //     // ROS_WARN("指定目录下没有找到.pcd文件。");
        //     ROS_WARN("No PCD files found under HOME path");
        //     content.text = "未找到PCD文件";
        //     text_pub_.publish(content);
        //     return;
        // }

        // ROS_INFO_STREAM("Copying " << PCD_files.size() << " PCDs to " << target_path_);
        // content.text = "开始复制" + std::to_string(PCD_files.size()) + "个PCD";
        // text_pub_.publish(content);
        // for (const auto& file : PCD_files) {
        //     try {
        //         std::string command = "chmod 777 " + file.string(); // permission 
        //         int result = std::system(command.c_str());
        //         fs::copy_file(file, target_path_ / file.filename(), fs::copy_options::overwrite_existing);
        //         // ROS_INFO_STREAM("文件复制完成: " << file.filename());
        //         ROS_INFO_STREAM("Successfully Copied " << file.filename());
        //         content.text = "成功复制文件: \n" + file.filename().string();
        //         text_pub_.publish(content);
        //     } catch (const fs::filesystem_error& e) {
        //         ROS_ERROR_STREAM("Failed to copy PCDs" << e.what());
        //         content.text = "文件复制失败: \n" + file.filename().string();
        //         text_pub_.publish(content);
        //         PCD_copy_state = false;
        //     }
        // }
        // // 将源文件移到回收站
        // if(PCD_copy_state) {
        //     content.text = "PCD文件复制完成\n源文件转入回收站";
        //     text_pub_.publish(content);
        //     moveFilesToTrash(PCD_files);
        // }
    }

    // 将文件移动到回收站
    void moveFilesToTrash(const std::vector<fs::path>& files) {
        for (const auto& file : files) {
            std::string command = "gio trash \"" + file.string() + "\"";
            int result = system(command.c_str());
            if (result == 0) {
                // ROS_INFO_STREAM("文件已移动到回收站: " << file.filename());
                ROS_INFO_STREAM("Original bag moved to Trash: " << file.filename());
            } else {
                // ROS_ERROR_STREAM("文件移动到回收站失败: " << file.filename());
                ROS_ERROR_STREAM("Failed to move original bag to Trash: " << file.filename());
            }
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "usb_handler");
    USBHandler handler;
    ros::spin();
    return 0;
}
