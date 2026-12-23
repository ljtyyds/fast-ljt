#include <stdio.h>
#include <stdlib.h>
#include <cstdlib>
#include <iostream>
#include <string>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <math.h>
#include <ros/ros.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Bool.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/RCIn.h>
#include <mavros_msgs/ParamSet.h>
#include <mavros_msgs/ParamGet.h>
#include <mavros_msgs/SetMode.h>
#include <jsk_rviz_plugins/OverlayText.h>
#include <vector>

using namespace std;

ros::ServiceClient param_set_client, param_get_client, set_mode_client;
bool current_mode_alt_hold = false;
bool current_mode_guided = false;
bool arm_flag = false;
bool param_updated = false;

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

jsk_rviz_plugins::OverlayText text;
ros::Publisher text_pub;

mavros_msgs::State current_state;
ros::Time last_recv, last_recv2;

bool land_mode = false;

bool timer_flag = true;
bool timer_flag2 = true;

bool rc_health = true;
int emer_code = 0;
int emer_count = 0;
int emer_count_thre = 0;

int ctrl_state = 0;

struct fcu_param
{
    string param_id;
    double manual_param;
    double guided_param;
    bool success = false;
};

vector<fcu_param> fcu_params_(3);

void SetMode(string state)
{
    mavros_msgs::SetMode emer_set_mode;
    emer_set_mode.request.custom_mode = state;
    if(current_state.mode != state && current_state.armed)
    {
        if( set_mode_client.call(emer_set_mode) && emer_set_mode.response.mode_sent)
        {
            ROS_INFO("EMERGENCY mode enabled");
        }
    }
}

void SetEmerMode(const ros::TimerEvent &)
{
    if(emer_code ==0 && rc_health) return;  // 状态正常且遥控器连接正常
    else if(!rc_health)
    {
        if(emer_code == 0 && current_state.mode != mavros_msgs::State::MODE_APM_COPTER_GUIDED)  // 遥控器断联，状态正常且不在自动模式下时，切换LAND模式
        {
            SetMode(mavros_msgs::State::MODE_APM_COPTER_LAND);
            emer_count = 0;
        }
        else if(emer_code == 0 && current_state.mode == mavros_msgs::State::MODE_APM_COPTER_GUIDED) // 遥控器断联，状态正常且在自动模式下
        {
            if(ctrl_state != 1) // 控制器执行指令时不切换模式
            {
                timer_flag = true;
                return;
            }
            else    // 若控制器在AUTO_HOVER状态下（无指令），等待5s，切换LAND模式
            {
                if(timer_flag)
                {
                    last_recv = ros::Time::now();
                    timer_flag = false;
                }
                else
                {
                    ros::Time t_cur = ros::Time::now();
                    if((t_cur - last_recv).toSec() >= 5.0)
                    {
                        SetMode(mavros_msgs::State::MODE_APM_COPTER_LAND);
                        emer_count = 0;
                        timer_flag = true;
                    }
                }
            }
        }
        else if(emer_code != 0) // 遥控器断联且状态异常
        {
            if(timer_flag2)
            {
                last_recv2 = ros::Time::now();
                timer_flag2 = false;
            }
            else
            {
                ros::Time t_cur2 = ros::Time::now();
                if((t_cur2 - last_recv2).toSec() >= 2.0)    // 2s内收到异常信号大于10次即切换定高模式，否则切换降落模式
                {
                    if(emer_count >= emer_count_thre) SetMode(mavros_msgs::State::MODE_APM_COPTER_ALT_HOLD);
                    else SetMode(mavros_msgs::State::MODE_APM_COPTER_LAND);

                    emer_count = 0;
                    emer_code = 0;
                    timer_flag2 = true;
                }
            }
        }
    }
    else
    {
        SetMode(mavros_msgs::State::MODE_APM_COPTER_ALT_HOLD); // 遥控器连接正常但状态异常时切换ALT_HOLD模式
        emer_count = 0;
        emer_code = 0;
    }
}

void PubText(string code, bool add_text)
{
    string content = "应急机制触发\n";
    content.append("错误码: ");
    content.append(code.c_str());
    if(add_text) text.text = content;
    else text.text.clear();
    text_pub.publish(text);
}

bool isEqual(double a, double b, double epsilon = 1e-5) {
    return std::fabs(a - b) < epsilon;
}

void param_set(string param_id_, double des_value_, bool& success_)
{
    mavros_msgs::ParamGet param_get_srv;
    param_get_srv.request.param_id = param_id_;

    if (param_get_client.call(param_get_srv)) {
        double current_value = param_get_srv.response.value.real;

        if (!isEqual(current_value, des_value_)) { // 仅当值不同时修改
            mavros_msgs::ParamSet param_set_srv;
            param_set_srv.request.param_id = param_id_;
            param_set_srv.request.value.integer = 0;
            param_set_srv.request.value.real = des_value_;

            if (param_set_client.call(param_set_srv) && param_set_srv.response.success) {
                ROS_INFO("Successfully set %s to %f", param_id_.c_str(), des_value_);
                success_ = true; // 标记参数已更新
            } else {
                ROS_WARN("Failed to set %s", param_id_.c_str());
                success_ = false; // 更新失败，下次仍需尝试
            }
        } else {
            success_ = true; // 当前值已是目标值，无需修改
        }
    } else {
        ROS_WARN("Failed to get %s", param_id_.c_str());
        success_ = false; // 获取失败，可能需要重试
    }
}

void StateCallback(const mavros_msgs::State::ConstPtr &msg)
{
    current_state = *msg;
    arm_flag = msg->armed;

    bool is_alt_hold = (msg->mode == "ALT_HOLD" || msg->mode == "CMODE(31)");
    bool is_guided = (msg->mode == "GUIDED");
    int target_value = is_alt_hold ? 2 : 6;

    if (current_mode_alt_hold != is_alt_hold || !param_updated) { 
        // 只有模式切换 或者 之前未成功修改参数 时，才继续执行
        current_mode_alt_hold = is_alt_hold;

        if(msg->mode != "ALT_HOLD") PubText("Normal", false);

        mavros_msgs::ParamGet param_get_srv;
        param_get_srv.request.param_id = "EK3_SRC1_POSZ";

        if (param_get_client.call(param_get_srv)) {
            int current_value = param_get_srv.response.value.integer;

            if (current_value != target_value) { // 仅当值不同时修改
                mavros_msgs::ParamSet param_set_srv;
                param_set_srv.request.param_id = "EK3_SRC1_POSZ";
                param_set_srv.request.value.integer = target_value;
                param_set_srv.request.value.real = static_cast<float>(target_value);

                if (param_set_client.call(param_set_srv) && param_set_srv.response.success) {
                    ROS_INFO("Successfully set EK3_SRC1_POSZ to %d", target_value);
                    param_updated = true; // 标记参数已更新
                } else {
                    ROS_WARN("Failed to set EK3_SRC1_POSZ");
                    param_updated = false; // 更新失败，下次仍需尝试
                }
            } else {
                param_updated = true; // 当前值已是目标值，无需修改
            }
        } else {
            ROS_WARN("Failed to get EK3_SRC1_POSZ");
            param_updated = false; // 获取失败，可能需要重试
        }
    }

    if(current_mode_guided != is_guided || !fcu_params_[0].success || !fcu_params_[1].success || !fcu_params_[2].success)
    {
        for(int i = 0; i < 3; i++)
        {
            param_set(fcu_params_[i].param_id, (is_guided ? fcu_params_[i].guided_param : fcu_params_[i].manual_param), fcu_params_[i].success);
        }
        current_mode_guided = is_guided;
    }
}

void SignalCallback(const std_msgs::Int32::ConstPtr &msg)
{
    if(current_state.mode == "Acro" && land_mode && current_state.armed)
    {
        int i = msg->data;
        emer_code = i;
        switch (i)
        {
        case 0:
            ROS_INFO("Current State Normal.");
            PubText("Normal", false);
            break;
        case 20:
            ROS_WARN("Emergency Situation 3: ODOM Break Checked!!!");
            // SetEmerMode();
            PubText("ODOM", true);
            break;
        case 23:
            ROS_WARN("Emergency Situation 6: SLAM P High!!!");
            // SetEmerMode();
            PubText("P", true);
            break;
        case 24:
            ROS_WARN("Emergency Situation 7: SLAM P_VEL High!!!");
            // SetEmerMode();
            PubText("P_VEL", true);
            break;
        }
    }
    else if(current_state.armed)
    {
        int i = msg->data;
        emer_code = i;
        switch (i)
        {
        case 0:
            ROS_INFO("Current State Normal.");
            PubText("Normal", false);
            break;
        case 10:
            ROS_WARN("Emergency Situation 1: Lidar Break Checked!!!");
            // SetEmerMode();
            PubText("LID", true);
            break;
        case 11:
            ROS_WARN("Emergency Situation 2: IMU Break Checked!!!");
            // SetEmerMode();
            PubText("IMU", true);
            break;
        case 20:
            ROS_WARN("Emergency Situation 3: ODOM Break Checked!!!");
            // SetEmerMode();
            PubText("ODOM", true);
            break;
        case 21:
            ROS_WARN("Emergency Situation 4: SLAM Velocity High!!!");
            // SetEmerMode();
            PubText("Vel", true);
            break;
        case 22:
            ROS_WARN("Emergency Situation 5: SLAM Acceleration High!!!");
            // SetEmerMode();
            PubText("Acc", true);
            break;
        case 23:
            ROS_WARN("Emergency Situation 6: SLAM P High!!!");
            // SetEmerMode();
            PubText("P", true);
            break;
        case 24:
            ROS_WARN("Emergency Situation 7: SLAM P_VEL High!!!");
            // SetEmerMode();
            PubText("P_VEL", true);
            break;
        }
    }
    emer_count++;
}

void RCHealthCallback(const std_msgs::Bool::ConstPtr &msg)
{
    rc_health = msg->data;
}

void modeCallback(const std_msgs::Bool::ConstPtr &msg){
    if(msg->data){
        land_mode = false;
    }else {
        land_mode = true;
    }
}

void CtrlCallback(const std_msgs::Int32::ConstPtr &msg)
{
    ctrl_state = msg->data;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "mode_trans_node");
    ros::NodeHandle nh;

    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("/mavros/state", 1000, StateCallback);
    ros::Subscriber emer_state_sub = nh.subscribe<std_msgs::Int32>("/emer_state", 1, SignalCallback);
    ros::Subscriber mode_sub = nh.subscribe("/rofly/ground_air_flag", 100, modeCallback);
    ros::Subscriber rc_health_sub = nh.subscribe("/rofly/rc_health_flag", 100, RCHealthCallback);
    ros::Subscriber ctrl_state_sub = nh.subscribe("/ctrl_state", 100, CtrlCallback);
    text_pub = nh.advertise<jsk_rviz_plugins::OverlayText>("/emer_info", 1000);

    param_set_client = nh.serviceClient<mavros_msgs::ParamSet>("/mavros/param/set");
    param_get_client = nh.serviceClient<mavros_msgs::ParamGet>("/mavros/param/get");
    set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

    ros::Timer SetModeTimer = nh.createTimer(ros::Duration(0.1), SetEmerMode);

    nh.param<int>("/mode_trans_node/text_width", text_width, 200);
    nh.param<int>("/mode_trans_node/text_height", text_height, 200);
    nh.param<int>("/mode_trans_node/text_left", text_left, 10);
    nh.param<int>("/mode_trans_node/text_top", text_top, 10);
    nh.param<int>("/mode_trans_node/text_size", text_size, 12);
    nh.param<int>("/mode_trans_node/line_width", text_line_width, 2);
    nh.param<string>("/mode_trans_node/text_font", text_font, "DejaVu Sans Mono");
    nh.param<double>("/mode_trans_node/fg_color_r", fg_color_r, 255.0);
    nh.param<double>("/mode_trans_node/fg_color_g", fg_color_g, 255.0);
    nh.param<double>("/mode_trans_node/fg_color_b", fg_color_b, 255.0);
    nh.param<double>("/mode_trans_node/fg_color_a", fg_color_a, 1.0);
    nh.param<double>("/mode_trans_node/bg_color_r", bg_color_r, 0.0);
    nh.param<double>("/mode_trans_node/bg_color_g", bg_color_g, 0.0);
    nh.param<double>("/mode_trans_node/bg_color_b", bg_color_b, 0.0);
    nh.param<double>("/mode_trans_node/bg_color_a", bg_color_a, 0.2);
    nh.param<int>("/mode_trans_node/emer_count_thre", emer_count_thre, 10);

    nh.param<double>("/mode_trans_node/psc_posxy_p_manual", fcu_params_[0].manual_param, 1.2);
    nh.param<double>("/mode_trans_node/psc_velxy_p_manual", fcu_params_[1].manual_param, 2.2);
    nh.param<double>("/mode_trans_node/psc_velxy_i_manual", fcu_params_[2].manual_param, 0.5);
    nh.param<double>("/mode_trans_node/psc_posxy_p_guided", fcu_params_[0].guided_param, 2.0);
    nh.param<double>("/mode_trans_node/psc_velxy_p_guided", fcu_params_[1].guided_param, 6.0);
    nh.param<double>("/mode_trans_node/psc_velxy_i_guided", fcu_params_[2].guided_param, 0.02);

    fcu_params_[0].param_id = "PSC_POSXY_P";
    fcu_params_[1].param_id = "PSC_VELXY_P";
    fcu_params_[2].param_id = "PSC_VELXY_I";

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

    ros::spin();

}