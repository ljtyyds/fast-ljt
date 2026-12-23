#include <ros/ros.h>
#include <mavros_msgs/Mavlink.h>
#include <std_msgs/Bool.h>
#include <mavlink/v2.0/common/mavlink.h>
// #include <mavlink/v2.0/common/mavlink_msg_sys_status.h>
#include <cstring>

ros::Publisher flag_pub, rc_health_pub;
bool rc_connected_ = true;
int rc_lost_thre = 10;
int rc_lost_count = 0;

void mavlinkCallback(const mavros_msgs::Mavlink::ConstPtr& msg) {
    if (msg->msgid == MAVLINK_MSG_ID_HEARTBEAT)
    {
        mavlink_message_t mav_msg;
        mav_msg.magic = msg->magic;
        mav_msg.len = msg->len;
        mav_msg.seq = msg->seq;
        mav_msg.sysid = msg->sysid;
        mav_msg.compid = msg->compid;
        mav_msg.msgid = msg->msgid;
        mav_msg.checksum = msg->checksum;

        // 拷贝 payload
        const uint8_t* payload_ptr = reinterpret_cast<const uint8_t*>(msg->payload64.data());
        memcpy(mav_msg.payload64, payload_ptr, sizeof(uint64_t) * ((msg->len + 7) / 8));

        // 解码 HEARTBEAT
        mavlink_heartbeat_t hb;
        mavlink_msg_heartbeat_decode(&mav_msg, &hb);

        // ground_air_flag == true 表示空中，取 TEST_ENABLED 位（0x20）
        bool is_air = (hb.base_mode & MAV_MODE_FLAG_TEST_ENABLED);

        std_msgs::Bool flag_msg;
        flag_msg.data = is_air;
        flag_pub.publish(flag_msg);

        ROS_INFO_STREAM("HEARTBEAT: base_mode = " << static_cast<int>(hb.base_mode)
                        << ", ground_air_flag (is_air) = " << (is_air ? "AIR" : "GROUND"));
    }
    else if(msg->msgid == MAVLINK_MSG_ID_SYS_STATUS)
    {
        mavlink_sys_status_t sys_status;
        mavlink_message_t mmsg;
        std::copy(msg->payload64.begin(), msg->payload64.end(), mmsg.payload64);
        mmsg.msgid = msg->msgid;

        mavlink_msg_sys_status_decode(&mmsg, &sys_status);

        // RC RECEIVER健康状态第 17 位
        bool rc_healthy = (sys_status.onboard_control_sensors_health & MAV_SYS_STATUS_SENSOR_RC_RECEIVER);

        if (!rc_healthy) {
            rc_lost_count++;
        } else {
            rc_lost_count = 0; // 只要健康立刻清零
        }

        if (rc_healthy != rc_connected_ && rc_lost_count >= rc_lost_thre) {
            rc_connected_ = rc_healthy;
            ROS_WARN("RC signal LOST");
        }
        if (!rc_connected_ && rc_lost_count == 0) {
            rc_connected_ = true;
            ROS_WARN("RC signal RESTORED");
        }
        std_msgs::Bool rc_health;
        rc_health.data = rc_connected_;
        rc_health_pub.publish(rc_health);
    }
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "rofly_monitor_node");
    ros::NodeHandle nh;

    flag_pub = nh.advertise<std_msgs::Bool>("/rofly/ground_air_flag", 10);
    rc_health_pub = nh.advertise<std_msgs::Bool>("/rofly/rc_health_flag", 10);

    ros::Subscriber sub = nh.subscribe("/mavlink/from", 50, mavlinkCallback);

    ros::spin();
    return 0;
}
