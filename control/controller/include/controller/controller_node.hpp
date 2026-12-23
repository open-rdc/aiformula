#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/char.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <string>
#include "steered_drive_msg/msg/steered_drive.hpp"

#include "utilities/utils.hpp"
#include "controller/visibility_control.h"

namespace controller{

class Controller : public rclcpp::Node {
public:
    CONTROLLER_PUBLIC
    explicit Controller(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

    CONTROLLER_PUBLIC
    explicit Controller(const std::string& name_space, const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr _subscription_joy;

    void _subscriber_callback_joy(const sensor_msgs::msg::Joy::ConstSharedPtr msg);
    void publish_nav_cmd(const std::string& command);
    void request_set_lane(bool is_left);

    rclcpp::Publisher<steered_drive_msg::msg::SteeredDrive>::SharedPtr publisher_vel;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr publisher_restart;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr publisher_autonomous;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_nav_cmd;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr publisher_lane_switch_flag;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr client_set_lane;

    rclcpp::QoS _qos = rclcpp::QoS(10);

    const double linear_max_vel;
    const double steering_max_angle;

    bool is_autonomous = false;

    utils::UpEdge upedge_share;
    utils::UpEdge upedge_options;
    utils::UpEdge upedge_cross;
    utils::UpEdge upedge_circle;
    utils::UpEdge upedge_rectangles;
    utils::UpEdge upedge_l1;
    utils::UpEdge upedge_r1;
    utils::UpEdge upedge_l2;
    utils::DownEdge downedge_l1;
    utils::DownEdge downedge_r1;
    utils::DownEdge downedge_l2;

    enum class Axes{
        L_x,
        L_y,
        R_x,
	L2,
	R2,
        R_y,
        left_and_right,
        up_and_down
    };
    enum class Buttons{
        Cross,
        Circle,
        Triangle,
        Rectangles,
        L1,
        R1,
        L2,
	R2,
	Share,
	Options,
        PS,
        L3,
        R3
    };

};

}  // namespace controller
