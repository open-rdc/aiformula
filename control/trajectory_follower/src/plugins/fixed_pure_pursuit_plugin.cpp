#include "trajectory_follower/plugins/fixed_pure_pursuit_plugin.hpp"

#include <algorithm>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>

#include "trajectory_follower/speed_path_lookup.hpp"
#include "utilities/utils.hpp"

namespace trajectory_follower
{

void FixedPurePursuitPlugin::initialize(
    const rclcpp::Logger &,
    const rclcpp::Clock::SharedPtr &,
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & params)
{
    lookahead_distance_ =
        params->get_parameter("pure_pursuit.fixed_lookahead_distance").as_double();

    steered_gain_ =
        params->get_parameter("pure_pursuit.steered_gain").as_double();

    wheelbase_ =
        params->get_parameter("wheelbase").as_double();

    steering_max_angle_rad_ =
        utils::dtor(params->get_parameter("steering_max.pos").as_double());

    velocity_preview_time_ =
        params->get_parameter("velocity_preview_time").as_double();
}

steered_drive_msg::msg::SteeredDrive FixedPurePursuitPlugin::computeCommand(
    const speed_path_msgs::msg::SpeedPath & path_in_base,
    double current_velocity)
{
    // 固定先読み距離
    const double lookahead_distance = lookahead_distance_;

    // 目標点の探索
    double target_x = 0.0;
    double target_y = 0.0;

    for (const auto & point : path_in_base.points)
    {
        const double x = point.pose.position.x;
        const double y = point.pose.position.y;

        if (x <= 0.0)
        {
            continue;
        }

        target_x = x;
        target_y = y;

        if (std::hypot(x, y) >= lookahead_distance)
        {
            break;
        }
    }

    // Pure Pursuitによる操舵角計算
    const double alpha = std::atan2(target_y, target_x);

    const double steer_angle =
        std::atan2(
            2.0 * wheelbase_ * std::sin(alpha),
            lookahead_distance);

    // 制御指令の生成
    steered_drive_msg::msg::SteeredDrive command;

    command.velocity =
        preview_point(
            path_in_base,
            current_velocity,
            velocity_preview_time_
        ).linear_velocity;

    command.steering_angle =
        std::clamp(
            steer_angle * steered_gain_,
            -steering_max_angle_rad_,
            steering_max_angle_rad_);

    return command;
}

}

PLUGINLIB_EXPORT_CLASS(
    trajectory_follower::FixedPurePursuitPlugin,
    trajectory_follower::ControllerPlugin)
