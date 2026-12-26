#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <utility>
#include <memory>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <humanoid_interfaces/msg/imu_msg.hpp>

#include "Pitch_MCL_constrain.hpp"

class ImuSubscriber : public rclcpp::Node
{
public:
    using ImuMsg = humanoid_interfaces::msg::ImuMsg;

    explicit ImuSubscriber(std::optional<PitchMclConstraint> pitch_constraint = std::nullopt);
    bool takeImuUpdate(double& yaw_deg, double& dyaw_rad, bool& use_pitch_odometry);

    std::optional<double> yawAtImageStamp(std::int64_t stamp_ns);

private:
    void ImuCallback(const ImuMsg& msg);

    rclcpp::Subscription<ImuMsg>::SharedPtr imu_subscription_;
    std::mutex imu_mutex_;
    std::optional<PitchMclConstraint> pitch_constraint_;

    // /Imu has no header. Samples use the subscriber ROS receipt time.
    std::deque<std::pair<std::int64_t, double>> yaw_history_;
    double previous_yaw_deg_ = 0.0;
    double latest_yaw_deg_ = 0.0;
    double pending_dyaw_rad_ = 0.0;
    bool has_previous_yaw_ = false;
    bool has_new_imu_ = false;
};
