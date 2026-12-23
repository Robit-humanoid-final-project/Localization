#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <humanoid_interfaces/msg/vs_command.hpp>
#include <humanoid_interfaces/msg/nav_command.hpp>

struct VisionAlinState
{
    int vision_mode = 0;
    double duration = 0.0;
    bool has_target = false;
    double target_x = 0.0;
    double target_y = 0.0;
    std::uint64_t sequence = 0;
};

class VisionAlinModeSubscriber : public rclcpp::Node
{
public:
    VisionAlinModeSubscriber();
    VisionAlinState getState();
    void resetTarget();

private:
    using VSCommand = humanoid_interfaces::msg::VSCommand;
    using NavCommand = humanoid_interfaces::msg::NavCommand;

    void visionModeCallback(const VSCommand& msg);
    void navCommandCallback(const NavCommand& msg);

    rclcpp::Subscription<VSCommand>::SharedPtr vision_subscription_;
    rclcpp::Subscription<NavCommand>::SharedPtr nav_subscription_;
    std::mutex mutex_;
    VisionAlinState state_;
    std::chrono::steady_clock::time_point alin_start_;
};
