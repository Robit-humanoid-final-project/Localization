#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <humanoid_interfaces/msg/vision2_local_observ.hpp>

#include "vision_observation.hpp"
#include "landmark_jump_filter.hpp"

struct GoalLandmarkFilter
{
    double min_bbox_area{};
    int other_landmark_threshold{};

    bool allows(double bbox_area, int other_count) const;
};

struct LandmarkMclGateConfig
{
    int min_count{3};
    double hold_time_sec{2.0};
};

class VisionSubscriber : public rclcpp::Node
{
public:
    using VisionMsg = humanoid_interfaces::msg::Vision2LocalObserv;

    VisionSubscriber(GoalLandmarkFilter goalFilter,
                     std::optional<LandmarkMclGateConfig> landmarkGate);
    bool getLatestObservation(VisionObservation& observation) const;
    bool takeNewObservation(VisionObservation& observation);
    bool allowsLandmarkMcl() const;
    void setJumpFilter(std::optional<double> threshold, const RobotPose& pose);

private:
    using Clock = std::chrono::steady_clock;

    void VisionCallback(const VisionMsg& msg);
    bool allowsLandmarkMclLocked(Clock::time_point now) const;
    void updateLandmarkGate(const VisionObservation& observation, Clock::time_point now);

    const GoalLandmarkFilter goal_filter_;
    const std::optional<LandmarkMclGateConfig> landmark_gate_;
    rclcpp::Subscription<VisionMsg>::SharedPtr vision_subscription_;
    mutable std::mutex observation_mutex_;
    VisionObservation latest_observation_;
    std::vector<LandmarkObservation> mcl_detections_;
    LandmarkJumpFilter jump_filter_;
    std::optional<double> jump_threshold_;
    RobotPose tracking_pose_;
    std::optional<Clock::time_point> landmark_streak_start_;
    Clock::time_point last_observation_at_{};
    bool has_observation_ = false;
    bool has_new_observation_ = false;
};
