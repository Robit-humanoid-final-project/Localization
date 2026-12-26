#include "subscribe/vision_subscriber.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>

namespace
{
constexpr auto MAX_VISION_GAP = std::chrono::milliseconds(250);
}

bool GoalLandmarkFilter::allows(double bbox_area, int other_count) const
{
    return other_count < other_landmark_threshold &&
           std::isfinite(bbox_area) && !(bbox_area < min_bbox_area);
}

VisionSubscriber::VisionSubscriber(GoalLandmarkFilter goalFilter,
                                   std::optional<LandmarkMclGateConfig> landmarkGate)
    : Node("mcl_vision_subscriber"), goal_filter_(goalFilter), landmark_gate_(landmarkGate)
{
    vision_subscription_ = create_subscription<VisionMsg>(
        "/vision_packages",
        rclcpp::QoS(10),
        [this](const VisionMsg::SharedPtr msg)
        {
            VisionCallback(*msg);
        });
}

bool VisionSubscriber::getLatestObservation(VisionObservation& observation) const
{
    std::lock_guard<std::mutex> lock(observation_mutex_);
    if (!has_observation_)
    {
        return false;
    }

    observation = latest_observation_;
    return true;
}

bool VisionSubscriber::takeNewObservation(VisionObservation& observation)
{
    std::lock_guard<std::mutex> lock(observation_mutex_);
    if (!has_new_observation_)
    {
        return false;
    }

    if (landmark_gate_ && !allowsLandmarkMclLocked(Clock::now()))
    {
        has_new_observation_ = false;
        return false;
    }
    observation = latest_observation_;
    observation.detections = mcl_detections_;
    has_new_observation_ = false;
    return true;
}

void VisionSubscriber::setJumpFilter(std::optional<double> threshold, const RobotPose& pose)
{
    std::lock_guard<std::mutex> lock(observation_mutex_);
    if (jump_threshold_ != threshold)
    {
        jump_filter_.clear();
        landmark_streak_start_.reset();
        has_new_observation_ = false;
    }
    jump_threshold_ = threshold;
    tracking_pose_ = pose;
}

bool VisionSubscriber::allowsLandmarkMcl() const
{
    if (!landmark_gate_)
    {
        return true;
    }
    std::lock_guard<std::mutex> lock(observation_mutex_);
    return allowsLandmarkMclLocked(Clock::now());
}

bool VisionSubscriber::allowsLandmarkMclLocked(Clock::time_point now) const
{
    return landmark_streak_start_ && now - last_observation_at_ < MAX_VISION_GAP &&
           last_observation_at_ - *landmark_streak_start_ >=
               std::chrono::duration<double>(landmark_gate_->hold_time_sec);
}

void VisionSubscriber::updateLandmarkGate(const VisionObservation& observation, Clock::time_point now)
{
    if (now - last_observation_at_ >= MAX_VISION_GAP)
    {
        landmark_streak_start_.reset();
    }
    last_observation_at_ = now;

    const auto& detections = observation.detections;
    const int other_count = static_cast<int>(std::count_if(
        detections.begin(), detections.end(), [](const auto& detection) { return detection.type != 3; }));
    const auto count = std::count_if(detections.begin(), detections.end(), [&](const auto& detection) {
        return detection.type != 3 || goal_filter_.allows(detection.bbox_area, other_count);
    });
    if (observation.status != VisionStatus::OK || count < landmark_gate_->min_count)
    {
        landmark_streak_start_.reset();
    }
    else if (!landmark_streak_start_)
    {
        landmark_streak_start_ = now;
    }
}

void VisionSubscriber::VisionCallback(const VisionMsg& msg)
{
    VisionObservation observation;
    observation.stamp_sec = msg.header.stamp.sec;
    observation.stamp_nanosec = msg.header.stamp.nanosec;
    observation.frame_id = msg.header.frame_id;
    observation.status = static_cast<VisionStatus>(msg.status);

    observation.detections.clear();
    for (const auto& item : msg.detections)
    {
        LandmarkObservation landmark;
        landmark.type = item.type; // detection[].type 토픽 
        landmark.detection_id = item.detection_id; // detection[].detection_id 토픽
        landmark.confidence = item.confidence; // detection[].confidence 토픽
        landmark.bbox_area = item.bbox_area;
        landmark.x = item.x; // detection[].x 토픽
        landmark.y = item.y; // detection[].y 토픽
        observation.detections.push_back(landmark);
    }

    observation.ball.clear();
    const float ball_x = msg.ball[0];
    const float ball_y = msg.ball[1];
    const float ball_confidence = msg.ball[2];
    if (ball_x != 0.0F || ball_y != 0.0F || ball_confidence != 0.0F)
    {
        BallObservation ball;
        ball.x = ball_x;
        ball.y = ball_y;
        ball.confidence = ball_confidence;
        observation.ball.push_back(ball);
    }

    observation.obstacles.clear();
    for (const auto& item : msg.obstacles)
    {
        ObstacleObservation obstacle;
        obstacle.detection_id = item.detection_id;
        obstacle.confidence = item.confidence;
        obstacle.x = item.x;
        obstacle.y = item.y;
        observation.obstacles.push_back(obstacle);
    }

    {
        std::lock_guard<std::mutex> lock(observation_mutex_);
        const auto now = Clock::now();
        latest_observation_ = observation; // 화면과 월드 모델은 원본 유지
        if (jump_threshold_)
        {
            if (now - last_observation_at_ >= MAX_VISION_GAP || observation.status != VisionStatus::OK)
                jump_filter_.clear();
            if (observation.status == VisionStatus::OK)
                jump_filter_.apply(observation.detections, tracking_pose_, *jump_threshold_);
        }
        if (landmark_gate_)
            updateLandmarkGate(observation, now);
        else
            last_observation_at_ = now;
        mcl_detections_ = std::move(observation.detections);
        has_observation_ = true;
        has_new_observation_ = true;
    }
}
